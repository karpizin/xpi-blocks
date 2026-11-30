#!/usr/bin/env python3
import os
import sys
from pathlib import Path

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Pose, Quaternion
import yaml
import math
from xpi_commons.estop import DEFAULT_ESTOP_TOPIC, EstopMonitor

# Add paths
sys.path.append(os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from body_kinematics import BodyKinematics
from manipulator_kinematics import ManipulatorKinematics
from interpolator import Interpolator

class HexapodBodyNode(Node):
    def __init__(self):
        super().__init__('hexapod_body_node')
        
        # 1. Config Loading
        config_path = Path(__file__).resolve().parents[1] / 'config' / 'hexapod_config.yaml'
        with open(config_path, 'r') as f:
            self.config = yaml.safe_load(f)
        
        # While cmd_vel_mux_node's emergency stop is active the body holds its pose and the arm
        # its joints: new body_pose / arm_target commands are dropped (the gait node lowers the
        # feet). Released, commands are accepted again; nothing replays the dropped ones.
        self.declare_parameter('estop_topic', DEFAULT_ESTOP_TOPIC)
        self.estop = EstopMonitor(self, self.get_parameter('estop_topic').value,
                                  on_activate=self._on_estop)

        self.body_ik = BodyKinematics(self.config)
        self.arm_ik = ManipulatorKinematics(self.config)
        
        # 2. Interpolator for pose (x, y, z, roll, pitch, yaw)
        # Initial height is taken from config
        h = self.config.get('default_height', 0.08)
        self.pose_interp = Interpolator([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], speed=0.05) 
        
        # 3. Publishers
        self.leg_pubs = {}
        for leg_name in self.config['legs'].keys():
            topic = f'/hexapod/{leg_name}/goal_point'
            self.leg_pubs[leg_name] = self.create_publisher(Point, topic, 10)
            
        # Arm Publishers (Joints)
        self.arm_base_pub = self.create_publisher(Point, '/hexapod/arm/joints', 10)
            
        # 4. Subscriptions
        self.gait_offsets = {}
        for leg_name in self.config['legs'].keys():
            self.gait_offsets[leg_name] = [0.0, 0.0, 0.0]
            self.create_subscription(Point, f'/hexapod/{leg_name}/gait_offset',
                                     lambda msg, name=leg_name: self.gait_callback(msg, name), 10)
        
        self.create_subscription(Pose, '/hexapod/body_pose', self.pose_callback, 10)
        self.create_subscription(Point, '/hexapod/arm_target', self.arm_callback, 10)
        
        # Current Arm Joints state
        self.arm_joints = [0.0, 0.0, 0.0]
        
        # 5. Timer for smooth updates (50 Hz)
        self._last_update = time.monotonic()
        self.create_timer(0.02, self.update_loop)
        
        self.get_logger().info('Hexapod Body & Arm Kinematics Node initialized.')

    def _on_estop(self):
        self.get_logger().warning('Emergency stop: holding body pose and arm')
        self.pose_interp.set_target(self.pose_interp.current)

    def _refused(self, what):
        if self.estop.active:
            self.get_logger().warning(f'Emergency stop active: {what} ignored',
                                   throttle_duration_sec=2.0)
            return True
        return False

    def arm_callback(self, msg):
        """Calculates arm joints based on (x, y, z) target."""
        if self._refused('arm_target'):
            return
        try:
            angles = self.arm_ik.calculate_arm_ik(msg.x, msg.y, msg.z)
            self.arm_joints = list(angles)
        except ValueError as e:
            self.get_logger().warning(f'Arm IK Error: {e}')

    def gait_callback(self, msg, name):
        self.gait_offsets[name] = [msg.x, msg.y, msg.z]

    def pose_callback(self, msg):
        if self._refused('body_pose'):
            return
        # Convert Quaternion to Euler
        q = msg.orientation
        
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp) # use 90 degrees if out of range
        else:
            pitch = math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        target = [msg.position.x, msg.position.y, msg.position.z, roll, pitch, yaw]
        self.pose_interp.set_target(target)

    def update_loop(self):
        # 1. Get smoothed current pose
        now = time.monotonic()
        dt = min(now - self._last_update, 0.1)  # clamp: a stalled loop must not jump the pose
        self._last_update = now
        curr_pose = self.pose_interp.update(dt)
        
        translation = curr_pose[0:3]
        rotation = curr_pose[3:6]
        
        # 2. Calculate IK
        try:
            results = self.body_ik.calculate_body_ik(translation, rotation)
            
            # 3. Publish leg targets (Base + Gait offset)
            for leg_name, pos in results.items():
                p_msg = Point()
                # Sum body IK result and gait offset
                g_off = self.gait_offsets.get(leg_name, [0.0, 0.0, 0.0])
                p_msg.x = pos['x'] + g_off[0]
                p_msg.y = pos['y'] + g_off[1]
                p_msg.z = pos['z'] + g_off[2]
                self.leg_pubs[leg_name].publish(p_msg)

            # 4. Publish Arm Joints
            arm_msg = Point()
            arm_msg.x = self.arm_joints[0] # Base Yaw
            arm_msg.y = self.arm_joints[1] # Shoulder Pitch
            arm_msg.z = self.arm_joints[2] # Elbow Pitch
            self.arm_base_pub.publish(arm_msg)
        except ValueError as e:
            self.get_logger().warning(f'Body IK Error: {e}. Body pose might be too extreme.')

def main(args=None):
    rclpy.init(args=args)
    node = HexapodBodyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
