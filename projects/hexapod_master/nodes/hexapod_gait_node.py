#!/usr/bin/env python3
import os
import sys
from pathlib import Path

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
import time
import yaml
from xpi_commons.estop import DEFAULT_ESTOP_TOPIC, EstopMonitor

# Add paths
sys.path.append(os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from gait_engine import GaitEngine

LEG_NAMES = ['rf', 'rm', 'rb', 'lf', 'lm', 'lb']


def step_towards(current, target, max_step):
    """current moved towards target by at most max_step per axis."""
    return [c + max(-max_step, min(max_step, t - c)) for c, t in zip(current, target)]


class HexapodGaitNode(Node):
    """Leg offsets from a velocity command.

    Walks only on fresh commands from cmd_vel_mux (``cmd_vel_safe``) while its emergency stop is
    released. On the stop, or when no moving command arrives for ``cmd_timeout``, the gait freezes
    and every foot is lowered to the neutral stance at ``settle_speed`` (a stop must not leave
    legs hanging in the air mid-swing). After that the offsets move back to the gait's pose at
    the same speed before walking resumes, so no leg jumps.
    """

    def __init__(self):
        super().__init__('hexapod_gait_node')
        
        # 1. Load Config
        config_path = Path(__file__).resolve().parents[1] / 'config' / 'hexapod_config.yaml'
        with open(config_path, 'r') as f:
            self.config = yaml.safe_load(f)
        
        # 2. Parameters
        self.declare_parameter('gait_type', 'tripod')
        self.declare_parameter('step_height', 0.03)
        self.declare_parameter('step_length', 0.05)
        self.declare_parameter('cmd_vel_topic', 'cmd_vel_safe')   # output of cmd_vel_mux_node
        self.declare_parameter('cmd_timeout', 0.5)                # s without a moving command -> stand
        self.declare_parameter('settle_speed', 0.1)               # m/s of a foot when settling
        self.declare_parameter('estop_topic', DEFAULT_ESTOP_TOPIC)
        
        gait_type = self.get_parameter('gait_type').value
        step_h = self.get_parameter('step_height').value
        step_l = self.get_parameter('step_length').value
        
        # 3. Initialize Gait Engine with parameters and leg configs
        self.gait = GaitEngine(
            step_height=step_h, 
            step_length=step_l, 
            gait_type=gait_type,
            leg_configs=self.config.get('legs', {})
        )
        
        self.current_vel = [0.0, 0.0]
        self.current_omega = 0.0
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.settle_speed = float(self.get_parameter('settle_speed').value)
        self.last_cmd_time = None          # monotonic time of the last command
        self.output = {name: [0.0, 0.0, 0.0] for name in LEG_NAMES}   # last published offsets
        self.recovering = True             # output still on its way back to the gait's pose
        self.estop = EstopMonitor(self, self.get_parameter('estop_topic').value,
                                  on_activate=self._on_estop)
        
        # 4. Publishers for each leg
        self.leg_pubs = {}
        for name in LEG_NAMES:
            topic = f'/hexapod/{name}/gait_offset'
            self.leg_pubs[name] = self.create_publisher(Point, topic, 10)
            
        # 5. Subscribers
        # Movement commands
        self.create_subscription(Twist, self.get_parameter('cmd_vel_topic').value, self.cmd_callback, 10)
        # Terrain feedback (e.g. from distance sensors or foot switches)
        # Expecting JSON string for simplicity or custom message. 
        # For now, let's assume a String topic with "leg_name:offset" format or simplified Point.
        self.create_subscription(Point, '/hexapod/terrain_feedback', self.terrain_callback, 10)
        
        # 6. Timer (50 Hz)
        self.last_time = time.time()
        self.create_timer(0.02, self.update_gait)
        
        # Dynamic parameter update callback
        self.add_on_set_parameters_callback(self.parameters_callback)
        
        self.get_logger().info(f'Hexapod Gait Node (Enhanced) started. Gait: {gait_type.upper()}')

    def parameters_callback(self, params):
        """Handles dynamic parameter updates."""
        for param in params:
            if param.name == 'gait_type':
                self.gait.set_gait_type(param.value)
                self.get_logger().info(f'Gait switched to: {param.value.upper()}')
            elif param.name == 'step_height':
                self.gait.step_height = param.value
            elif param.name == 'step_length':
                self.gait.step_length = param.value
        return SetParametersResult(successful=True)

    def cmd_callback(self, msg):
        self.current_vel = [msg.linear.x, msg.linear.y]
        self.current_omega = msg.angular.z
        # The mux publishes zeros at its rate when idle: only a command that moves counts as
        # fresh, so standing still for cmd_timeout also lowers the feet.
        if msg.linear.x or msg.linear.y or msg.angular.z:
            self.last_cmd_time = time.monotonic()

    def _on_estop(self):
        self.get_logger().warning('Emergency stop: gait frozen, lowering all feet')
        self._clear_command()

    def _clear_command(self):
        self.current_vel = [0.0, 0.0]
        self.current_omega = 0.0
        self.last_cmd_time = None

    @property
    def stopped(self):
        """True while the robot must not walk: e-stop active or no fresh command."""
        if self.estop.active:
            return True
        return self.last_cmd_time is None or time.monotonic() - self.last_cmd_time > self.cmd_timeout

    def terrain_callback(self, msg):
        """
        Receives terrain correction/contact for a specific leg.
        Format: msg.x = leg_index (0-5), msg.z = offset/height.
        """
        idx = int(msg.x)
        if 0 <= idx < 6:
            name = LEG_NAMES[idx]
            # Get current phase for this leg from engine
            leg_phase = self.gait.current_leg_phases.get(name, 0.0)
            # Register contact in the engine with phase check
            self.gait.register_contact(name, msg.z, leg_phase)

    def update_gait(self):
        now = time.time()
        dt = now - self.last_time
        self.last_time = now
        
        max_step = self.settle_speed * dt
        if self.stopped:
            if self.last_cmd_time is not None:
                self._clear_command()          # timed out: a late command must not resume it
            # Gait frozen (not advanced), every foot towards the neutral stance
            targets = {name: [0.0, 0.0, 0.0] for name in LEG_NAMES}
            self.recovering = True
        else:
            # While recovering the gait stays frozen and the feet move to its current pose first
            vel, omega = ([0.0, 0.0], 0.0) if self.recovering else (self.current_vel, self.current_omega)
            offsets = self.gait.calculate_offsets(vel, omega, dt)
            targets = {name: [off['x'], off['y'], off['z']] for name, off in offsets.items()}

        if self.recovering:
            self.output = {n: step_towards(self.output[n], targets[n], max_step) for n in targets}
            if not self.stopped and all(
                    max(abs(o - t) for o, t in zip(self.output[n], targets[n])) < 1e-6 for n in targets):
                self.recovering = False
        else:
            self.output = targets

        for name, (x, y, z) in self.output.items():
            msg = Point()
            msg.x, msg.y, msg.z = float(x), float(y), float(z)
            self.leg_pubs[name].publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = HexapodGaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
