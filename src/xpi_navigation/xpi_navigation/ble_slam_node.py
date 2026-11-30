#!/usr/bin/env python3
"""BLE beacon localization (known beacons) and range-only SLAM (unknown beacons).

LOCALIZATION: trilateration against the beacons of beacons_file (3 or more in range).
MAPPING: a sliding-window pose graph of odometry and RSSI ranges (range_pose_graph) that
estimates the robot path and the beacon positions; beacons listed in beacons_file, if any,
are kept fixed. The estimated map can be saved in the beacons_file format for LOCALIZATION.
"""
import json
import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scipy.optimize import least_squares
from std_msgs.msg import String

from xpi_navigation.range_pose_graph import RangePoseGraph


def load_beacons(path):
    """{id: [x, y, z]} of a YAML file with a top-level 'beacons' mapping."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    beacons = data.get('beacons') or {}
    return {str(k): [float(c) for c in v] for k, v in beacons.items()}


def save_beacons(path, beacons):
    """Write {id: (xy, sigma)} in the beacons_file format (z = 0)."""
    data = {'beacons': {b: [round(float(xy[0]), 3), round(float(xy[1]), 3), 0.0]
                        for b, (xy, _) in sorted(beacons.items())}}
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('# Written by ble_slam_node (MAPPING); z is not estimated\n')
        yaml.safe_dump(data, f, sort_keys=False)
    os.replace(tmp, path)


class BLESLAMNode(Node):
    def __init__(self):
        super().__init__('ble_slam_node')

        self.declare_parameter('mode', 'LOCALIZATION')  # LOCALIZATION or MAPPING
        self.declare_parameter('beacons_file', '')
        self.declare_parameter('ranges_topic', '/ble_ranging_node/raw_ranges')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('window_size', 50)
        self.declare_parameter('keyframe_distance', 0.1)
        self.declare_parameter('odom_noise', 0.05)
        self.declare_parameter('range_sigma', 0.5)
        self.declare_parameter('range_sigma_rel', 0.3)
        self.declare_parameter('init_spread', 0.3)
        self.declare_parameter('save_beacons_file', '')

        self.mode = str(self.get_parameter('mode').value).upper()
        if self.mode not in ('LOCALIZATION', 'MAPPING'):
            raise ValueError(f"mode must be LOCALIZATION or MAPPING, not '{self.mode}'")
        self.map_frame = self.get_parameter('map_frame').value
        self.save_path = os.path.expanduser(self.get_parameter('save_beacons_file').value)
        self.range_sigma = float(self.get_parameter('range_sigma').value)
        self.range_sigma_rel = float(self.get_parameter('range_sigma_rel').value)

        beacons_file = os.path.expanduser(self.get_parameter('beacons_file').value)
        self.known_beacons = {}
        if beacons_file:
            if not os.path.isfile(beacons_file):
                raise FileNotFoundError(f'beacons_file not found: {beacons_file}')
            self.known_beacons = load_beacons(beacons_file)
        if self.mode == 'LOCALIZATION' and len(self.known_beacons) < 3:
            raise ValueError('LOCALIZATION needs beacons_file with 3 or more beacons '
                             f'({len(self.known_beacons)} loaded); use mode:=MAPPING to estimate them')

        self.robot_xy = None        # LOCALIZATION: last solution
        self.odom_xy = None         # MAPPING: latest odometry position
        self.odom_orientation = None
        self.warned_no_odom = False
        self.graph = None
        if self.mode == 'MAPPING':
            self.graph = RangePoseGraph(
                window=int(self.get_parameter('window_size').value),
                keyframe_distance=float(self.get_parameter('keyframe_distance').value),
                odom_noise=float(self.get_parameter('odom_noise').value),
                range_sigma=self.range_sigma, range_sigma_rel=self.range_sigma_rel,
                init_spread=float(self.get_parameter('init_spread').value),
                fixed_beacons=self.known_beacons)

        self.create_subscription(String, self.get_parameter('ranges_topic').value,
                                 self._ranges_callback, 10)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self._odom_callback, 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '~/pose', 10)
        self.beacons_pub = self.create_publisher(String, '~/mapped_beacons', 10)

        self.get_logger().info(f'BLE SLAM started: {self.mode}, {len(self.known_beacons)} known beacons')

    def _odom_callback(self, msg):
        p = msg.pose.pose.position
        self.odom_xy = np.array([p.x, p.y])
        self.odom_orientation = msg.pose.pose.orientation

    def _ranges_callback(self, msg):
        try:
            ranges = json.loads(msg.data)
            if not isinstance(ranges, dict):
                raise ValueError('not a JSON object')
        except ValueError as e:
            self.get_logger().warn(f'Bad ranges message: {e}')
            return
        if self.mode == 'LOCALIZATION':
            self._localize(ranges)
        else:
            self._map(ranges)

    # --- LOCALIZATION ---------------------------------------------------------------------

    def _localize(self, ranges):
        anchors, dist = [], []
        for bid, d in ranges.items():
            if str(bid) in self.known_beacons and isinstance(d, (int, float)) and d > 0:
                anchors.append(self.known_beacons[str(bid)][:2])
                dist.append(float(d))
        if len(anchors) < 3:
            self.get_logger().debug('Not enough known beacons in range (need 3+)')
            return
        anchors, dist = np.array(anchors), np.array(dist)
        sigma = self.range_sigma + self.range_sigma_rel * dist
        x0 = self.robot_xy if self.robot_xy is not None else anchors.mean(axis=0)
        res = least_squares(lambda x: (np.linalg.norm(anchors - x, axis=1) - dist) / sigma, x0,
                            loss='huber')
        if not res.success:
            return
        self.robot_xy = res.x
        try:
            cov = np.linalg.inv(res.jac.T @ res.jac)
        except np.linalg.LinAlgError:
            cov = np.eye(2) * 1e3       # degenerate geometry (beacons on a line)
        self._publish_pose(res.x, cov)

    # --- MAPPING --------------------------------------------------------------------------

    def _map(self, ranges):
        if self.odom_xy is None:
            if not self.warned_no_odom:
                self.warned_no_odom = True
                self.get_logger().warn('MAPPING needs odometry; nothing received yet on '
                                       f'{self.get_parameter("odom_topic").value}')
            return
        self.graph.add(self.odom_xy, ranges)
        self.graph.optimize()
        cov = self.graph.pose_covariance()
        self._publish_pose(self.graph.pose(self.odom_xy), cov if cov is not None else np.eye(2))
        self.beacons_pub.publish(String(data=json.dumps(
            {b: [round(float(xy[0]), 3), round(float(xy[1]), 3)]
             for b, (xy, _) in sorted(self.graph.beacon_map().items())})))

    def _publish_pose(self, xy, cov):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = float(xy[0])
        msg.pose.pose.position.y = float(xy[1])
        if self.mode == 'MAPPING' and self.odom_orientation is not None:
            q, o = msg.pose.pose.orientation, self.odom_orientation   # heading from odometry
            q.x, q.y, q.z, q.w = float(o.x), float(o.y), float(o.z), float(o.w)
        else:
            msg.pose.pose.orientation.w = 1.0
        c = [0.0] * 36
        c[0], c[1], c[6], c[7] = (float(cov[0, 0]), float(cov[0, 1]), float(cov[1, 0]), float(cov[1, 1]))
        c[14] = c[21] = c[28] = 1e6     # z, roll, pitch: not estimated
        c[35] = 1e6 if self.mode == 'LOCALIZATION' else 0.05   # yaw (odometry's in MAPPING)
        msg.pose.covariance = c
        self.pose_pub.publish(msg)

    def save_map(self):
        if not (self.graph and self.save_path):
            return False
        beacons = self.graph.beacon_map()
        if not beacons:
            return False
        save_beacons(self.save_path, beacons)
        self.get_logger().info(f'Saved {len(beacons)} beacons to {self.save_path}')
        return True

    def destroy_node(self):
        try:
            self.save_map()
        except OSError as e:
            self.get_logger().error(f'Could not save the beacon map: {e}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = BLESLAMNode()
    except (ValueError, FileNotFoundError) as e:   # configuration error: say what, no traceback
        error = str(e)
    else:
        error = None
    if error:
        rclpy.logging.get_logger('ble_slam_node').fatal(error)
        rclpy.try_shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
