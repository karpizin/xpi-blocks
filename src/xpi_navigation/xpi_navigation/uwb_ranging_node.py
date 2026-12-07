#!/usr/bin/env python3
"""UWB ranging with a Qorvo (Decawave) DWM1001 tag (PANS firmware, TLV API over UART).

Publishes the distances to the anchors as JSON for beacon_slam_node, and the tag's own
position when its location engine has one (anchors with configured positions).
"""
import json
import math
import random
import threading
import time

from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_msgs.msg import String

from xpi_commons.hardware import hardware_unavailable
from xpi_navigation.dwm1001 import DWM1001, DwmError
from xpi_commons.run import run_node
from xpi_commons.serial_port import ReconnectingSerial

# Simulated anchors (id -> x, y) and robot path (circle of SIM_RADIUS around SIM_CENTER)
SIM_ANCHORS = {'1A01': (0.0, 5.0), '1A02': (5.0, 0.0), '1A03': (5.0, 5.0), '1A04': (0.0, 0.0)}
SIM_CENTER, SIM_RADIUS, SIM_PERIOD = (2.5, 2.5), 1.5, 60.0


class UWBRangingNode(Node):
    def __init__(self, port=None):
        super().__init__('uwb_ranging_node')

        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('min_quality', 0)
        self.declare_parameter('frame_id', 'uwb')

        self.mock = self.get_parameter('mock_hardware').value
        rate = float(self.get_parameter('publish_rate').value)
        if not 0.0 < rate <= 50.0:
            raise ValueError(f'publish_rate must be in (0, 50] Hz, not {rate}')
        self.period = 1.0 / rate
        self.min_quality = int(self.get_parameter('min_quality').value)
        self.frame_id = self.get_parameter('frame_id').value

        self.pub_ranges = self.create_publisher(String, '~/raw_ranges', 10)
        self.pub_anchors = self.create_publisher(String, '~/anchors', 10)
        self.pub_position = self.create_publisher(PointStamped, '~/position', 10)

        self.dwm = None
        self.t0 = time.monotonic()
        if not self.mock:
            dev = self.get_parameter('port').value
            if port is None:
                try:
                    # reopens the port after the USB cable is unplugged (the module restarts
                    # in TLV mode, nothing to set up again)
                    port = ReconnectingSerial(dev, self.get_parameter('baud_rate').value, timeout=0.05,
                                              logger=self.get_logger())
                except Exception as e:
                    hardware_unavailable(self, f'DWM1001 on {dev}', e)
            self.dwm = DWM1001(port)
            try:
                self.dwm.loc_get()
            except DwmError:
                self.dwm.leave_shell()   # the UART may be in shell mode; quit returns to TLV
                try:
                    self.dwm.loc_get()
                except DwmError as e:
                    hardware_unavailable(self, f'DWM1001 on {dev} does not answer dwm_loc_get '
                                         '(PANS firmware, configured as a tag?)', e)

        self.last_error = 0.0
        self.stop_event = threading.Event()
        self.reader = threading.Thread(target=self._loop, daemon=True)
        self.reader.start()
        self.get_logger().info('UWB ranging started ' + ('(simulated anchors)' if self.mock else
                                                         f'(DWM1001 on {self.get_parameter("port").value})'))

    def _loop(self):
        next_t = time.monotonic()
        while not self.stop_event.is_set():
            self.poll()
            next_t = max(next_t + self.period, time.monotonic())
            self.stop_event.wait(next_t - time.monotonic())

    def _simulate(self):
        a = 2 * math.pi * (time.monotonic() - self.t0) / SIM_PERIOD
        x = SIM_CENTER[0] + SIM_RADIUS * math.cos(a)
        y = SIM_CENTER[1] + SIM_RADIUS * math.sin(a)
        anchors = [{'id': i, 'distance': math.hypot(ax - x, ay - y) + random.gauss(0, 0.05),
                    'quality': 100, 'position': {'x': ax, 'y': ay, 'z': 0.0, 'quality': 100}}
                   for i, (ax, ay) in SIM_ANCHORS.items()]
        return {'x': x, 'y': y, 'z': 0.0, 'quality': 100}, anchors

    def poll(self):
        """One dwm_loc_get (or a simulated one) and publish the result."""
        try:
            position, anchors = self._simulate() if self.mock else self.dwm.loc_get()
        except (DwmError, OSError) as e:
            now = time.monotonic()
            if now - self.last_error > 5.0:
                self.last_error = now
                self.get_logger().error(f'DWM1001 read failed: {e}')
            return

        good = [a for a in anchors if a['quality'] >= self.min_quality]
        self.pub_ranges.publish(String(data=json.dumps({a['id']: round(a['distance'], 3) for a in good})))
        self.pub_anchors.publish(String(data=json.dumps(anchors)))
        if position is not None:
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.point.x, msg.point.y, msg.point.z = position['x'], position['y'], position['z']
            self.pub_position.publish(msg)

    def destroy_node(self):
        self.stop_event.set()
        if self.reader.is_alive():
            self.reader.join(timeout=1.0)
        if self.dwm is not None and hasattr(self.dwm.port, 'close'):
            self.dwm.port.close()
        super().destroy_node()


def main(args=None):
    return run_node(UWBRangingNode, args)


if __name__ == '__main__':
    main()
