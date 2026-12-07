"""DFRobot SEN0682 64x8 dToF solid-state LiDAR (UART): 512 points, 120 x 20 deg, 0.1-5 m.

Publishes an organized PointCloud2 (64 x 8), a 32FC1 depth image, a LaserScan for 2D
navigation and obstacle avoidance, and the nearest obstacle as sensor_msgs/Range.
See dtof64x8.py for the protocol.
"""
import math
import threading
import time

import numpy as np
from sensor_msgs.msg import Image, LaserScan, PointCloud2, PointField, Range

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.run import run_node
from xpi_commons.sensor_node import SensorNode
from xpi_sensors import dtof64x8 as dt
from xpi_commons.serial_port import ReconnectingSerial


class DTof64x8Node(SensorNode):
    def __init__(self):
        super().__init__('dtof64x8_node')

        self.declare_parameter('serial_port', '/dev/ttyAMA0')  # or /dev/ttyUSB0 / ttyACM0 over USB
        self.declare_parameter('rate', 10.0)                   # Hz, frames triggered
        self.declare_parameter('axes', 'z,-x,-y')              # ROS x, y, z from the sensor's x, y, z
        self.declare_parameter('min_range', 0.1)               # m
        self.declare_parameter('max_range', 5.0)               # m
        self.declare_parameter('scan_min_z', -0.05)            # m, height band of ~/scan and ~/nearest
        self.declare_parameter('scan_max_z', 0.3)
        self.declare_parameter('save_config', True)            # store the mode in the sensor (once per start)
        self.declare_parameter('frame_id', 'dtof_link')
        self.declare_parameter('mock_hardware', False)

        self.rate = float(self.get_parameter('rate').value)
        if not 0 < self.rate <= 20:
            raise ValueError(f'rate must be 0..20 Hz, got {self.rate}')
        self.axes = dt.parse_axes(self.get_parameter('axes').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        if not 0 <= self.min_range < self.max_range:
            raise ValueError('min_range must be >= 0 and below max_range')
        self.band = (float(self.get_parameter('scan_min_z').value),
                     float(self.get_parameter('scan_max_z').value))
        if self.band[0] >= self.band[1]:
            raise ValueError('scan_min_z must be below scan_max_z')
        self.frame_id = self.get_parameter('frame_id').value
        port_name = self.get_parameter('serial_port').value
        mock = bool(self.get_parameter('mock_hardware').value)
        try:
            if mock:
                self.port = dt.SimulatedPort()
            else:
                # reopens the port after the USB cable is unplugged; the sensor is configured again
                self.port = ReconnectingSerial(port_name, dt.BAUD, timeout=0.05, logger=self.get_logger(),
                                               on_reconnect=lambda _port: self.lidar.configure(save=False))
            self.lidar = dt.DTof64x8(self.port)
            self.lidar.configure(save=bool(self.get_parameter('save_config').value),
                                 sleep=(lambda s: None) if mock else time.sleep)
        except Exception as e:  # noqa: BLE001 - no pyserial, no port, no answer
            hardware_unavailable(self, f'SEN0682 dToF LiDAR on {port_name}', e)

        self.pub_points = self.create_publisher(PointCloud2, '~/points', 10)
        self.pub_depth = self.create_publisher(Image, '~/depth', 10)
        self.pub_scan = self.create_publisher(LaserScan, '~/scan', 10)
        self.pub_nearest = self.create_publisher(Range, '~/nearest', 10)
        self.errors = 0
        self.stop_event = threading.Event()
        self.reader = threading.Thread(target=self._loop, daemon=True)
        self.reader.start()
        self.get_logger().info(f'SEN0682 dToF LiDAR on {port_name}{" (MOCK)" if mock else ""}: '
                               f'{dt.LINES}x{dt.POINTS_PER_LINE} points at {self.rate:g} Hz')

    def _loop(self):
        period = 1.0 / self.rate
        while not self.stop_event.is_set():
            start = time.monotonic()
            try:
                self.publish(self.lidar.read_frame())
            except (OSError, ValueError) as e:
                self.errors += 1
                self.get_logger().warning(f'SEN0682 read failed: {e} ({self.errors} so far)',
                                          throttle_duration_sec=10.0)
            self.stop_event.wait(max(0.0, period - (time.monotonic() - start)))

    def publish(self, frame):
        sensor_pts, intensity = dt.parse_frame(frame)
        pts = dt.to_ros(sensor_pts, self.axes, self.min_range, self.max_range)
        stamp = self.get_clock().now().to_msg()
        h, w = dt.LINES, dt.POINTS_PER_LINE

        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = stamp, self.frame_id
        cloud.height, cloud.width = h, w                    # organized, in the sensor's order
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.is_bigendian, cloud.point_step, cloud.row_step = False, 16, 16 * w
        cloud.is_dense = bool(np.isfinite(pts).all())
        cloud.data = np.concatenate([pts, intensity[..., None]], axis=-1).astype('<f4').tobytes()
        self.pub_points.publish(cloud)

        img = Image()
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        img.height, img.width = h, w
        img.encoding, img.is_bigendian, img.step = '32FC1', 0, 4 * w
        img.data = dt.depth_image(pts).astype('<f4').tobytes()
        self.pub_depth.publish(img)

        angle_min, inc, ranges = dt.scan(pts, min_z=self.band[0], max_z=self.band[1])
        s = LaserScan()
        s.header.stamp, s.header.frame_id = stamp, self.frame_id
        s.angle_min, s.angle_increment = float(angle_min), float(inc)
        s.angle_max = float(angle_min + inc * (len(ranges) - 1))
        s.scan_time = 1.0 / self.rate
        s.range_min, s.range_max = self.min_range, self.max_range
        s.ranges = [float(r) for r in ranges]
        self.pub_scan.publish(s)

        rng = Range()
        rng.header.stamp, rng.header.frame_id = stamp, self.frame_id
        rng.radiation_type = Range.INFRARED
        rng.field_of_view = math.radians(dt.FOV_H)
        rng.min_range, rng.max_range = self.min_range, self.max_range
        rng.range = dt.nearest(pts, *self.band)            # +inf: nothing in range (REP 117)
        self.pub_nearest.publish(rng)
        return pts

    def destroy_node(self):
        stop = getattr(self, 'stop_event', None)
        if stop is not None:
            stop.set()
            self.reader.join(timeout=2.0)
        port = getattr(self, 'port', None)
        if port is not None:
            try:
                self.lidar.stop()
            except Exception:  # noqa: BLE001 - shutting down anyway
                pass
            port.close()
        super().destroy_node()


def main(args=None):
    return run_node(DTof64x8Node, args)


if __name__ == '__main__':
    main()
