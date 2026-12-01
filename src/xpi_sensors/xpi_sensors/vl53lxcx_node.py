#!/usr/bin/env python3
"""ST VL53L5CX / VL53L8CX multizone ToF: an 8x8 (or 4x4) "mini depth camera".

Publishes the zones as an organized PointCloud2, a 32FC1 depth image and the nearest
obstacle as sensor_msgs/Range (for simple obstacle avoidance).
"""
import math
import threading
import time

import numpy as np
import rclpy
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Image, PointCloud2, PointField, Range

from xpi_commons.hardware import hardware_unavailable
from xpi_sensors import vl53lxcx as tofgeo

MODEL_CHOICES = ('auto', 'VL53L5CX', 'VL53L8CX')


class MockToF:
    """Scene for mock_hardware: a wall at 1.5 m, a box sliding left and right at 0.6 m,
    the two top corner zones without a target."""

    def __init__(self, n, freq):
        self.n, self.period, self.t0, self.next = n, 1.0 / freq, time.monotonic(), 0.0

    def check_data_ready(self):
        now = time.monotonic()
        if now >= self.next:
            self.next = now + self.period
            return True
        return False

    def get_ranging_data(self):
        n = self.n
        box_col = int((math.sin((time.monotonic() - self.t0) * 0.8) + 1) / 2 * (n - 2))
        dist = np.full((n, n), 1500)
        dist[n // 4: 3 * n // 4, box_col:box_col + 2] = 600
        status = np.full((n, n), 5)
        status[0, 0] = status[0, n - 1] = 255
        return type('Results', (), {
            'distance_mm': dist.ravel().tolist(), 'target_status': status.ravel().tolist(),
            'signal_per_spad': [20.0] * (n * n)})()

    def stop_ranging(self):
        pass


class VL53LxCXNode(SensorNode):
    def __init__(self, sensor=None):
        super().__init__('vl53lxcx_node')

        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('model', 'auto')
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x29)
        self.declare_parameter('lpn_pin', -1)
        self.declare_parameter('resolution', 8)
        self.declare_parameter('ranging_frequency', 15)
        self.declare_parameter('target_order', 'closest')
        self.declare_parameter('valid_status', list(tofgeo.DEFAULT_VALID_STATUS))
        self.declare_parameter('min_range', 0.02)
        self.declare_parameter('max_range', 4.0)
        self.declare_parameter('frame_id', 'tof_link')
        self.declare_parameter('flip_horizontal', False)
        self.declare_parameter('flip_vertical', False)
        self.declare_parameter('nearest_min_z', -10.0)
        self.declare_parameter('nearest_max_z', 10.0)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.model = p('model')
        if self.model not in MODEL_CHOICES:
            raise ValueError(f'model must be one of {MODEL_CHOICES}, not {self.model!r}')
        self.n = int(p('resolution'))
        if self.n not in tofgeo.MAX_FREQ:
            raise ValueError(f'resolution must be 4 or 8 (zones per side), not {self.n}')
        self.freq = int(p('ranging_frequency'))
        if not 1 <= self.freq <= tofgeo.MAX_FREQ[self.n]:
            raise ValueError(f'ranging_frequency must be 1..{tofgeo.MAX_FREQ[self.n]} Hz at '
                             f'{self.n}x{self.n}, not {self.freq}')
        self.target_order = p('target_order')
        if self.target_order not in ('closest', 'strongest'):
            raise ValueError(f"target_order must be 'closest' or 'strongest', not {self.target_order!r}")
        self.valid_status = tuple(int(s) for s in p('valid_status'))
        self.min_range, self.max_range = float(p('min_range')), float(p('max_range'))
        self.frame_id = p('frame_id')
        self.flip_h, self.flip_v = bool(p('flip_horizontal')), bool(p('flip_vertical'))
        self.near_z = (float(p('nearest_min_z')), float(p('nearest_max_z')))

        self.pub_points = self.create_publisher(PointCloud2, '~/points', 10)
        self.pub_depth = self.create_publisher(Image, '~/depth', 10)
        self.pub_nearest = self.create_publisher(Range, '~/nearest', 10)

        self.lpn = None
        if sensor is not None:
            self.tof, self.detected = sensor, self.model
        elif p('mock_hardware'):
            self.tof, self.detected = MockToF(self.n, self.freq), 'mock'
            self.get_logger().warn('VL53LxCX: running on a simulated scene (mock_hardware)')
        else:
            self.tof, self.detected = self._open_hardware(p)

        self.last_error = 0.0
        self.stop_event = threading.Event()
        self.reader = threading.Thread(target=self._loop, daemon=True)
        self.reader.start()
        self.get_logger().info(f'{self.detected}: {self.n}x{self.n} zones at {self.freq} Hz')

    def _open_hardware(self, p):
        bus, addr = int(p('i2c_bus')), int(p('i2c_address'))
        what = f'VL53L5CX/VL53L8CX at 0x{addr:02X} on I2C bus {bus}'
        try:
            from xpi_commons.i2c_helper import blinka_i2c
            if int(p('lpn_pin')) >= 0:
                from gpiozero import DigitalOutputDevice
                self.lpn = DigitalOutputDevice(int(p('lpn_pin')), initial_value=True)
            t0 = time.monotonic()
            tof, detected = tofgeo.open_sensor(blinka_i2c(bus), addr, self.lpn, self.model)
            self.get_logger().info(f'{detected}: firmware uploaded in {time.monotonic() - t0:.1f} s')
            tofgeo.configure(tof, self.n, self.freq, self.target_order)
        except Exception as e:  # missing library, no device, failed boot
            hardware_unavailable(self, what, e)
        return tof, detected

    # --- reading ------------------------------------------------------------------------

    def _loop(self):
        poll = max(0.002, 0.2 / self.freq)
        while not self.stop_event.is_set():
            try:
                ready = self.tof.check_data_ready()
                if ready:
                    self.publish(self.tof.get_ranging_data())
            except (OSError, ValueError, RuntimeError) as e:
                now = time.monotonic()
                if now - self.last_error > 5.0:
                    self.last_error = now
                    self.get_logger().error(f'VL53LxCX read failed: {e}')
                ready = False
            if not ready:
                self.stop_event.wait(poll)

    def publish(self, results):
        """Publish depth image, point cloud and nearest range for one ranging result."""
        n = self.n
        depth = tofgeo.depth_grid(results.distance_mm, results.target_status, n, self.valid_status,
                                  self.min_range, self.max_range, self.flip_h, self.flip_v)
        pts = tofgeo.points(depth)
        signal = (tofgeo.zone_grid(results.signal_per_spad, n, self.flip_h, self.flip_v)
                  if getattr(results, 'signal_per_spad', None) is not None else np.zeros((n, n)))
        stamp = self.get_clock().now().to_msg()

        img = Image()
        img.header.stamp, img.header.frame_id = stamp, self.frame_id
        img.height = img.width = n
        img.encoding, img.is_bigendian, img.step = '32FC1', 0, 4 * n
        img.data = depth.astype('<f4').tobytes()
        self.pub_depth.publish(img)

        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = stamp, self.frame_id
        cloud.height = cloud.width = n            # organized: same layout as the depth image
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.is_bigendian, cloud.point_step, cloud.row_step = False, 16, 16 * n
        cloud.is_dense = bool(np.isfinite(depth).all())
        data = np.concatenate([pts, signal[..., None]], axis=-1).astype('<f4')
        cloud.data = data.tobytes()
        self.pub_points.publish(cloud)

        rng = Range()
        rng.header.stamp, rng.header.frame_id = stamp, self.frame_id
        rng.radiation_type = Range.INFRARED
        rng.field_of_view = math.radians(tofgeo.FOV_DEG)
        rng.min_range, rng.max_range = self.min_range, self.max_range
        rng.range = tofgeo.nearest(pts, *self.near_z)   # +inf: nothing in range (REP 117)
        self.pub_nearest.publish(rng)
        return depth

    def destroy_node(self):
        self.stop_event.set()
        if self.reader.is_alive():
            self.reader.join(timeout=1.0)
        try:
            self.tof.stop_ranging()
        except Exception as e:  # sensor gone: nothing to stop
            self.get_logger().debug(f'stop_ranging: {e}')
        if self.lpn is not None:
            self.lpn.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VL53LxCXNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

