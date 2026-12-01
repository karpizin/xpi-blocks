"""VL53L1X time-of-flight distance sensor (I2C 0x29) -> sensor_msgs/Range.

Uses Pimoroni's ``vl53l1x`` library (ST's full API). Configurable:

* distance mode: ``short`` (up to 1.3 m, best in sunlight), ``medium`` (3 m), ``long`` (4 m in the dark);
* timing budget: longer = less noise and more range, slower and more current;
* region of interest: a window of the 16x16 SPAD array, from 4x4 (about 15 deg) to 16x16 (27 deg),
  anywhere on the array, to narrow the cone or look past a nearby edge.

Readings the sensor itself rejects are not passed on as distances: no target (signal too weak,
out of range) is published as +inf per REP 117, other failures are dropped.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Range

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode

DISTANCE_MODES = {'short': (1, 1.3), 'medium': (2, 3.0), 'long': (3, 4.0)}  # library code, max m
MIN_BUDGET_MS = {'short': 20, 'medium': 33, 'long': 33}
MAX_BUDGET_MS = 1000
SPADS = 16
# VL53L1xRangeStatus codes
VALID = {0, 3, 6, 11}              # valid, min range clipped, no wrap check, merged pulse
NO_TARGET = {2, 4, 12}             # signal fail, out of bounds, target present but too weak
# full field of view by ROI size (ST AN5191): 4x4 15 deg, 8x8 20 deg, 16x16 27 deg
FOV_TABLE = [(4, 15.0), (8, 20.0), (16, 27.0)]


def roi_corners(width, height, center_x, center_y):
    """(top_left_x, top_left_y, bottom_right_x, bottom_right_y) for the ST API, whose y axis
    points up (top-left y > bottom-right y). The window is shifted to stay on the array."""
    if not (4 <= width <= SPADS and 4 <= height <= SPADS):
        raise ValueError(f'roi_width and roi_height must be 4..16 SPADs, got {width}x{height}')
    tlx = min(max(int(round(center_x - width / 2.0)), 0), SPADS - width)
    bry = min(max(int(round(center_y - height / 2.0)), 0), SPADS - height)
    return tlx, bry + height - 1, tlx + width - 1, bry


def field_of_view(width, height):
    """Full cone angle in radians for a ROI (interpolated from ST's table)."""
    size = (width + height) / 2.0
    for (s0, f0), (s1, f1) in zip(FOV_TABLE, FOV_TABLE[1:]):
        if size <= s1:
            return math.radians(f0 + (f1 - f0) * (size - s0) / (s1 - s0))
    return math.radians(FOV_TABLE[-1][1])


class _SimulatedVL53L1X:
    """mock_hardware: a target swinging between 0.5 and 1.5 m (beyond max_range: no target)."""

    def __init__(self, max_range):
        self.t0, self.max_range, self.status = time.monotonic(), max_range, 0

    def get_distance(self):
        d = 1.0 + 0.5 * math.sin((time.monotonic() - self.t0) * 2 * math.pi / 5.0)
        if d > self.max_range:
            self.status = 2
            return -1
        self.status = 0
        return int(d * 1000)

    def get_range_status(self):
        return self.status

    def stop_ranging(self):
        pass

    def close(self):
        pass


class VL53L1XNode(SensorNode):
    def __init__(self):
        super().__init__('vl53l1x_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x29)
        self.declare_parameter('publish_rate', 10.0)      # Hz; also the inter-measurement period
        self.declare_parameter('distance_mode', 'long')   # short, medium, long
        self.declare_parameter('timing_budget_ms', 50)    # short: >= 20, medium/long: >= 33; <= 1000
        self.declare_parameter('roi_width', 16)           # SPADs, 4..16
        self.declare_parameter('roi_height', 16)
        self.declare_parameter('roi_center_x', 8.0)       # 0..16, 8 = middle
        self.declare_parameter('roi_center_y', 8.0)
        self.declare_parameter('frame_id', 'vl53l1x_link')
        self.declare_parameter('mock_hardware', False)

        self.bus_id = int(self.get_parameter('i2c_bus').value)
        self.address = int(self.get_parameter('i2c_address').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.mock_mode = bool(self.get_parameter('mock_hardware').value)
        mode = str(self.get_parameter('distance_mode').value)
        if mode not in DISTANCE_MODES:
            raise ValueError(f"distance_mode must be one of {', '.join(DISTANCE_MODES)}, not '{mode}'")
        self.distance_mode = mode
        mode_code, self.max_range = DISTANCE_MODES[mode]
        budget = int(self.get_parameter('timing_budget_ms').value)
        if not MIN_BUDGET_MS[mode] <= budget <= MAX_BUDGET_MS:
            raise ValueError(f'timing_budget_ms must be {MIN_BUDGET_MS[mode]}..{MAX_BUDGET_MS} '
                             f'in {mode} mode, got {budget}')
        if self.publish_rate <= 0:
            raise ValueError('publish_rate must be > 0')
        # the sensor needs a few ms between measurements on top of the budget
        period_ms = max(budget + 4, int(math.ceil(1000.0 / self.publish_rate)))
        if period_ms > int(math.ceil(1000.0 / self.publish_rate)):
            self.get_logger().warning(
                f'a {budget} ms timing budget allows at most {1000.0 / period_ms:.1f} Hz, '
                f'not {self.publish_rate:g}')
        w, h = int(self.get_parameter('roi_width').value), int(self.get_parameter('roi_height').value)
        self.roi = roi_corners(w, h, float(self.get_parameter('roi_center_x').value),
                               float(self.get_parameter('roi_center_y').value))
        self.fov = field_of_view(w, h)

        if self.mock_mode:
            self.sensor = _SimulatedVL53L1X(self.max_range)
            self.get_logger().warning('VL53L1X: running in MOCK mode')
        else:
            try:
                import VL53L1X
                self.sensor = VL53L1X.VL53L1X(i2c_bus=self.bus_id, i2c_address=self.address)
                self.sensor.open()
                self.sensor.set_distance_mode(mode_code)
                self.sensor.set_timing(budget * 1000, period_ms)
                self.sensor.set_user_roi(VL53L1X.VL53L1xUserRoi(*self.roi))
                self.sensor.start_ranging(0)                  # 0 = keep the settings above
            except Exception as e:  # noqa: BLE001 - library missing (pip install vl53l1x), no device
                hardware_unavailable(self, f'VL53L1X at 0x{self.address:02X} on I2C bus {self.bus_id}', e)
        self.has_status = hasattr(self.sensor, 'get_range_status')   # vl53l1x >= 0.0.6
        self.get_logger().info(
            f'VL53L1X: {mode} mode (max {self.max_range:g} m), {budget} ms budget, '
            f'{period_ms} ms period, ROI {w}x{h} at {self.roi} ({math.degrees(self.fov):.0f} deg)')

        self.range_pub = self.create_publisher(Range, '~/range', 10)
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

    def read(self):
        """Distance in m, +inf for no target, None for a reading to drop."""
        mm = self.sensor.get_distance()
        if self.has_status:
            status = self.sensor.get_range_status()
            if status in NO_TARGET:
                return math.inf
            if status not in VALID:
                self.get_logger().debug(f'VL53L1X range status {status}: reading dropped')
                return None
        if mm is None or mm <= 0:
            return math.inf if not self.has_status else None
        return mm / 1000.0

    def timer_callback(self):
        try:
            dist = self.read()
        except Exception as e:  # noqa: BLE001 - I2C error from the library
            self.get_logger().warning(f'Error reading VL53L1X: {e}', throttle_duration_sec=10.0)
            return
        if dist is None:
            return
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = self.fov
        msg.min_range = 0.04
        msg.max_range = self.max_range
        msg.range = float(dist)
        self.range_pub.publish(msg)

    def destroy_node(self):
        sensor = getattr(self, 'sensor', None)
        if sensor is not None and not self.mock_mode:
            try:
                sensor.stop_ranging()
                sensor.close()
            except Exception:  # noqa: BLE001 - shutting down anyway
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VL53L1XNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
