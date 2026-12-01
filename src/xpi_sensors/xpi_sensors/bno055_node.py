import json
import os

import rclpy

from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3
from std_msgs.msg import String
from std_srvs.srv import Trigger
import time
import math
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import blinka_i2c

# Try to import the hardware library
try:
    import adafruit_bno055
    HAS_HARDWARE = True
except ImportError:
    HAS_HARDWARE = False

DEFAULT_CALIBRATION_FILE = '~/.config/xpi/bno055_calibration.json'
CALIBRATION_KEYS = ('offsets_accelerometer', 'offsets_magnetometer', 'offsets_gyroscope',
                    'radius_accelerometer', 'radius_magnetometer')


def _int16(v):
    return isinstance(v, int) and not isinstance(v, bool) and -32768 <= v <= 32767


def check_calibration(data):
    """The saved profile as {key: tuple or int}; ValueError if anything is missing or odd."""
    if not isinstance(data, dict):
        raise ValueError('not a JSON object')
    out = {}
    for key in CALIBRATION_KEYS:
        v = data.get(key)
        if key.startswith('offsets_'):
            if not (isinstance(v, list) and len(v) == 3 and all(_int16(x) for x in v)):
                raise ValueError(f'{key} must be 3 integers, got {v!r}')
            out[key] = tuple(v)
        else:
            if not (_int16(v) and v > 0):
                raise ValueError(f'{key} must be a positive integer, got {v!r}')
            out[key] = v
    return out


def read_calibration(sensor):
    return {k: (list(getattr(sensor, k)) if k.startswith('offsets_') else int(getattr(sensor, k)))
            for k in CALIBRATION_KEYS}


def write_calibration_file(path, data):
    """Atomic write, so a power cut while saving does not leave half a file."""
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f, indent=1)
    os.replace(tmp, path)


def _valid(values):
    return values is not None and len(values) > 0 and all(v is not None for v in values)


def imu_from_bno055(quat_wxyz, gyro, accel):
    """sensor_msgs/Imu from adafruit_bno055 readings.

    quat_wxyz: ``sensor.quaternion`` (w, x, y, z); gyro: rad/s; accel: m/s^2 with gravity.
    A reading the current fusion mode does not provide (None values) is marked unknown with
    covariance[0] = -1, as sensor_msgs/Imu specifies, instead of publishing zeros.
    """
    msg = Imu()
    if _valid(quat_wxyz):
        w, x, y, z = (float(v) for v in quat_wxyz)
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = w, x, y, z
    else:
        msg.orientation_covariance[0] = -1.0
    if _valid(gyro):
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (float(v) for v in gyro)
    else:
        msg.angular_velocity_covariance[0] = -1.0
    if _valid(accel):
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (float(v) for v in accel)
    else:
        msg.linear_acceleration_covariance[0] = -1.0
    return msg


class _MockBNO055:
    """mock_hardware: calibration offsets in memory; fully calibrated after a few seconds."""

    def __init__(self):
        self.t0 = time.monotonic()
        self.offsets_accelerometer = (-12, 30, -5)
        self.offsets_magnetometer = (150, -80, 410)
        self.offsets_gyroscope = (-1, 2, 0)
        self.radius_accelerometer = 1000
        self.radius_magnetometer = 600

    @property
    def calibration_status(self):
        level = min(3, int((time.monotonic() - self.t0) / 2))
        return (level, 3, level, level)


class BNO055Node(SensorNode):
    """
    ROS2 Node for the BNO055 Intelligent IMU.
    Publishes orientation (Quaternions/Euler), angular velocity, and linear acceleration.
    """

    def __init__(self):
        super().__init__('bno055_node')

        # Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('publish_rate', 20.0) # Hz
        self.declare_parameter('frame_id', 'bno055_link')
        self.declare_parameter('mock_hardware', not HAS_HARDWARE)
        self.declare_parameter('calibration_file', DEFAULT_CALIBRATION_FILE)   # '' = keep nothing
        self.declare_parameter('save_calibration', True)   # save when fully calibrated (3/3/3/3)

        self.publish_rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.mock_mode = self.get_parameter('mock_hardware').value

        # Hardware Setup
        if self.mock_mode:
            self.get_logger().warn('BNO055: Running in MOCK mode.')
            self.mock_time = time.monotonic()
            self.mock_sensor = _MockBNO055()
        else:
            if not HAS_HARDWARE:
                self.get_logger().error('BNO055 libraries not found. Install with: pip install adafruit-circuitpython-bno055')
                raise RuntimeError('Library missing')
            
            try:
                # Initialize I2C and sensor
                bus_id = self.get_parameter('i2c_bus').value
                self.sensor = adafruit_bno055.BNO055_I2C(blinka_i2c(bus_id))
                self.get_logger().info('BNO055 initialized successfully.')
            except Exception as e:
                if not self.mock_mode:
                    hardware_unavailable(self, 'BNO055', e)
                self.get_logger().error(f'Failed to initialize BNO055 hardware: {e}')

        path = str(self.get_parameter('calibration_file').value).strip()
        self.calibration_file = os.path.expanduser(path) if path else ''
        self.auto_save = bool(self.get_parameter('save_calibration').value)
        self.saved_this_run = False
        if self.calibration_file:
            self.restore_calibration()
        self.create_service(Trigger, '~/save_calibration', self.on_save_request)

        # Publishers
        self.imu_pub = self.create_publisher(Imu, '~/imu', 10)
        self.euler_pub = self.create_publisher(Vector3, '~/euler', 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)

        # Timer
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

    # --- calibration profile ------------------------------------------------------------------
    def _sensor(self):
        return self.mock_sensor if self.mock_mode else getattr(self, 'sensor', None)

    def restore_calibration(self):
        if not os.path.exists(self.calibration_file):
            self.get_logger().info(f'BNO055: no saved calibration at {self.calibration_file}; it is '
                                   'saved once the sensor is fully calibrated (status 3/3/3/3)')
            return False
        try:
            with open(self.calibration_file) as f:
                data = check_calibration(json.load(f))
        except (OSError, ValueError) as e:
            self.get_logger().warning(f'BNO055: ignoring calibration file {self.calibration_file}: {e}')
            return False
        sensor = self._sensor()
        if sensor is None:
            return False
        try:
            for key, value in data.items():
                setattr(sensor, key, value)
        except Exception as e:      # noqa: BLE001 - I2C error while writing the offsets
            self.get_logger().warning(f'BNO055: could not restore the calibration: {e}')
            return False
        self.get_logger().info(f'BNO055: calibration restored from {self.calibration_file} (move '
                               'the sensor a little: the magnetometer status rises within seconds)')
        return True

    def save_calibration(self):
        sensor = self._sensor()
        if sensor is None or not self.calibration_file:
            return False, 'no sensor or no calibration_file'
        data = read_calibration(sensor)
        check_calibration(data)
        data['saved'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        write_calibration_file(self.calibration_file, data)
        self.saved_this_run = True
        self.get_logger().info(f'BNO055: calibration saved to {self.calibration_file}')
        return True, f'saved to {self.calibration_file}'

    def on_save_request(self, request, response):
        try:
            sys_c, gyro_c, accel_c, mag_c = self._sensor().calibration_status
            response.success, response.message = self.save_calibration()
            if response.success and min(sys_c, gyro_c, accel_c, mag_c) < 3:
                response.message += (f' (warning: not fully calibrated, status '
                                     f'{sys_c}/{gyro_c}/{accel_c}/{mag_c})')
        except Exception as e:      # noqa: BLE001 - I2C or file error
            response.success, response.message = False, f'save failed: {e}'
        return response

    def _maybe_save(self, status):
        if self.auto_save and self.calibration_file and not self.saved_this_run and min(status) >= 3:
            try:
                self.save_calibration()
            except (OSError, ValueError) as e:
                self.get_logger().warning(f'BNO055: could not save the calibration: {e}',
                                          throttle_duration_sec=60.0)
                self.saved_this_run = True          # do not retry every tick

    def timer_callback(self):
        try:
            if self.mock_mode:
                # Simulate some drift and orientation
                t = time.monotonic() - self.mock_time
                roll = 5.0 * math.sin(t)
                pitch = 3.0 * math.cos(t * 0.5)
                yaw = (t * 10.0) % 360.0
                quat = (1.0, 0.0, 0.0, 0.0)   # w, x, y, z: identity
                gyro = (0.0, 0.0, 0.0)
                accel = (0.0, 0.0, 9.81)
                sys, gyro_cal, accel_cal, mag_cal = self.mock_sensor.calibration_status
            else:
                # Read hardware
                # adafruit_bno055 reads the quaternion registers from 0x20 on: (w, x, y, z)
                quat = self.sensor.quaternion
                euler = self.sensor.euler # yaw, roll, pitch
                gyro = self.sensor.gyro   # rad/s
                # Total acceleration, gravity included, as sensor_msgs/Imu expects (REP-145);
                # linear_acceleration is with gravity removed by the fusion
                accel = self.sensor.acceleration
                sys, gyro_cal, accel_cal, mag_cal = self.sensor.calibration_status
                
                # BNO055 euler is (yaw, roll, pitch)
                yaw, roll, pitch = euler if euler[0] is not None else (0.0, 0.0, 0.0)

            # 1. Publish Imu Message
            imu_msg = imu_from_bno055(quat, gyro, accel)
            imu_msg.header.stamp = self.get_clock().now().to_msg()
            imu_msg.header.frame_id = self.frame_id
            self.imu_pub.publish(imu_msg)

            # 2. Publish Euler (Degrees)
            euler_msg = Vector3()
            euler_msg.x = float(roll)
            euler_msg.y = float(pitch)
            euler_msg.z = float(yaw)
            self.euler_pub.publish(euler_msg)

            self._maybe_save((sys, gyro_cal, accel_cal, mag_cal))

            # 3. Publish Status
            status_msg = String()
            status_msg.data = f"Sys:{sys} G:{gyro_cal} A:{accel_cal} M:{mag_cal}"
            self.status_pub.publish(status_msg)

        except Exception as e:
            self.get_logger().error(f'Error reading BNO055: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = BNO055Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
