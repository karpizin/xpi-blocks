import rclpy

from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3
from std_msgs.msg import String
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

        self.publish_rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.mock_mode = self.get_parameter('mock_hardware').value

        # Hardware Setup
        if self.mock_mode:
            self.get_logger().warn('BNO055: Running in MOCK mode.')
            self.mock_time = time.monotonic()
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

        # Publishers
        self.imu_pub = self.create_publisher(Imu, '~/imu', 10)
        self.euler_pub = self.create_publisher(Vector3, '~/euler', 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)

        # Timer
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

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
                sys, gyro_cal, accel_cal, mag_cal = (3, 3, 3, 3)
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
