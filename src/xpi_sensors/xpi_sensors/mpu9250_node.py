import rclpy

from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Imu, MagneticField, Temperature
from std_srvs.srv import Trigger
import time
import math
from xpi_commons.hardware import hardware_unavailable
from xpi_sensors import imu_fusion

# Try to import the hardware library
try:
    from mpu9250_jmdev.registers import AK8963_ADDRESS
    from mpu9250_jmdev.mpu_9250 import MPU9250
    HAS_HARDWARE = True
except ImportError:
    HAS_HARDWARE = False

class MPU9250Node(SensorNode):
    """
    ROS2 Node for the MPU9250 9-DOF IMU.
    Publishes acceleration, angular velocity, and magnetic field data.
    """

    def __init__(self):
        super().__init__('mpu9250_node')

        # Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x68)
        self.declare_parameter('publish_rate', 20.0) # Hz
        self.declare_parameter('frame_id', 'mpu9250_link')
        self.declare_parameter('mock_hardware', not HAS_HARDWARE)
        self.declare_parameter('calibrate_gyro', True)       # measure the gyro bias at start (keep still)
        self.declare_parameter('gyro_calibration_time', 2.0)  # s
        self.declare_parameter('orientation', True)           # Madgwick filter -> Imu orientation
        self.declare_parameter('madgwick_beta', 0.1)          # higher: trusts the accelerometer more
        self.declare_parameter('use_magnetometer', False)     # 9-axis fusion (calibrate the magnetometer first)
        self.declare_parameter('mag_axes', 'y,x,-z')          # AK8963 axes in the accel/gyro frame

        self.rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.mock_mode = self.get_parameter('mock_hardware').value
        # 0x68 with AD0 low, 0x69 with AD0 high; the AK8963 magnetometer stays at 0x0C
        self.i2c_address = int(self.get_parameter('i2c_address').value)
        if self.i2c_address not in (0x68, 0x69):
            raise ValueError(f'MPU9250 i2c_address must be 0x68 or 0x69, got {self.i2c_address:#x}')

        # Hardware Setup
        if self.mock_mode:
            self.get_logger().warn('MPU9250: Running in MOCK mode.')
            self.mock_time = time.monotonic()
        else:
            if not HAS_HARDWARE:
                self.get_logger().error('MPU9250 library not found. Install with: pip install mpu9250-jmdev')
                raise RuntimeError('Library missing')
            
            try:
                # Initialize using the library
                self.mpu = MPU9250(
                    address_ak=AK8963_ADDRESS, 
                    address_mpu_master=self.i2c_address,
                    bus=self.get_parameter('i2c_bus').value,
                    debug=False
                )
                self.mpu.configure()
                self.get_logger().info('MPU9250 initialized successfully.')
            except Exception as e:
                if not self.mock_mode:
                    hardware_unavailable(self, 'MPU9250', e)
                self.get_logger().error(f'Failed to initialize MPU9250 hardware: {e}')

        self.mag_axes = imu_fusion.parse_axes(self.get_parameter('mag_axes').value)
        self.use_mag = bool(self.get_parameter('use_magnetometer').value)
        self.fusion = imu_fusion.ImuProcessor(
            calibrate=bool(self.get_parameter('calibrate_gyro').value),
            duration=float(self.get_parameter('gyro_calibration_time').value),
            orientation=bool(self.get_parameter('orientation').value),
            beta=float(self.get_parameter('madgwick_beta').value),
            use_mag=self.use_mag)
        self.create_service(Trigger, '~/calibrate_gyro', imu_fusion.recalibrate_service(self.fusion))

        # Publishers
        self.imu_pub = self.create_publisher(Imu, '~/imu', 10)
        self.mag_pub = self.create_publisher(MagneticField, '~/mag', 10)
        self.temp_pub = self.create_publisher(Temperature, '~/temp', 10)

        # Timer
        self.timer = self.create_timer(1.0 / self.rate, self.timer_callback)

    def timer_callback(self):
        try:
            if self.mock_mode:
                # Simulate some movement
                t = time.monotonic() - self.mock_time
                accel = [0.0, 0.0, 1.0]           # g, as the library returns it
                gyro = [0.1 * math.sin(t), 0.0, 0.0]
                mag = [20.0, 30.0, -10.0]
                temp = 25.0 + math.sin(t)
            else:
                # Read hardware
                accel = self.mpu.readAccelerometerMaster() # [x, y, z] in m/s^2? No, g usually.
                gyro = self.mpu.readGyroscopeMaster() # [x, y, z] in dps
                mag = self.mpu.readMagnetometerMaster() # [x, y, z] in uT
                temp = self.mpu.readTemperatureMaster()

            current_time = self.get_clock().now().to_msg()

            # 1. IMU Message
            imu_msg = Imu()
            imu_msg.header.stamp = current_time
            imu_msg.header.frame_id = self.frame_id
            
            # Linear Acceleration (convert g to m/s^2 if needed, jmdev returns g)
            imu_msg.linear_acceleration.x = float(accel[0]) * 9.80665
            imu_msg.linear_acceleration.y = float(accel[1]) * 9.80665
            imu_msg.linear_acceleration.z = float(accel[2]) * 9.80665
            
            # Angular Velocity (convert dps to rad/s), bias removed; orientation from the filter
            a = imu_msg.linear_acceleration
            mag_imu = self.mag_axes([float(v) for v in mag])      # magnetometer in the IMU axes
            rates, q, event = self.fusion.process(
                time.monotonic(), tuple(math.radians(float(g)) for g in gyro), (a.x, a.y, a.z), mag_imu)
            imu_fusion.report(self, self.fusion, event)
            imu_msg.angular_velocity.x, imu_msg.angular_velocity.y, imu_msg.angular_velocity.z = rates
            imu_fusion.fill_orientation(imu_msg, q, self.use_mag)
            
            self.imu_pub.publish(imu_msg)

            # 2. Magnetic Field Message (convert uT to Tesla)
            mag_msg = MagneticField()
            mag_msg.header.stamp = current_time
            mag_msg.header.frame_id = self.frame_id
            # in the frame of the Imu message (AK8963 axes realigned by mag_axes)
            mag_msg.magnetic_field.x = mag_imu[0] * 1e-6
            mag_msg.magnetic_field.y = mag_imu[1] * 1e-6
            mag_msg.magnetic_field.z = mag_imu[2] * 1e-6
            self.mag_pub.publish(mag_msg)

            # 3. Temperature
            temp_msg = Temperature()
            temp_msg.header.stamp = current_time
            temp_msg.header.frame_id = self.frame_id
            temp_msg.temperature = float(temp)
            self.temp_pub.publish(temp_msg)

        except Exception as e:
            self.get_logger().error(f'Error reading MPU9250: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = MPU9250Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
