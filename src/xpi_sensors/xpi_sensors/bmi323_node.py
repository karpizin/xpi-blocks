"""Bosch BMI323 IMU with an optional BMM350 magnetometer on the same I2C bus.

Covers the DFRobot Fermion SEN0695 (BMI323 + BMM350) and SEN0697 (+ BMP581, use a barometer
node for that), and any BMI323 / BMM350 breakout. Publishes sensor_msgs/Imu with the gyro bias
measured at start removed and an orientation from a built-in Madgwick filter, and
sensor_msgs/MagneticField.
"""
import math
import time

import rclpy
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Imu, MagneticField, Temperature
from std_srvs.srv import Trigger

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_sensors import bmi323, bmm350, imu_fusion


class _SimulatedBus:
    """mock_hardware: a board lying flat, slowly yawing; field of about 50 uT."""
    mock_mode = True

    def __init__(self):
        self.t0 = time.monotonic()
        self.otp_index = 0
        self.fgr = False

    def write_i2c_block_data(self, addr, reg, data):
        pass

    def write_byte_data(self, addr, reg, value):
        if reg == bmm350.REG_OTP_CMD:
            self.otp_index = value & 0x1F

    def read_i2c_block_data(self, addr, reg, length):
        t = time.monotonic() - self.t0
        if addr in bmi323.ADDRESSES:
            if reg == bmi323.REG_CHIP_ID:
                words = [bmi323.CHIP_ID]
            elif reg == bmi323.REG_ACC_DATA_X:
                g = 32768 / 8 / bmi323.G             # LSB per m/s^2 at +-8 g
                dps = 32768 / 2000                   # LSB per deg/s at 2000 deg/s
                spin = 10 if t > 5 else 0            # still at first: the gyro calibration
                words = [int(0.05 * g * math.sin(t)), 0, int(bmi323.G * g),
                         int(0.5 * dps), 0, int(spin * dps), int((24.0 - 23) * 512)]
            else:
                words = [0]
            data = []
            for w in words:
                w &= 0xFFFF
                data += [w & 0xFF, w >> 8]
            return ([0, 0] + data + [0] * length)[:length]
        if reg == bmm350.REG_CHIP_ID:
            data = [bmm350.CHIP_ID]
        elif reg == bmm350.REG_OTP_STATUS:
            data = [bmm350.OTP_STATUS_DONE]
        elif reg == bmm350.REG_PMU_STATUS_0:
            data = [bmm350.PMU_FGR << 5 if self.fgr else bmm350.PMU_BR << 5]
            self.fgr = not self.fgr
        elif reg == bmm350.REG_MAG_X_XLSB:
            gains = bmm350.lsb_to_ut_degc()
            yaw = math.radians(10 * t)
            values = [30 * math.cos(yaw) / gains[0], -30 * math.sin(yaw) / gains[1], -40 / gains[2],
                      (24.0 + 25.49) / gains[3]]
            data = []
            for v in values:
                v = int(v) & 0xFFFFFF
                data += [v & 0xFF, (v >> 8) & 0xFF, v >> 16]
        else:
            data = [0]
        return ([0, 0] + data + [0] * length)[:length]


class BMI323Node(SensorNode):
    def __init__(self):
        super().__init__('bmi323_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', -1)          # -1: try 0x68, then 0x69
        self.declare_parameter('magnetometer', True)       # use a BMM350 if one answers
        self.declare_parameter('mag_address', -1)          # -1: try 0x14, then 0x15
        self.declare_parameter('publish_rate', 50.0)       # Hz, Imu messages
        self.declare_parameter('accel_range', 8)           # g: 2, 4, 8, 16
        self.declare_parameter('gyro_range', 2000)         # deg/s: 125, 250, 500, 1000, 2000
        self.declare_parameter('mag_rate', 25.0)           # Hz: 1.5625 .. 400
        self.declare_parameter('mag_averaging', 4)         # 1, 2, 4, 8
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('calibrate_gyro', True)       # measure the gyro bias at start (keep still)
        self.declare_parameter('gyro_calibration_time', 2.0)  # s
        self.declare_parameter('orientation', True)           # Madgwick filter -> Imu orientation
        self.declare_parameter('madgwick_beta', 0.1)          # higher: trusts the accelerometer more
        self.declare_parameter('use_magnetometer', False)     # 9-axis fusion (calibrate the magnetometer first)
        self.declare_parameter('mag_axes', 'x,y,z')           # BMM350 axes in the BMI323 frame

        rate = float(self.get_parameter('publish_rate').value)
        odr = bmi323.odr_for(rate) if rate > 0 else None
        if odr is None:
            raise ValueError(f'publish_rate must be > 0, got {rate}')
        mag_rate = float(self.get_parameter('mag_rate').value)
        if mag_rate not in bmm350.ODRS:
            raise ValueError(f'mag_rate must be one of {sorted(bmm350.ODRS)} Hz, got {mag_rate}')
        self.frame_id = self.get_parameter('frame_id').value
        bus_id = self.get_parameter('i2c_bus').value
        mock = bool(self.get_parameter('mock_hardware').value)
        address = int(self.get_parameter('i2c_address').value)
        self.mag = None
        try:
            bus = _SimulatedBus() if mock else get_smbus(bus_id)
            if address < 0:
                address = bmi323.probe(bus)
                if address is None:
                    raise OSError('no BMI323 answers at 0x68 or 0x69')
            self.imu = bmi323.BMI323(bus, address, int(self.get_parameter('accel_range').value),
                                     int(self.get_parameter('gyro_range').value), odr)
        except ValueError:
            raise
        except Exception as e:      # noqa: BLE001 - no bus, NACK, wrong chip
            hardware_unavailable(self, f'BMI323 on I2C bus {bus_id}', e)

        if self.get_parameter('magnetometer').value:
            mag_address = int(self.get_parameter('mag_address').value)
            try:
                if mag_address < 0:
                    mag_address = bmm350.probe(bus)
                if mag_address is None:
                    self.get_logger().warning('no BMM350 at 0x14/0x15: publishing without ~/mag '
                                              '(set magnetometer: false to silence this)')
                else:
                    self.mag = bmm350.BMM350(bus, mag_address, odr=mag_rate,
                                             averaging=int(self.get_parameter('mag_averaging').value))
            except ValueError:
                raise
            except Exception as e:  # noqa: BLE001 - asked for a magnetometer that does not work
                hardware_unavailable(self, f'BMM350 on I2C bus {bus_id}', e)

        self.mag_axes = imu_fusion.parse_axes(self.get_parameter('mag_axes').value)
        self.use_mag = bool(self.get_parameter('use_magnetometer').value) and self.mag is not None
        self.last_mag = None
        self.fusion = imu_fusion.ImuProcessor(
            calibrate=bool(self.get_parameter('calibrate_gyro').value),
            duration=float(self.get_parameter('gyro_calibration_time').value),
            orientation=bool(self.get_parameter('orientation').value),
            beta=float(self.get_parameter('madgwick_beta').value),
            use_mag=self.use_mag)
        self.create_service(Trigger, '~/calibrate_gyro', imu_fusion.recalibrate_service(self.fusion))
        self.imu_pub = self.create_publisher(Imu, '~/imu', 10)
        self.temp_pub = self.create_publisher(Temperature, '~/temperature', 10)
        self.create_timer(1.0 / rate, self.imu_callback)
        if self.mag is not None:
            self.mag_pub = self.create_publisher(MagneticField, '~/mag', 10)
            self.create_timer(1.0 / min(mag_rate, rate), self.mag_callback)
        self.temp_div = max(1, int(rate))             # temperature about once per second
        self.ticks = 0
        mag = f', BMM350 at 0x{self.mag.address:02X} ({mag_rate} Hz)' if self.mag else ''
        self.get_logger().info(f'BMI323 at 0x{address:02X} on bus {bus_id}, ODR {odr} Hz'
                               f'{mag}{" (MOCK)" if mock else ""}')

    def imu_callback(self):
        try:
            acc, gyr, temp = self.imu.read_all()
        except OSError as e:
            self.get_logger().warning(f'BMI323 read failed: {e}', throttle_duration_sec=5.0)
            return
        stamp = self.get_clock().now().to_msg()
        msg = Imu()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        gyr, q, event = self.fusion.process(time.monotonic(), gyr, acc, self.last_mag)
        imu_fusion.report(self, self.fusion, event)
        imu_fusion.fill_orientation(msg, q, self.use_mag)
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = acc
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyr
        self.imu_pub.publish(msg)
        self.ticks += 1
        if temp is not None and self.ticks % self.temp_div == 0:
            t = Temperature()
            t.header.stamp, t.header.frame_id = stamp, self.frame_id
            t.temperature = float(temp)
            self.temp_pub.publish(t)

    def mag_callback(self):
        try:
            x, y, z, _t = self.mag.read_compensated()
            x, y, z = self.mag_axes((x, y, z))
            self.last_mag = (x, y, z)
        except OSError as e:
            self.get_logger().warning(f'BMM350 read failed: {e}', throttle_duration_sec=5.0)
            return
        msg = MagneticField()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z = x * 1e-6, y * 1e-6, z * 1e-6
        self.mag_pub.publish(msg)

    def destroy_node(self):
        for dev in (getattr(self, 'imu', None), getattr(self, 'mag', None)):
            if dev is not None:
                try:
                    dev.shutdown()
                except OSError:
                    pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BMI323Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
