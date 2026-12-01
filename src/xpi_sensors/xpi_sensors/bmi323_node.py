"""Bosch BMI323 IMU with an optional BMM350 magnetometer on the same I2C bus.

Covers the DFRobot Fermion SEN0695 (BMI323 + BMM350) and SEN0697 (+ BMP581, use a barometer
node for that), and any BMI323 / BMM350 breakout. Publishes sensor_msgs/Imu with the gyro bias
measured at start removed and an orientation from a built-in Madgwick filter, and
sensor_msgs/MagneticField.
"""
import math
import os
import time

import rclpy
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Imu, MagneticField, Temperature
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_sensors import bmi323, bmm350, imu_fusion
from xpi_sensors.mag_calibration import MagCalibration, MagCalibrator, heading_deg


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
        self.declare_parameter('mag_calibration_file', '~/.config/xpi/bmm350_mag_calibration.json')
        self.declare_parameter('mag_calibration_time', 30.0)  # s to turn the robot around
        self.declare_parameter('declination_deg', 0.0)        # east positive: magnetic -> true north
        self.declare_parameter('heading_offset_deg', 0.0)     # board mounted turned on the robot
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
        self.last_accel = None
        if self.mag is not None:
            path = str(self.get_parameter('mag_calibration_file').value).strip()
            self.mag_calibration_file = os.path.expanduser(path) if path else ''
            self.mag_calibrator = MagCalibrator(float(self.get_parameter('mag_calibration_time').value))
            self.mag_calibration = self._load_mag_calibration()
            self.declination = float(self.get_parameter('declination_deg').value)
            self.heading_offset = float(self.get_parameter('heading_offset_deg').value)
            self.heading_pub = self.create_publisher(Float32, '~/heading', 10)
            self.create_service(Trigger, '~/calibrate_mag', self.on_calibrate_mag)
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
        self.last_accel = acc                          # tilt compensation of the heading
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
        except OSError as e:
            self.get_logger().warning(f'BMM350 read failed: {e}', throttle_duration_sec=5.0)
            return
        self._mag_calibration_sample((x, y, z))
        x, y, z = self.mag_calibration.apply((x, y, z))
        self.last_mag = (x, y, z)                      # calibrated, for the 9-axis fusion
        msg = MagneticField()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z = x * 1e-6, y * 1e-6, z * 1e-6
        self.mag_pub.publish(msg)
        h = heading_deg((x, y, z), self.last_accel, self.declination, self.heading_offset)
        if math.isfinite(h):
            self.heading_pub.publish(Float32(data=float(h)))

    # --- magnetometer calibration -------------------------------------------------------------
    def _load_mag_calibration(self):
        if self.mag_calibration_file and os.path.exists(self.mag_calibration_file):
            try:
                cal = MagCalibration.load(self.mag_calibration_file)
                self.get_logger().info(f'magnetometer calibration loaded from {self.mag_calibration_file}')
                return cal
            except (OSError, ValueError) as e:
                self.get_logger().warning(f'ignoring magnetometer calibration {self.mag_calibration_file}: {e}')
        return MagCalibration(axes='')

    def on_calibrate_mag(self, request, response):
        self.mag_calibrator.begin(time.monotonic())
        response.success = True
        response.message = (f'collecting for {self.mag_calibrator.duration:g} s: turn the robot through '
                            'a full circle (or two), slowly')
        self.get_logger().info(response.message)
        return response

    def _mag_calibration_sample(self, raw):
        if not self.mag_calibrator.add(time.monotonic(), raw):
            return
        try:
            cal = self.mag_calibrator.finish()
        except ValueError as e:
            self.get_logger().warning(f'magnetometer calibration failed, keeping the old one: {e}')
            return
        self.mag_calibration = cal
        where = ''
        if self.mag_calibration_file:
            try:
                cal.save(self.mag_calibration_file)
                where = f', saved to {self.mag_calibration_file}'
            except OSError as e:
                self.get_logger().warning(f'could not save the magnetometer calibration: {e}')
        self.get_logger().info(f'magnetometer calibrated: offset ({", ".join(f"{v:.1f}" for v in cal.offset)}) uT, '
                               f'scale ({", ".join(f"{v:.2f}" for v in cal.scale)}), axes {cal.axes}{where}')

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
