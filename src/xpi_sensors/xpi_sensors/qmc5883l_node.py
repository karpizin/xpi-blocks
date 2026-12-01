#!/usr/bin/env python3
"""QMC5883L 3-axis magnetometer (I2C 0x0D): calibrated magnetic field and compass heading.

Hard/soft-iron calibration: call ``~/calibrate_mag`` and turn the robot through a full circle (or
two) within ``mag_calibration_time``; the result is saved to ``calibration_file`` and loaded at
every start. See mag_calibration.py.
"""
import math
import os
import time

import rclpy
from sensor_msgs.msg import MagneticField
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_commons.sensor_node import SensorNode
from xpi_sensors.mag_calibration import MagCalibration, MagCalibrator, heading_deg

LSB_PER_GAUSS = 12000.0            # +-2 G range (datasheet: 12000 LSB/G at 2 G, 3000 at 8 G)
UT_PER_LSB = 100.0 / LSB_PER_GAUSS  # 1 G = 100 uT


class _SimulatedBus:
    """mock_hardware: a robot turning slowly in a 40 uT horizontal field, with a hard-iron offset
    of (15, -10, 5) uT and an x axis 20 % more sensitive than y."""
    mock_mode = True

    def __init__(self):
        self.t0 = time.monotonic()

    def write_byte_data(self, addr, reg, value):
        pass

    def read_byte_data(self, addr, reg):
        return 0x01                       # data ready

    def read_i2c_block_data(self, addr, reg, n):
        yaw = math.radians(20.0 * (time.monotonic() - self.t0))     # 20 deg/s
        ut = (40.0 * math.cos(yaw) * 1.2 + 15.0, -40.0 * math.sin(yaw) - 10.0, -30.0 + 5.0)
        out = []
        for v in ut:
            raw = int(round(v / UT_PER_LSB)) & 0xFFFF
            out += [raw & 0xFF, raw >> 8]
        return out


class QMC5883LNode(SensorNode):
    ADDR = 0x0D

    # Registers
    REG_X_LSB = 0x00
    REG_STATUS = 0x06
    REG_CONFIG_1 = 0x09   # Control Register 1
    REG_CONFIG_2 = 0x0A   # Control Register 2 (Reset)
    REG_RESET = 0x0B      # SET/RESET Period

    def __init__(self):
        super().__init__('qmc5883l_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', self.ADDR)
        self.declare_parameter('polling_rate', 10.0)
        self.declare_parameter('declination_deg', 0.0)       # east positive: magnetic -> true north
        self.declare_parameter('heading_offset_deg', 0.0)    # sensor mounted turned on the robot
        self.declare_parameter('frame_id', 'mag_link')
        self.declare_parameter('calibration_file', '~/.config/xpi/qmc5883l_mag_calibration.json')
        self.declare_parameter('mag_calibration_time', 30.0)  # s to turn the robot around
        self.declare_parameter('mock_hardware', False)

        self.bus_id = self.get_parameter('i2c_bus').value
        self.address = int(self.get_parameter('i2c_address').value)
        self.rate = float(self.get_parameter('polling_rate').value)
        if self.rate <= 0:
            raise ValueError(f'polling_rate must be > 0, got {self.rate}')
        self.declination = float(self.get_parameter('declination_deg').value)
        self.heading_offset = float(self.get_parameter('heading_offset_deg').value)
        self.frame_id = self.get_parameter('frame_id').value
        path = str(self.get_parameter('calibration_file').value).strip()
        self.calibration_file = os.path.expanduser(path) if path else ''
        self.calibrator = MagCalibrator(float(self.get_parameter('mag_calibration_time').value))
        self.calibration = self._load_calibration()

        self.mag_pub = self.create_publisher(MagneticField, '~/magnetic_field', 10)
        self.heading_pub = self.create_publisher(Float32, '~/heading', 10)
        self.create_service(Trigger, '~/calibrate_mag', self.on_calibrate)

        mock = bool(self.get_parameter('mock_hardware').value)
        try:
            self.bus = _SimulatedBus() if mock else get_smbus(self.bus_id)
            self.bus.write_byte_data(self.address, self.REG_CONFIG_2, 0x80)   # soft reset
            time.sleep(0.1)
            self.bus.write_byte_data(self.address, self.REG_RESET, 0x01)      # SET/RESET period
            # continuous mode (0x01), 50 Hz (0x04), +-2 G (0x00), oversampling 512 (0x00)
            self.bus.write_byte_data(self.address, self.REG_CONFIG_1, 0x0D)
        except Exception as e:      # noqa: BLE001 - no bus, NACK
            hardware_unavailable(self, f'QMC5883L at 0x{self.address:02X} on I2C bus {self.bus_id}', e)

        self.timer = self.create_timer(1.0 / self.rate, self.timer_callback)
        state = (f'calibrated ({self.calibration.axes})' if self.calibration.axes
                 else 'NOT calibrated: call ~/calibrate_mag and turn the robot around')
        self.get_logger().info(f'QMC5883L on bus {self.bus_id}, {state}{" (MOCK)" if mock else ""}')

    # --- calibration -----------------------------------------------------------------------
    def _load_calibration(self):
        if self.calibration_file and os.path.exists(self.calibration_file):
            try:
                cal = MagCalibration.load(self.calibration_file)
                self.get_logger().info(f'magnetometer calibration loaded from {self.calibration_file}')
                return cal
            except (OSError, ValueError) as e:
                self.get_logger().warning(f'ignoring magnetometer calibration {self.calibration_file}: {e}')
        return MagCalibration(axes='')

    def on_calibrate(self, request, response):
        self.calibrator.begin(time.monotonic())
        response.success = True
        response.message = (f'collecting for {self.calibrator.duration:g} s: turn the robot through a '
                            'full circle (or two), slowly')
        self.get_logger().info(response.message)
        return response

    def _calibration_sample(self, raw_ut):
        if not self.calibrator.add(time.monotonic(), raw_ut):
            return
        try:
            cal = self.calibrator.finish()
        except ValueError as e:
            self.get_logger().warning(f'magnetometer calibration failed, keeping the old one: {e}')
            return
        self.calibration = cal
        where = ''
        if self.calibration_file:
            try:
                cal.save(self.calibration_file)
                where = f', saved to {self.calibration_file}'
            except OSError as e:
                self.get_logger().warning(f'could not save the magnetometer calibration: {e}')
        missing = ''.join(a for a in 'xyz' if a not in cal.axes)
        note = f' ({missing} not turned through: left uncorrected)' if missing else ''
        self.get_logger().info(f'magnetometer calibrated: offset ({", ".join(f"{v:.1f}" for v in cal.offset)}) uT, '
                               f'scale ({", ".join(f"{v:.2f}" for v in cal.scale)}){note}{where}')

    # --- readout -----------------------------------------------------------------------------
    def timer_callback(self):
        try:
            status = self.bus.read_byte_data(self.address, self.REG_STATUS)
            if not (status & 0x01):
                return
            data = self.bus.read_i2c_block_data(self.address, self.REG_X_LSB, 6)
        except OSError as e:
            self.get_logger().warning(f'QMC5883L read error: {e}', throttle_duration_sec=5.0)
            return
        raw_ut = tuple(self.to_int16(data[i], data[i + 1]) * UT_PER_LSB for i in (0, 2, 4))
        self._calibration_sample(raw_ut)
        m = self.calibration.apply(raw_ut)

        msg = MagneticField()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z = (v * 1e-6 for v in m)
        self.mag_pub.publish(msg)

        h = heading_deg(m, None, self.declination, self.heading_offset)
        if math.isfinite(h):
            self.heading_pub.publish(Float32(data=float(h)))

    @staticmethod
    def to_int16(lsb, msb):
        val = (msb << 8) | lsb
        return val - 65536 if val > 32767 else val


def main(args=None):
    rclpy.init(args=args)
    node = QMC5883LNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
