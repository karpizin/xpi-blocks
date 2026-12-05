#!/usr/bin/env python3
"""IP5306 power bank IC (T-Power and similar Raspberry Pi power HATs, M5Stack) over I2C.

The I2C version of the IP5306 reports the battery as its four level LEDs, not a percentage:
the high nibble of register 0x78 (0x00 = 100 %, 0x80 = 75 %, 0xC0 = 50 %, 0xE0 = 25 %, other
values = below 25 %), and charging in bit 3 of register 0x70. The register map is the one the
M5Stack driver uses; there is no public English datasheet of the I2C registers. The chip does
not report the battery voltage, so BatteryState.voltage is NaN (unknown), not a made-up value.
"""
import math

from sensor_msgs.msg import BatteryState

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_commons.run import run_node
from xpi_commons.sensor_node import SensorNode

REG_READ0 = 0x70            # bit 3: charging
REG_READ_LEVEL = 0x78       # bits 7..4: the level LEDs
LEVELS = {0x00: 1.0, 0x80: 0.75, 0xC0: 0.5, 0xE0: 0.25}


def battery_fraction(reg78):
    """Register 0x78 to the charge level as BatteryState.percentage (0..1)."""
    return LEVELS.get(reg78 & 0xF0, 0.0)


class IP5306Node(SensorNode):
    """
    ROS2 Node for IP5306 Power Bank IC.
    Commonly used in T-Power and other RPi Power HATs.
    I2C Address: 0x75
    """
    def __init__(self):
        super().__init__('ip5306_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x75)
        self.declare_parameter('update_rate', 1.0)  # Hz
        self.declare_parameter('mock_hardware', False)

        self.bus_num = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('i2c_address').value
        rate = self.get_parameter('update_rate').value
        if not rate > 0:
            raise ValueError(f'update_rate must be > 0 Hz, got {rate}')

        # No bus or no chip stops the node: a missing power HAT must not read as an empty battery
        self.bus = get_smbus(self.bus_num, mock=self.get_parameter('mock_hardware').value)
        self.mock_mode = self.bus.mock_mode
        if self.mock_mode:
            self.get_logger().warning('IP5306: running in MOCK mode, publishing a simulated battery.')
        else:
            try:
                self.bus.read_byte_data(self.address, REG_READ_LEVEL)
            except Exception as e:  # noqa: BLE001 - any bus error
                self.bus.close()
                hardware_unavailable(self, f'IP5306 at 0x{self.address:02X} on I2C bus {self.bus_num}', e)
            self.get_logger().info(f'IP5306 initialized on bus {self.bus_num} at 0x{self.address:02X}')

        # Publishers
        self.battery_pub = self.create_publisher(BatteryState, '~/battery', 10)
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

    def read_state(self):
        """(fraction 0..1, charging) from the chip."""
        if self.mock_mode:
            return 0.75, False
        level = self.bus.read_byte_data(self.address, REG_READ_LEVEL)
        status = self.bus.read_byte_data(self.address, REG_READ0)
        return battery_fraction(level), bool(status & 0x08)

    def timer_callback(self):
        try:
            fraction, charging = self.read_state()
        except Exception as e:  # noqa: BLE001 - a bus error: no reading this time
            self.get_logger().error(f'IP5306: read error: {e}', throttle_duration_sec=10.0)
            return

        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = fraction
        msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                   else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        msg.voltage = math.nan          # not reported by the IP5306
        msg.present = True
        self.battery_pub.publish(msg)

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    return run_node(IP5306Node, args)


if __name__ == '__main__':
    main()
