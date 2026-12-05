#!/usr/bin/env python3
"""HDC1080 (Texas Instruments) temperature and humidity over I2C.

The measurement is started by writing the register pointer 0x00 (temperature; with the MODE
bit set the chip then measures humidity too) and read after the conversion time as 4 bytes
WITHOUT writing the pointer again: a pointer write starts a new conversion, and while
converting the chip does not acknowledge a read (datasheet 8.5.1). So the read is a plain
I2C read (i2c_rdwr), not read_i2c_block_data, which writes the pointer first.
"""
import math
import time

from sensor_msgs.msg import RelativeHumidity, Temperature

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_commons.run import run_node
from xpi_commons.sensor_node import SensorNode

REG_TEMPERATURE = 0x00
REG_CONFIG = 0x02
REG_MANUFACTURER_ID = 0xFE      # 0x5449 ("TI")
REG_DEVICE_ID = 0xFF            # 0x1050
MANUFACTURER_ID = 0x5449
DEVICE_ID = 0x1050
# MODE = 1 (temperature then humidity on one trigger), 14-bit both, heater off
CONFIG = 0x1000
CONVERSION_S = 0.020            # 6.35 ms + 6.5 ms at 14 bits, with margin


def temperature_c(raw):
    """Temperature register to degrees C: raw / 2^16 * 165 - 40."""
    return raw / 65536.0 * 165.0 - 40.0


def humidity_percent(raw):
    """Humidity register to %RH: raw / 2^16 * 100."""
    return raw / 65536.0 * 100.0


class HDC1080Node(SensorNode):
    def __init__(self):
        super().__init__('hdc1080_node')

        # Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x40)
        self.declare_parameter('update_rate', 1.0)
        self.declare_parameter('frame_id', 'hdc1080_link')
        self.declare_parameter('mock_hardware', False)

        self.bus_num = self.get_parameter('i2c_bus').value
        self.addr = self.get_parameter('i2c_address').value
        update_rate = self.get_parameter('update_rate').value
        if not update_rate > 0:
            raise ValueError(f'update_rate must be > 0 Hz, got {update_rate}')
        self.frame_id = self.get_parameter('frame_id').value

        # Hardware setup: no bus, no chip or another chip at the address stops the node
        self.bus = get_smbus(self.bus_num, mock=self.get_parameter('mock_hardware').value)
        self.mock_mode = self.bus.mock_mode
        if self.mock_mode:
            self.get_logger().warning('HDC1080: running in MOCK mode, publishing simulated data.')
            self.mock_t0 = time.monotonic()
        else:
            try:
                self.init_chip()
            except Exception as e:  # noqa: BLE001 - any bus error
                self.bus.close()
                hardware_unavailable(self, f'HDC1080 at 0x{self.addr:02X} on I2C bus {self.bus_num}', e)
            self.get_logger().info(f'HDC1080: initialized on bus {self.bus_num} at 0x{self.addr:02X}')

        # Publishers
        self.temp_pub = self.create_publisher(Temperature, '~/temperature', 10)
        self.hum_pub = self.create_publisher(RelativeHumidity, '~/humidity', 10)

        # Timer
        self.create_timer(1.0 / update_rate, self.read_data)

    def _read_word(self, reg):
        msb, lsb = self.bus.read_i2c_block_data(self.addr, reg, 2)
        return (msb << 8) | lsb

    def init_chip(self):
        manufacturer, device = self._read_word(REG_MANUFACTURER_ID), self._read_word(REG_DEVICE_ID)
        if (manufacturer, device) != (MANUFACTURER_ID, DEVICE_ID):
            raise OSError(f'not an HDC1080: manufacturer ID 0x{manufacturer:04X}, device ID '
                          f'0x{device:04X} (expected 0x{MANUFACTURER_ID:04X}, 0x{DEVICE_ID:04X})')
        # the configuration register is 16 bits: MSB first
        self.bus.write_i2c_block_data(self.addr, REG_CONFIG, [CONFIG >> 8, CONFIG & 0xFF])
        time.sleep(0.015)                       # start-up time after the configuration

    def measure(self):
        """(temperature C, humidity %) from one triggered conversion."""
        from smbus2 import i2c_msg
        self.bus.write_byte(self.addr, REG_TEMPERATURE)        # pointer 0x00: starts the conversion
        time.sleep(CONVERSION_S)
        msg = i2c_msg.read(self.addr, 4)                       # no pointer write: see the docstring
        self.bus.i2c_rdwr(msg)
        t_msb, t_lsb, h_msb, h_lsb = list(msg)
        return temperature_c((t_msb << 8) | t_lsb), humidity_percent((h_msb << 8) | h_lsb)

    def read_data(self):
        if self.mock_mode:
            t = time.monotonic() - self.mock_t0
            self.publish_data(22.0 + 2.0 * math.sin(t / 10.0), 45.0 + 5.0 * math.cos(t / 15.0))
            return
        try:
            temp, hum = self.measure()
        except Exception as e:  # noqa: BLE001 - a bus error: no reading this time
            self.get_logger().error(f'HDC1080: read error: {e}', throttle_duration_sec=10.0)
            return
        self.publish_data(temp, hum)

    def publish_data(self, temp, hum):
        now = self.get_clock().now().to_msg()

        t_msg = Temperature()
        t_msg.header.stamp = now
        t_msg.header.frame_id = self.frame_id
        t_msg.temperature = float(temp)
        self.temp_pub.publish(t_msg)

        h_msg = RelativeHumidity()
        h_msg.header.stamp = now
        h_msg.header.frame_id = self.frame_id
        h_msg.relative_humidity = float(hum) / 100.0  # Standard: 0.0 to 1.0
        self.hum_pub.publish(h_msg)

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    return run_node(HDC1080Node, args)


if __name__ == '__main__':
    main()
