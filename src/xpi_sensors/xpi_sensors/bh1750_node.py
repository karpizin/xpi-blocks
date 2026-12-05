#!/usr/bin/env python3
"""BH1750 ambient light sensor over I2C, illuminance in lux.

The BH1750 has no registers: one byte written is a command (power, reset, measurement mode)
and a read returns the last result. So a reading is a plain 2-byte I2C read (i2c_rdwr), not
read_i2c_block_data, which would send the mode byte as a "register" first and restart the
measurement every time. Continuous modes are set once; one-time modes are triggered for each
reading and read after the measurement time. Lux = counts / 1.2, and / 2 again in the
High Resolution Mode 2 modes (0.5 lx steps).
"""
import time

from sensor_msgs.msg import Illuminance

from xpi_commons.hardware import HardwareUnavailableError, hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_commons.run import run_node
from xpi_commons.sensor_node import SensorNode

POWER_ON = 0x01
RESET = 0x07

# name -> (opcode, continuous, counts per lux, max measurement time s)
MODES = {
    'CONTINUOUS_HIGH_RES_MODE': (0x10, True, 1.2, 0.180),
    'CONTINUOUS_HIGH_RES_MODE_2': (0x11, True, 2.4, 0.180),
    'CONTINUOUS_LOW_RES_MODE': (0x13, True, 1.2, 0.024),
    'ONE_TIME_HIGH_RES_MODE': (0x20, False, 1.2, 0.180),
    'ONE_TIME_HIGH_RES_MODE_2': (0x21, False, 2.4, 0.180),
    'ONE_TIME_LOW_RES_MODE': (0x23, False, 1.2, 0.024),
}


def counts_to_lux(counts, mode):
    """Measurement result to lux for a mode name (datasheet: counts / 1.2, mode 2: / 2.4)."""
    return counts / MODES[mode][2]


class BH1750Node(SensorNode):
    """
    ROS2 Driver for BH1750 Light Sensor via I2C.
    Publishes illuminance in Lux.
    """

    def __init__(self):
        super().__init__('bh1750_node')

        # Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x23)  # Default is 0x23, secondary is 0x5C
        self.declare_parameter('publish_rate', 1.0)  # Hz
        self.declare_parameter('frame_id', 'bh1750_link')
        self.declare_parameter('mode', 'CONTINUOUS_HIGH_RES_MODE')  # Mode name
        self.declare_parameter('mock_hardware', False)

        self.i2c_bus_id = self.get_parameter('i2c_bus').value
        self.device_address = self.get_parameter('i2c_address').value
        self.publish_rate = self.get_parameter('publish_rate').value
        if not self.publish_rate > 0:
            raise ValueError(f'publish_rate must be > 0 Hz, got {self.publish_rate}')
        self.frame_id = self.get_parameter('frame_id').value
        self.mode_name = self.get_parameter('mode').value
        if self.mode_name not in MODES:
            raise ValueError(f"mode must be one of {', '.join(MODES)}, got '{self.mode_name}'")
        self.opcode, self.continuous, _, self.measure_s = MODES[self.mode_name]

        # Publisher
        self.pub = self.create_publisher(Illuminance, '~/illuminance', 10)

        # No bus or no sensor stops the node (mock_hardware:=true for simulated data)
        try:
            self.bus = get_smbus(self.i2c_bus_id, mock=self.get_parameter('mock_hardware').value)
        except HardwareUnavailableError as e:
            hardware_unavailable(self, 'BH1750', e)
        self.mock_mode = self.bus.mock_mode
        if self.mock_mode:
            self.get_logger().warning('BH1750: running in MOCK mode, publishing simulated data.')
            self.mock_t0 = time.monotonic()
        else:
            try:
                self.init_sensor()
            except Exception as e:  # noqa: BLE001 - any bus error
                self.bus.close()
                hardware_unavailable(self, f'BH1750 at 0x{self.device_address:02X} on I2C bus {self.i2c_bus_id}', e)

        # Timer
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)
        self.get_logger().info(f"BH1750 Node started. Addr: 0x{self.device_address:02X}, "
                               f"mode {self.mode_name}, Rate: {self.publish_rate}Hz")

    def init_sensor(self):
        self.bus.write_byte(self.device_address, POWER_ON)
        self.bus.write_byte(self.device_address, RESET)
        if self.continuous:
            self.bus.write_byte(self.device_address, self.opcode)   # once: it keeps measuring
            time.sleep(self.measure_s)                               # the first result

    def read_counts(self):
        """The 16-bit measurement result; a one-time mode is triggered and waited for first."""
        from smbus2 import i2c_msg
        if not self.continuous:
            self.bus.write_byte(self.device_address, self.opcode)
            time.sleep(self.measure_s)
        msg = i2c_msg.read(self.device_address, 2)                   # no command byte: see above
        self.bus.i2c_rdwr(msg)
        high, low = list(msg)
        return (high << 8) | low

    def timer_callback(self):
        if self.mock_mode:
            t = time.monotonic() - self.mock_t0
            lux = 300.0 + 50.0 * ((t % 20.0) / 10.0 - 1.0)
        else:
            try:
                lux = counts_to_lux(self.read_counts(), self.mode_name)
            except Exception as e:  # noqa: BLE001 - a bus error: no reading this time
                self.get_logger().warning(f"I2C Read Error: {e}", throttle_duration_sec=10.0)
                return

        msg = Illuminance()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.illuminance = lux
        msg.variance = 0.0  # Variance unknown
        self.pub.publish(msg)

    def destroy_node(self):
        if getattr(self, 'bus', None) is not None:
            self.bus.close()
        super().destroy_node()


def main(args=None):
    return run_node(BH1750Node, args)


if __name__ == '__main__':
    main()
