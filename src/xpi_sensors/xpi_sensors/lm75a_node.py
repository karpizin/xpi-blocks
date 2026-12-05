
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Temperature
from xpi_commons.i2c_helper import get_smbus
import time
import math
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.run import run_node


def decode_temperature(msb, lsb):
    """Temperature register (MSB, LSB) to degrees C.

    The value is two's complement, left-justified: 11 bits (D15..D5, 0.125 C) on the NXP
    LM75A, 9 bits (D15..D7, 0.5 C) on the older LM75, whose lower bits read as 0, so the
    11-bit decoding is right for both. Examples from the LM75A datasheet: +125 C = 0x3E8,
    +0.125 C = 0x001, -0.125 C = 0x7FF, -25 C = 0x738, -55 C = 0x648 (11-bit codes).
    """
    raw = ((msb << 8) | lsb) >> 5           # 11-bit code
    if raw & 0x400:                         # sign bit of the 11-bit value
        raw -= 0x800
    return raw * 0.125


class LM75ANode(SensorNode):
    """
    ROS2 Node for the LM75A digital temperature sensor with thermostat function.
    Reads temperature via I2C and publishes sensor_msgs/Temperature.
    """

    # LM75A Registers
    LM75A_REG_TEMP = 0x00
    LM75A_REG_CONF = 0x01
    LM75A_REG_THYST = 0x02
    LM75A_REG_TOS = 0x03

    def __init__(self):
        super().__init__('lm75a_node')

        # 1. Declare Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x48) # Default for LM75A, can be 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F
        self.declare_parameter('publish_rate', 1.0) # Hz
        self.declare_parameter('frame_id', 'lm75a_link')
        self.declare_parameter('mock_hardware', False)

        # 2. Read Parameters
        self.bus_id = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('i2c_address').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        mock_mode = self.get_parameter('mock_hardware').value

        # 3. Init I2C
        self.bus = get_smbus(self.bus_id, mock=mock_mode)
        mock_mode = self.bus.mock_mode
        
        try:
            self.init_lm75a()
            self.get_logger().info(f'LM75A initialized at 0x{self.address:02X} on bus {self.bus_id}.')
        except Exception as e:
            if not mock_mode:
                hardware_unavailable(self, 'LM75A', e)
            self.get_logger().error(f'Failed to initialize LM75A: {e}.')

        if mock_mode:
            self.get_logger().warn('LM75A: Running in MOCK mode. No real I2C data will be read.')
            self.mock_temp = 20.0
            self.mock_time = time.monotonic()

        # 4. Publisher
        self.temp_publisher = self.create_publisher(Temperature, '~/temperature', 10)
        
        # 5. Timer for publishing
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)
        self.get_logger().info(f'LM75A: Publishing temperature at {self.publish_rate} Hz.')

    def init_lm75a(self):
        # Read a byte from configuration register to verify communication
        # Set to normal operation (default)
        try:
            config_reg = self.bus.read_byte_data(self.address, self.LM75A_REG_CONF)
            self.bus.write_byte_data(self.address, self.LM75A_REG_CONF, config_reg & 0xFC) # Clear shutdown bit (bit 0) and OS_MODE (bit 1)
            self.get_logger().debug(f"LM75A config register: 0x{config_reg:02X}")
        except Exception as e:
            raise Exception(f"Failed to read/write config register, sensor may not be present: {e}")

    def read_temperature(self):
        """Reads temperature from LM75A."""
        # Read two bytes from temperature register
        try:
            raw_temp = self.bus.read_word_data(self.address, self.LM75A_REG_TEMP)
            # SMBus words are little endian; the LM75A sends the MSB first
            return decode_temperature(raw_temp & 0xFF, (raw_temp >> 8) & 0xFF)
        except Exception as e:
            self.get_logger().error(f"LM75A: Error reading raw temperature: {e}")
            return None

    def timer_callback(self):
        temp_msg = Temperature()
        
        current_time = self.get_clock().now().to_msg()
        temp_msg.header.stamp = current_time
        temp_msg.header.frame_id = self.frame_id

        if self.bus.mock_mode:
            t = (time.monotonic() - self.mock_time) % 60.0 # Cycle every minute
            temp_msg.temperature = 20.0 + 3.0 * math.sin(t * math.pi / 25.0) # 17-23 degC
            self.get_logger().debug(f'Mock: T={temp_msg.temperature:.2f}C')
            
        else:
            try:
                temperature_c = self.read_temperature()
                if temperature_c is None:
                    return

                temp_msg.temperature = temperature_c
                temp_msg.variance = 0.0 # LM75A has fixed resolution
                self.get_logger().debug(f'Real: T={temp_msg.temperature:.2f}C')

            except Exception as e:
                self.get_logger().error(f'LM75A: Error reading sensor data: {e}')
                return # Skip publishing if error

        self.temp_publisher.publish(temp_msg)

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()

def main(args=None):
    return run_node(LM75ANode, args)

if __name__ == '__main__':
    main()
