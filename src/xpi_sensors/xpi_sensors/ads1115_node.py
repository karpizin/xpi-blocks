import math
import struct
import threading
import time

import rclpy

from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import Float32, Float32MultiArray

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus

class ADS1115Node(SensorNode):
    """
    ROS2 Node for the ADS1115 16-bit ADC.
    Reads analog values from up to 4 channels via I2C and publishes them as raw voltages.
    Supports single-ended and differential measurements.

    The conversions run in a reader thread: each one takes 1/data_rate (7.8 ms at 128 SPS), and
    waiting for them in a timer callback held the executor for channels x that every period.
    """

    # ADS1115 Registers
    REG_CONVERT = 0x00
    REG_CONFIG = 0x01
    REG_LOWTHRES = 0x02
    REG_HITHRES = 0x03

    # Config Register Bit Masks
    OS_SINGLE = 0x8000 # OS Bit 15: 1 for single conversion
    
    MUX_OFFSET = 12 # MUX Bits 14:12 (A0 to A3, or differential)
    MUX = {
        '0_GND': 0x4000, '1_GND': 0x5000, '2_GND': 0x6000, '3_GND': 0x7000, # Single-ended
        '0_1': 0x0000, '0_3': 0x1000, '1_3': 0x2000, '2_3': 0x3000 # Differential
    }

    PGA_OFFSET = 9 # PGA Bits 11:9
    PGA = { # Gain, Vmax
        '2/3': (0x0000, 6.144),  # +/-6.144V
        '1':   (0x0200, 4.096),  # +/-4.096V
        '2':   (0x0400, 2.048),  # +/-2.048V
        '4':   (0x0600, 1.024),  # +/-1.024V
        '8':   (0x0800, 0.512),  # +/-0.512V
        '16':  (0x0A00, 0.256)   # +/-0.256V
    }

    MODE_SINGLE = 0x0100 # MODE Bit 8: 1 for single-shot, 0 for continuous
    MODE_CONTINUOUS = 0x0000

    DR_OFFSET = 5 # DR Bits 7:5
    DR = { # Data Rate (samples per second)
        8: 0x0000, 16: 0x0020, 32: 0x0040, 64: 0x0060,
        128: 0x0080, 250: 0x00A0, 475: 0x00C0, 860: 0x00E0
    }

    COMP_MODE_WINDOW = 0x0010
    COMP_MODE_TRAD = 0x0000

    COMP_POL_ACTIVE_LOW = 0x0008
    COMP_POL_ACTIVE_HIGH = 0x0000

    COMP_LAT_LATCHING = 0x0004
    COMP_LAT_NONLATCHING = 0x0000

    COMP_QUE = { # Comparator Queue
        '1_CONV': 0x0000, '2_CONV': 0x0001, '4_CONV': 0x0002, 'DISABLE': 0x0003
    }

    def __init__(self):
        super().__init__('ads1115_node')

        # 1. Declare Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x48) # Default for ADS1115, can be 0x49, 0x4A, 0x4B
        self.declare_parameter('publish_rate', 10.0) # Hz
        self.declare_parameter('channels', [0]) # List of single-ended channels to read (0-3)
        self.declare_parameter('pga', '2/3') # Programmable Gain Amplifier setting
        self.declare_parameter('data_rate', 128) # Samples per second (8, 16, 32, 64, 128, 250, 475, 860)
        self.declare_parameter('mock_hardware', False)

        # 2. Read Parameters
        self.bus_id = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('i2c_address').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.channels = self.get_parameter('channels').value
        self.pga_setting = str(self.get_parameter('pga').value)
        self.data_rate = self.get_parameter('data_rate').value
        mock_mode = self.get_parameter('mock_hardware').value

        # Validate: a wrong setting is an error, not a silent default
        if not self.channels or any(not 0 <= int(ch) <= 3 for ch in self.channels):
            raise ValueError(f'channels must be a list of 0..3, got {self.channels}')
        self.channels = [int(ch) for ch in self.channels]
        if self.pga_setting not in self.PGA:
            raise ValueError(f'pga must be one of {sorted(self.PGA)}, got {self.pga_setting!r}')
        if self.data_rate not in self.DR:
            raise ValueError(f'data_rate must be one of {sorted(self.DR)}, got {self.data_rate}')
        # One sweep converts every channel in turn: it has to fit in the publish period
        self.conversion_s = 1.0 / self.data_rate + 0.0005
        sweep = self.conversion_s * len(self.channels)
        if self.publish_rate <= 0 or sweep > 1.0 / self.publish_rate:
            raise ValueError(f'{len(self.channels)} channel(s) at {self.data_rate} SPS take '
                             f'{sweep * 1000:.0f} ms: publish_rate must be at most {1.0 / sweep:.1f} Hz')


        # 3. Init I2C
        self.bus = get_smbus(self.bus_id, mock=mock_mode)
        mock_mode = self.bus.mock_mode
        
        self.v_ref = self.PGA[self.pga_setting][1] # Max voltage based on PGA
        self.lsb = self.v_ref / 32768.0 # LSB value (Volts per bit)

        self.mock_channel_values = [0.0] * 4 # For mock mode
        self.mock_time = time.monotonic()

        try:
            self._write_config(self.REG_CONFIG, self.OS_SINGLE | self.MUX['0_GND'] | self.PGA[self.pga_setting][0] | self.DR[self.data_rate] | self.MODE_SINGLE | self.COMP_QUE['DISABLE'])
            self.get_logger().info(f'ADS1115 initialized at 0x{self.address:02X} on bus {self.bus_id}.')
        except Exception as e:
            if not mock_mode:
                hardware_unavailable(self, 'ADS1115', e)
            self.get_logger().error(f'Failed to initialize ADS1115: {e}.')

        if mock_mode:
            self.get_logger().warn('ADS1115: Running in MOCK mode. No real I2C data will be read.')

        # 4. Publishers
        self.channel_publishers = {}
        for ch in self.channels:
            self.channel_publishers[ch] = self.create_publisher(Float32, f'~/voltage_ch{ch}', 10)
        
        # Publisher for all channels in one array
        if len(self.channels) > 1:
            self.all_channels_publisher = self.create_publisher(Float32MultiArray, '~/all_voltages', 10)
        else:
            self.all_channels_publisher = None
        
        # 5. Reader thread (mock data comes from the same loop)
        self.stop_event = threading.Event()
        self.reader = threading.Thread(target=self._read_loop, name='ads1115', daemon=True)
        self.reader.start()
        self.get_logger().info(f'ADS1115: Publishing data at {self.publish_rate} Hz.')

    def _write_config(self, register, value):
        # ADS1115 expects MSB first
        high_byte = (value >> 8) & 0xFF
        low_byte = value & 0xFF
        self.bus.write_i2c_block_data(self.address, register, [high_byte, low_byte])

    def _read_conversion_result(self):
        # ADS1115 returns MSB first
        raw = self.bus.read_i2c_block_data(self.address, self.REG_CONVERT, 2)
        value = struct.unpack('>h', bytes(raw))[0] # Read as signed short (big-endian)
        return value

    def _get_mux_for_channel(self, channel: int):
        if channel == 0:
            return self.MUX['0_GND']
        if channel == 1:
            return self.MUX['1_GND']
        if channel == 2:
            return self.MUX['2_GND']
        if channel == 3:
            return self.MUX['3_GND']
        return self.MUX['0_GND'] # Default

    def _convert(self, ch):
        """One single-shot conversion of a single-ended channel, in volts (blocks ~1/data_rate)."""
        config = (self.OS_SINGLE | self._get_mux_for_channel(ch) | self.PGA[self.pga_setting][0] |
                  self.DR[self.data_rate] | self.MODE_SINGLE | self.COMP_QUE['DISABLE'])
        self._write_config(self.REG_CONFIG, config)
        time.sleep(self.conversion_s)
        # OS bit (15) of the config register is 1 when the conversion is done. Bounded wait, so
        # a missing or stuck chip cannot hang the reader.
        deadline = time.monotonic() + 0.1
        while True:
            hi, lo = self.bus.read_i2c_block_data(self.address, self.REG_CONFIG, 2)
            if ((hi << 8) | lo) & self.OS_SINGLE:
                break
            if time.monotonic() > deadline:
                raise TimeoutError('conversion did not complete within 100 ms')
            time.sleep(0.0002)
        return self._read_conversion_result() * self.lsb

    def _mock_voltage(self, ch):
        t = time.monotonic() - self.mock_time
        voltage = math.sin(t * math.pi / (5.0 + ch)) * (self.v_ref / 3.0) + self.v_ref / 2.0
        return max(0.0, min(self.v_ref, voltage))

    def sweep(self):
        """Read every channel once and publish. A failed channel is not published as 0 V: it is
        skipped, and NaN in ~/all_voltages."""
        all_voltages = []
        for ch in self.channels:
            try:
                voltage = self._mock_voltage(ch) if self.bus.mock_mode else self._convert(ch)
            except (OSError, TimeoutError) as e:
                self.get_logger().error(f'ADS1115: Error reading channel {ch}: {e}',
                                        throttle_duration_sec=5.0)
                all_voltages.append(float('nan'))
                continue
            self.channel_publishers[ch].publish(Float32(data=float(voltage)))
            all_voltages.append(float(voltage))
        if self.all_channels_publisher:
            self.all_channels_publisher.publish(Float32MultiArray(data=all_voltages))

    def _read_loop(self):
        period = 1.0 / self.publish_rate
        next_time = time.monotonic()
        while not self.stop_event.is_set():
            self.sweep()
            next_time += period
            delay = next_time - time.monotonic()
            if delay < 0:                       # fell behind: do not try to catch up
                next_time = time.monotonic()
                delay = 0
            self.stop_event.wait(delay)

    def destroy_node(self):
        self.stop_event.set()
        self.reader.join(timeout=1.0)
        self.bus.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ADS1115Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
