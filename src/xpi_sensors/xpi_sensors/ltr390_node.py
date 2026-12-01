"""LTR-390UV-01 UV and ambient light sensor (I2C 0x53).

The chip measures either visible light or UV at a time. With ``mode: both`` (default) the node
alternates: each timer tick publishes the finished measurement and switches to the other one, so
lux and UV index each update at publish_rate / 2. ``mode: uv`` or ``mode: light`` keeps one.
"""
import math
import time

import rclpy
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Illuminance
from std_msgs.msg import Float32, Int32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_sensors import ltr390


class _SimulatedBus:
    """mock_hardware: daylight through a window, about 2000 lux and UV index 3."""
    mock_mode = True

    def __init__(self):
        self.regs = {ltr390.REG_PART_ID: 0xB2, ltr390.REG_GAIN: 1, ltr390.REG_MEAS_RATE: 0x22}

    def write_byte_data(self, addr, reg, value):
        self.regs[reg] = value

    def read_byte_data(self, addr, reg):
        if reg == ltr390.REG_MAIN_STATUS:
            return ltr390.STATUS_DATA
        return self.regs.get(reg, 0)

    def read_i2c_block_data(self, addr, reg, length):
        gain = {v: k for k, v in ltr390.GAINS.items()}[self.regs[ltr390.REG_GAIN]]
        bits = {v[0]: k for k, v in ltr390.RESOLUTIONS.items()}[self.regs[ltr390.REG_MEAS_RATE] >> 4]
        wobble = 1.0 + 0.2 * math.sin(time.monotonic() / 20.0)
        if reg == ltr390.REG_UVS_DATA:
            counts = 3.0 * wobble / ltr390.uvi_from_counts(1, gain, bits)
        else:
            counts = 2000.0 * wobble / ltr390.lux_from_counts(1, gain, bits)
        counts = min(int(counts), 0xFFFFF)
        return [counts & 0xFF, (counts >> 8) & 0xFF, (counts >> 16) & 0xFF]


class LTR390Node(SensorNode):
    def __init__(self):
        super().__init__('ltr390_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('publish_rate', 4.0)          # Hz; each quantity at half with 'both'
        self.declare_parameter('mode', 'both')               # both, uv, light
        self.declare_parameter('gain', 3)                    # 1, 3, 6, 9, 18
        self.declare_parameter('resolution', 18)             # bits: 13, 16..20 (18 = 100 ms)
        self.declare_parameter('window_factor', 1.0)         # >1 behind glass or a window
        self.declare_parameter('frame_id', 'ltr390_link')
        self.declare_parameter('mock_hardware', False)

        rate = float(self.get_parameter('publish_rate').value)
        self.mode = self.get_parameter('mode').value
        if self.mode not in ('both', 'uv', 'light'):
            raise ValueError(f"mode must be 'both', 'uv' or 'light', got {self.mode!r}")
        bits = int(self.get_parameter('resolution').value)
        if bits not in ltr390.RESOLUTIONS:
            raise ValueError(f'resolution must be one of {sorted(ltr390.RESOLUTIONS)}, got {bits}')
        conversion_ms = ltr390.RESOLUTIONS[bits][1]
        if rate <= 0 or 1000.0 / rate < conversion_ms * 1.1:
            raise ValueError(f'a {bits}-bit measurement takes {conversion_ms} ms: publish_rate must be '
                             f'at most {1000.0 / (conversion_ms * 1.1):.1f} Hz')
        # the chip's own repeat rate: the shortest that is not below the conversion time
        rate_ms = min(r for r in ltr390.RATES if r >= conversion_ms)
        self.frame_id = self.get_parameter('frame_id').value

        bus_id = self.get_parameter('i2c_bus').value
        mock = bool(self.get_parameter('mock_hardware').value)
        bus = _SimulatedBus() if mock else get_smbus(bus_id)
        try:
            self.sensor = ltr390.LTR390(bus, gain=int(self.get_parameter('gain').value),
                                        resolution_bits=bits, rate_ms=rate_ms,
                                        window_factor=float(self.get_parameter('window_factor').value))
            self.sensor.set_mode('uvs' if self.mode == 'uv' else 'als')
        except ValueError:
            raise
        except Exception as e:      # noqa: BLE001 - any I2C error, wrong part ID
            hardware_unavailable(self, f'LTR-390 at 0x53 on I2C bus {bus_id}', e)

        self.lux_pub = self.create_publisher(Illuminance, '~/illuminance', 10)
        self.uvi_pub = self.create_publisher(Float32, '~/uv_index', 10)
        self.uvs_pub = self.create_publisher(Int32, '~/uvs_raw', 10)
        self.create_timer(1.0 / rate, self.timer_callback)
        self.get_logger().info(f'LTR-390 on I2C bus {bus_id}: {self.mode}, gain x{self.sensor.gain}, '
                               f'{bits} bit{" (MOCK)" if mock else ""}')

    def timer_callback(self):
        try:
            result = self.sensor.read()
            if result is None:
                return                  # conversion not finished yet
            kind, value, counts = result
            if self.mode == 'both':     # start the other measurement for the next tick
                self.sensor.set_mode('als' if kind == 'uvs' else 'uvs')
        except OSError as e:
            self.get_logger().warning(f'LTR-390 read failed: {e}', throttle_duration_sec=5.0)
            return
        if kind == 'uvs':
            self.uvi_pub.publish(Float32(data=float(value)))
            self.uvs_pub.publish(Int32(data=int(counts)))
        else:
            msg = Illuminance()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.illuminance = float(value)
            msg.variance = 0.0          # unknown
            self.lux_pub.publish(msg)

    def destroy_node(self):
        sensor = getattr(self, 'sensor', None)
        if sensor is not None:
            try:
                sensor.shutdown()
            except OSError:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LTR390Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
