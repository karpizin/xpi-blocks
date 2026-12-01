"""VEML7700 ambient light sensor (I2C 0x10): lux on ~/illuminance.

With auto_range (default) the gain and integration time follow the light level, from about
0.004 lux to 120 000 lux; the reading after a range change is dropped while the sensor settles.
"""
import math
import time

import rclpy
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Illuminance
from std_msgs.msg import Int32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_sensors import veml7700


class _SimulatedBus:
    """mock_hardware: an indoor room light level that drifts slowly (about 150-450 lux)."""
    mock_mode = True

    def __init__(self):
        self.conf = 0

    def write_word_data(self, addr, reg, value):
        if reg == veml7700.REG_ALS_CONF:
            self.conf = value

    def read_word_data(self, addr, reg):
        gain = {v: k for k, v in veml7700.GAINS.items()}[(self.conf >> 11) & 0b11]
        it = {v: k for k, v in veml7700.INTEGRATION_TIMES.items()}[(self.conf >> 6) & 0b1111]
        lux = 300.0 + 150.0 * math.sin(time.monotonic() / 30.0)
        if reg == veml7700.REG_WHITE:
            lux *= 1.6
        return min(int(lux / veml7700.resolution(gain, it)), 0xFFFF)


class VEML7700Node(SensorNode):
    def __init__(self):
        super().__init__('veml7700_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('publish_rate', 1.0)       # Hz
        self.declare_parameter('auto_range', True)
        self.declare_parameter('gain', 0.25)              # 0.125, 0.25, 1, 2 (without auto_range)
        self.declare_parameter('integration_time_ms', 100)  # 25..800 (without auto_range)
        self.declare_parameter('frame_id', 'veml7700_link')
        self.declare_parameter('mock_hardware', False)

        rate = float(self.get_parameter('publish_rate').value)
        if rate <= 0:
            raise ValueError(f'publish_rate must be positive, got {rate}')
        self.frame_id = self.get_parameter('frame_id').value
        auto = bool(self.get_parameter('auto_range').value)
        gain = float(self.get_parameter('gain').value)
        it_ms = int(self.get_parameter('integration_time_ms').value)
        period_ms = 1000.0 / rate
        if not auto and it_ms > period_ms:
            raise ValueError(f'integration_time_ms {it_ms} is longer than the publish period '
                             f'{period_ms:.0f} ms: lower publish_rate')

        bus_id = self.get_parameter('i2c_bus').value
        mock = bool(self.get_parameter('mock_hardware').value)
        bus = _SimulatedBus() if mock else get_smbus(bus_id)
        try:
            self.sensor = veml7700.VEML7700(bus, gain=gain, it_ms=it_ms, auto_range=auto,
                                            max_it_ms=period_ms)
        except ValueError:
            raise
        except Exception as e:      # noqa: BLE001 - any I2C error
            hardware_unavailable(self, f'VEML7700 at 0x10 on I2C bus {bus_id}', e)

        self.lux_pub = self.create_publisher(Illuminance, '~/illuminance', 10)
        self.white_pub = self.create_publisher(Illuminance, '~/white', 10)
        self.raw_pub = self.create_publisher(Int32, '~/als_raw', 10)
        self.create_timer(1.0 / rate, self.timer_callback)
        mode = 'auto range' if auto else f'gain x{gain}, {it_ms} ms'
        self.get_logger().info(f'VEML7700 on I2C bus {bus_id}, {mode}{" (MOCK)" if mock else ""}')

    def timer_callback(self):
        try:
            result = self.sensor.read()
        except OSError as e:
            self.get_logger().warning(f'VEML7700 read failed: {e}', throttle_duration_sec=5.0)
            return
        if result is None:
            return                      # range changed, settling
        lux, white, counts = result
        stamp = self.get_clock().now().to_msg()
        for pub, value in ((self.lux_pub, lux), (self.white_pub, white)):
            msg = Illuminance()
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
            msg.illuminance = float(value)
            msg.variance = 0.0          # unknown
            pub.publish(msg)
        self.raw_pub.publish(Int32(data=int(counts)))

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
    node = VEML7700Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
