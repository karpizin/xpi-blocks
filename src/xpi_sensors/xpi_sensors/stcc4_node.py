"""Sensirion STCC4 CO2 sensor (I2C 0x64/0x65): CO2, temperature and humidity.

The sensor measures once per second in continuous mode. Optional compensation inputs: ambient
pressure (parameter or a FluidPressure topic, e.g. from a BME280) and, for boards without an
SHT4x next to the STCC4, ambient temperature and humidity topics.
"""
import math
import time

import rclpy
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import FluidPressure, RelativeHumidity, Temperature
from std_msgs.msg import Int32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_sensors import stcc4


class _SimulatedBus:
    """mock_hardware: an occupied room, CO2 swinging between about 500 and 1100 ppm."""
    mock_mode = True

    def __init__(self):
        self.last = None
        self.t0 = time.monotonic()

    def send(self, addr, data):
        self.last = (data[0] << 8) | data[1]

    def recv(self, addr, n):
        t = time.monotonic() - self.t0
        if self.last == stcc4.CMD_PRODUCT_ID:
            words = [0x0901, 0x018A, 0, 0, 0, 1]
        elif self.last == stcc4.CMD_FRC:
            words = [0]
        else:
            co2 = int(800 + 300 * math.sin(t / 60.0))
            words = [co2, stcc4.temperature_to_ticks(22.5 + math.sin(t / 90.0)),
                     stcc4.humidity_to_ticks(45.0 + 5 * math.sin(t / 120.0)), 0]
        return stcc4.pack_words(words)[:n]


class STCC4Node(SensorNode):
    def __init__(self):
        super().__init__('stcc4_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', stcc4.ADDRESS)    # 0x64, or 0x65 with ADDR high
        self.declare_parameter('publish_rate', 1.0)             # Hz; the sensor samples at 1 Hz
        self.declare_parameter('ambient_pressure', 101300.0)    # Pa, sent once at start
        self.declare_parameter('pressure_topic', '')            # sensor_msgs/FluidPressure
        self.declare_parameter('temperature_topic', '')         # sensor_msgs/Temperature
        self.declare_parameter('humidity_topic', '')            # sensor_msgs/RelativeHumidity (0..1)
        self.declare_parameter('frame_id', 'stcc4_link')
        self.declare_parameter('mock_hardware', False)

        rate = float(self.get_parameter('publish_rate').value)
        if not 0 < rate <= 1.0:
            raise ValueError(f'publish_rate must be in (0, 1] Hz (one sample per second), got {rate}')
        self.frame_id = self.get_parameter('frame_id').value
        bus_id = self.get_parameter('i2c_bus').value
        address = int(self.get_parameter('i2c_address').value)
        mock = bool(self.get_parameter('mock_hardware').value)
        try:
            bus = _SimulatedBus() if mock else get_smbus(bus_id)
            self.sensor = stcc4.STCC4(bus, address)
            try:                       # left running by an earlier process: stop it first
                self.sensor.command(stcc4.CMD_STOP_CONTINUOUS)
                time.sleep(stcc4.STOP_TIME)
            except OSError:
                pass
            product, serial = self.sensor.product_id()
            self.sensor.set_pressure_compensation(float(self.get_parameter('ambient_pressure').value))
            self.sensor.start()
        except Exception as e:      # noqa: BLE001 - no bus, NACK, CRC error
            hardware_unavailable(self, f'STCC4 at 0x{address:02X} on I2C bus {bus_id}', e)

        self.ext_t = self.ext_rh = None
        topic = self.get_parameter('pressure_topic').value
        if topic:
            self.create_subscription(FluidPressure, topic, self.on_pressure, 10)
        topic = self.get_parameter('temperature_topic').value
        if topic:
            self.create_subscription(Temperature, topic, self.on_temperature, 10)
        topic = self.get_parameter('humidity_topic').value
        if topic:
            self.create_subscription(RelativeHumidity, topic, self.on_humidity, 10)
        self.create_subscription(Int32, '~/calibrate', self.on_calibrate, 10)

        self.co2_pub = self.create_publisher(Int32, '~/co2', 10)
        self.temp_pub = self.create_publisher(Temperature, '~/temperature', 10)
        self.hum_pub = self.create_publisher(RelativeHumidity, '~/humidity', 10)
        self.create_timer(1.0 / rate, self.timer_callback)
        self.get_logger().info(f'STCC4 0x{product:08X} (serial {serial}) at 0x{address:02X} on bus '
                               f'{bus_id}{" (MOCK)" if mock else ""}')

    # --- compensation inputs ---------------------------------------------------------------
    def on_pressure(self, msg):
        try:
            self.sensor.set_pressure_compensation(msg.fluid_pressure)
        except OSError as e:
            self.get_logger().warning(f'STCC4 pressure compensation failed: {e}',
                                      throttle_duration_sec=10.0)

    def on_temperature(self, msg):
        self.ext_t = msg.temperature
        self._send_rht()

    def on_humidity(self, msg):
        self.ext_rh = msg.relative_humidity * 100.0
        self._send_rht()

    def _send_rht(self):
        if self.ext_t is None or self.ext_rh is None:
            return
        try:
            self.sensor.set_rht_compensation(self.ext_t, self.ext_rh)
        except OSError as e:
            self.get_logger().warning(f'STCC4 RH/T compensation failed: {e}',
                                      throttle_duration_sec=10.0)

    def on_calibrate(self, msg):
        """Forced recalibration: the sensor must sit in air of the given CO2 level (ppm).

        Run it after at least 3 minutes in that air; measurement pauses for about 2.5 s.
        """
        if not 400 <= msg.data <= 5000:
            self.get_logger().error(f'calibration target {msg.data} ppm outside 400..5000')
            return
        try:
            corr = self.sensor.forced_recalibration(msg.data)
        except OSError as e:
            self.get_logger().error(f'STCC4 forced recalibration failed: {e}')
            return
        self.get_logger().info(f'STCC4 recalibrated to {msg.data} ppm (correction {corr} ppm)')

    # --- readout ---------------------------------------------------------------------------
    def timer_callback(self):
        try:
            co2, t, rh, _status = self.sensor.read()
        except OSError as e:          # no new sample yet (NACK) or a bus error
            self.get_logger().warning(f'STCC4 read failed: {e}', throttle_duration_sec=5.0)
            return
        stamp = self.get_clock().now().to_msg()
        self.co2_pub.publish(Int32(data=int(co2)))
        msg = Temperature()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        msg.temperature = float(t)
        self.temp_pub.publish(msg)
        msg = RelativeHumidity()
        msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
        msg.relative_humidity = min(max(rh, 0.0), 100.0) / 100.0
        self.hum_pub.publish(msg)

    def destroy_node(self):
        sensor = getattr(self, 'sensor', None)
        if sensor is not None and sensor.running:
            try:
                sensor.command(stcc4.CMD_STOP_CONTINUOUS)
            except OSError:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = STCC4Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
