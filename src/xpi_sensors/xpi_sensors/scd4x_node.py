"""Sensirion SCD40 / SCD41 CO2, temperature and humidity (I2C 0x62).

Modes: ``periodic`` (a sample every 5 s), ``low_power`` (every 30 s, a fifth of the current) and
``single_shot`` (SCD41 only: a sample when asked, idle in between; ``publish_rate`` sets how often).
Automatic self-calibration on or off; forced recalibration on ``~/calibrate``; altitude and
ambient-pressure compensation. See scd4x.py for the commands.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import FluidPressure, RelativeHumidity, Temperature
from std_msgs.msg import Int32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_commons.sensor_node import SensorNode
from xpi_sensors import scd4x


class _SimulatedBus:
    """mock_hardware: CO2 between 400 and 1000 ppm; answers the SCD4x commands."""
    mock_mode = True

    def __init__(self):
        self.t0 = time.monotonic()
        self.last = None

    def send(self, addr, data):
        self.last = (data[0] << 8) | data[1]

    def recv(self, addr, n):
        t = (time.monotonic() - self.t0) % 60.0
        if self.last == scd4x.CMD_DATA_READY:
            words = [0x8006]
        elif self.last == scd4x.CMD_FRC:
            words = [0x8000 - 12]
        elif self.last == scd4x.CMD_SERIAL:
            words = [0x1234, 0x5678, 0x9ABC]
        else:
            co2 = int(400 + 600 * abs(math.sin(t * math.pi / 40.0)))
            words = [co2, int((22.0 + 2.0 * math.cos(t / 5) + 45) * 65535 / 175),
                     int((0.45 + 0.1 * math.sin(t / 3)) * 65535)]
        return scd4x.pack_words(words)[:n]


class SCD4xNode(SensorNode):
    def __init__(self):
        super().__init__('scd4x_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', scd4x.ADDRESS)
        self.declare_parameter('measurement_mode', 'periodic')     # periodic, low_power, single_shot
        self.declare_parameter('publish_rate', 0.2)                # Hz; single_shot: at most 0.2
        self.declare_parameter('automatic_self_calibration', True)  # needs fresh air once a week
        self.declare_parameter('altitude', 0.0)                    # m above sea level
        self.declare_parameter('ambient_pressure', 0.0)            # Pa at start; 0 = use the altitude
        self.declare_parameter('pressure_topic', '')               # sensor_msgs/FluidPressure
        self.declare_parameter('frame_id', 'scd4x_link')
        self.declare_parameter('mock_hardware', False)

        self.mode = str(self.get_parameter('measurement_mode').value)
        if self.mode not in scd4x.MODES:
            raise ValueError(f"measurement_mode must be one of {', '.join(scd4x.MODES)}, not '{self.mode}'")
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        period = scd4x.MODES[self.mode][1]
        if self.publish_rate <= 0 or (self.mode == 'single_shot' and 1.0 / self.publish_rate < period):
            raise ValueError(f'publish_rate must be > 0 (single_shot: at most {1 / period:g} Hz, '
                             f'a measurement takes {period:g} s)')
        self.frame_id = self.get_parameter('frame_id').value
        self.bus_id = self.get_parameter('i2c_bus').value
        self.address = int(self.get_parameter('i2c_address').value)
        mock = bool(self.get_parameter('mock_hardware').value)
        asc = bool(self.get_parameter('automatic_self_calibration').value)
        altitude = float(self.get_parameter('altitude').value)
        pressure = float(self.get_parameter('ambient_pressure').value)
        if not 0 <= altitude <= 3000 or pressure < 0:
            raise ValueError('altitude must be 0..3000 m and ambient_pressure >= 0 Pa')
        try:
            self.bus = get_smbus(self.bus_id, mock=mock)
            if getattr(self.bus, 'mock_mode', False):     # also XPI_MOCK_I2C=1
                mock, self.bus = True, _SimulatedBus()
            self.sensor = scd4x.SCD4x(self.bus, self.address)
            self.sensor.stop()                       # settings need the idle state
            serial = self.sensor.serial_number()
            self.sensor.set_asc(asc)
            self.sensor.set_altitude(altitude)
            self.sensor.start(self.mode)
            if pressure:
                self.sensor.set_pressure(pressure)
        except Exception as e:      # noqa: BLE001 - no bus, NACK, CRC error
            hardware_unavailable(self, f'SCD4x at 0x{self.address:02X} on I2C bus {self.bus_id}', e)
        self.single_pending = False

        topic = self.get_parameter('pressure_topic').value
        if topic:
            self.create_subscription(FluidPressure, topic, self.on_pressure, 10)
        self.create_subscription(Int32, '~/calibrate', self.on_calibrate, 10)
        self.co2_pub = self.create_publisher(Int32, '~/co2', 10)
        self.temp_pub = self.create_publisher(Temperature, '~/temperature', 10)
        self.hum_pub = self.create_publisher(RelativeHumidity, '~/humidity', 10)
        if self.mode == 'low_power':
            self.expect_data_every(3 * scd4x.MODES['low_power'][1])
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)
        self.get_logger().info(
            f'SCD4x {serial:012X} at 0x{self.address:02X} on bus {self.bus_id}: {self.mode}, '
            f'self-calibration {"on" if asc else "off"}{" (MOCK)" if mock else ""}')

    # --- inputs --------------------------------------------------------------------------------
    def on_pressure(self, msg):
        try:
            self.sensor.set_pressure(msg.fluid_pressure)
        except OSError as e:
            self.get_logger().warning(f'SCD4x pressure compensation failed: {e}', throttle_duration_sec=10.0)

    def on_calibrate(self, msg):
        """Forced recalibration to msg.data ppm; the sensor must have measured >= 3 min in that air."""
        if not 400 <= msg.data <= 2000:
            self.get_logger().error(f'calibration target {msg.data} ppm outside 400..2000')
            return
        try:
            corr = self.sensor.forced_recalibration(msg.data)
        except OSError as e:
            self.get_logger().error(f'SCD4x forced recalibration failed: {e}')
            return
        self.single_pending = False
        self.get_logger().info(f'SCD4x recalibrated to {msg.data} ppm (correction {corr:+d} ppm)')

    # --- readout -------------------------------------------------------------------------------
    def timer_callback(self):
        try:
            if self.mode == 'single_shot':
                ready = self.single_pending and self.sensor.data_ready()
                if ready:
                    self._publish(*self.sensor.read())
                self.sensor.trigger_single_shot()
                self.single_pending = True
                return
            if not self.sensor.data_ready():
                return                                    # no new sample since the last read
            self._publish(*self.sensor.read())
        except OSError as e:
            self.get_logger().warning(f'SCD4x read failed: {e}', throttle_duration_sec=10.0)

    def _publish(self, co2, temp, hum):
        stamp = self.get_clock().now().to_msg()
        self.co2_pub.publish(Int32(data=int(co2)))
        t = Temperature()
        t.header.stamp, t.header.frame_id = stamp, self.frame_id
        t.temperature = float(temp)
        self.temp_pub.publish(t)
        h = RelativeHumidity()
        h.header.stamp, h.header.frame_id = stamp, self.frame_id
        h.relative_humidity = min(max(float(hum), 0.0), 1.0)
        self.hum_pub.publish(h)

    def destroy_node(self):
        sensor = getattr(self, 'sensor', None)
        if sensor is not None:
            try:
                sensor.command(scd4x.CMD_STOP)
            except OSError:
                pass
        bus = getattr(self, 'bus', None)
        if bus is not None and hasattr(bus, 'close'):
            bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SCD4xNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
