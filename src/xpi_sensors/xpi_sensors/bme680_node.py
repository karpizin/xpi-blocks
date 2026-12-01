#!/usr/bin/env python3
"""BME680: temperature, humidity, pressure, gas resistance; derived altitude and dew point.

Uses adafruit-circuitpython-bme680 (via Blinka) on hardware; mock_hardware simulates it.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import FluidPressure, RelativeHumidity, Temperature
from std_msgs.msg import Float32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_sensors.atmosphere import STANDARD_SEA_LEVEL_HPA, DerivedOutputs


class _SimulatedBME680:
    """Values in the library's units: degC, %RH, hPa, ohm."""

    def __init__(self):
        self.t0 = time.monotonic()

    def _t(self):
        return time.monotonic() - self.t0

    @property
    def temperature(self):
        return 22.0 + 2.0 * math.sin(self._t() / 10.0)

    @property
    def relative_humidity(self):
        return 50.0 + 8.0 * math.cos(self._t() / 13.0)

    @property
    def pressure(self):
        return 1005.0 + 0.5 * math.sin(self._t() / 20.0)

    @property
    def gas(self):
        return 50000.0 + 20000.0 * math.sin(self._t() / 30.0)


class BME680Node(SensorNode):
    def __init__(self):
        super().__init__('bme680_node')

        self.declare_parameter('i2c_address', 0x77)  # Adafruit 0x77, many generic boards 0x76
        self.declare_parameter('polling_rate', 1.0)
        self.declare_parameter('frame_id', 'bme680_link')
        self.declare_parameter('sea_level_pressure', STANDARD_SEA_LEVEL_HPA)  # hPa, for ~/altitude
        self.declare_parameter('mock_hardware', False)

        self.polling_rate = float(self.get_parameter('polling_rate').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.i2c_address = int(self.get_parameter('i2c_address').value)
        if self.polling_rate <= 0:
            raise ValueError('polling_rate must be > 0')

        self.temp_pub = self.create_publisher(Temperature, '~/temperature', 10)
        self.hum_pub = self.create_publisher(RelativeHumidity, '~/humidity', 10)
        self.press_pub = self.create_publisher(FluidPressure, '~/pressure', 10)
        self.gas_pub = self.create_publisher(Float32, '~/gas_resistance', 10)
        self.derived = DerivedOutputs(self, self.frame_id,
                                      float(self.get_parameter('sea_level_pressure').value))

        if self.get_parameter('mock_hardware').value:
            self.sensor = _SimulatedBME680()
            self.get_logger().warning('BME680: running in MOCK mode')
        else:
            try:
                import adafruit_bme680
                import board
                self.sensor = adafruit_bme680.Adafruit_BME680_I2C(board.I2C(), address=self.i2c_address)
            except Exception as e:  # noqa: BLE001 - missing library, no device, wrong address
                hardware_unavailable(self, f'BME680 at 0x{self.i2c_address:02X} (try 0x76 / 0x77)', e)
            self.get_logger().info(f'BME680 initialized at 0x{self.i2c_address:02X}')

        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def timer_callback(self):
        try:
            temp = self.sensor.temperature
            gas = self.sensor.gas
            humidity = self.sensor.relative_humidity / 100.0
            pressure = self.sensor.pressure * 100.0       # hPa -> Pa
        except Exception as e:  # noqa: BLE001 - I/O error from the library
            self.get_logger().warning(f'Error reading BME680: {e}', throttle_duration_sec=10.0)
            return
        stamp = self.get_clock().now().to_msg()
        t = Temperature()
        t.header.stamp, t.header.frame_id = stamp, self.frame_id
        t.temperature = float(temp)
        self.temp_pub.publish(t)
        h = RelativeHumidity()
        h.header.stamp, h.header.frame_id = stamp, self.frame_id
        h.relative_humidity = float(humidity)
        self.hum_pub.publish(h)
        p = FluidPressure()
        p.header.stamp, p.header.frame_id = stamp, self.frame_id
        p.fluid_pressure = float(pressure)
        self.press_pub.publish(p)
        self.gas_pub.publish(Float32(data=float(gas)))
        self.derived.publish(stamp, float(temp), float(humidity), float(pressure))


def main(args=None):
    rclpy.init(args=args)
    node = BME680Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
