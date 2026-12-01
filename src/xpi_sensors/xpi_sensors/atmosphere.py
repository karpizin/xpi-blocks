"""Values derived from pressure, temperature and humidity: barometric altitude and dew point.

Altitude: the international barometric formula (ICAO standard atmosphere, troposphere),
    h = 44330.8 * (1 - (p / p0) ** 0.190263)   [m]
with p0 the pressure at sea level (QNH, from a weather service or set from a known altitude).
A 1 hPa error in p0 is about 8 m of altitude, so for absolute height p0 must be current; for
height *changes* over minutes (a drone, a lift) any p0 works.

Dew point: Magnus formula over water, a = 17.62, b = 243.12 degC (Sonntag 1990),
within 0.1 degC for -45..60 degC.
"""
import math

from sensor_msgs.msg import Temperature
from std_msgs.msg import Float32

STANDARD_SEA_LEVEL_HPA = 1013.25
_EXP = 0.190263
_H = 44330.8
MAGNUS_A, MAGNUS_B = 17.62, 243.12


def altitude_m(pressure_pa, sea_level_pa):
    return _H * (1.0 - (pressure_pa / sea_level_pa) ** _EXP)


def sea_level_pa(pressure_pa, altitude):
    """The sea-level pressure that makes ``pressure_pa`` read as ``altitude`` metres."""
    return pressure_pa / (1.0 - altitude / _H) ** (1.0 / _EXP)


def dew_point_c(temperature_c, relative_humidity):
    """relative_humidity 0..1; None when it is 0 (no dew point)."""
    if relative_humidity <= 0:
        return None
    g = math.log(min(relative_humidity, 1.0)) + MAGNUS_A * temperature_c / (MAGNUS_B + temperature_c)
    return MAGNUS_B * g / (MAGNUS_A - g)


class DerivedOutputs:
    """``~/altitude`` (Float32, m), ``~/dew_point`` (Temperature) and the ``~/set_altitude`` input
    (Float32, m): a known altitude sets the sea-level pressure from the latest reading."""

    def __init__(self, node, frame_id, sea_level_hpa):
        if not 300.0 <= sea_level_hpa <= 1100.0:
            raise ValueError(f'sea_level_pressure is in hPa (300..1100), got {sea_level_hpa}')
        self.node, self.frame_id = node, frame_id
        self.sea_level = sea_level_hpa * 100.0
        self.last_pressure = None
        self.alt_pub = node.create_publisher(Float32, '~/altitude', 10)
        self.dew_pub = node.create_publisher(Temperature, '~/dew_point', 10)
        node.create_subscription(Float32, '~/set_altitude', self.on_set_altitude, 10)

    def on_set_altitude(self, msg):
        if self.last_pressure is None:
            self.node.get_logger().error('set_altitude: no pressure reading yet')
            return
        if not -500.0 <= msg.data <= 9000.0:
            self.node.get_logger().error(f'set_altitude: {msg.data} m outside -500..9000')
            return
        self.sea_level = sea_level_pa(self.last_pressure, msg.data)
        self.node.get_logger().info(
            f'sea-level pressure set to {self.sea_level / 100:.2f} hPa (altitude {msg.data:.1f} m)')

    def publish(self, stamp, temperature_c, relative_humidity, pressure_pa):
        if pressure_pa is not None and pressure_pa > 0:
            self.last_pressure = pressure_pa
            self.alt_pub.publish(Float32(data=float(altitude_m(pressure_pa, self.sea_level))))
        if temperature_c is None or relative_humidity is None:
            return
        dp = dew_point_c(temperature_c, relative_humidity)
        if dp is not None:
            m = Temperature()
            m.header.stamp, m.header.frame_id = stamp, self.frame_id
            m.temperature = float(dp)
            self.dew_pub.publish(m)
