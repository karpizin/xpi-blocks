"""GPS / GNSS: NMEA state, velocity, accuracy, fix quality in /diagnostics, node outputs."""
import math

import pynmea2
import pytest

from xpi_sensors.gnss import GnssState

GGA = '$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47'
GGA_NOFIX = '$GPGGA,123519,,,,,0,00,,,M,,M,,*6B'
RMC = '$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A'
GSA = '$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39'
GST = '$GPGST,172814.0,0.006,0.023,0.020,273.6,0.023,0.020,0.031*6A'
VTG = '$GPVTG,054.7,T,034.4,M,005.5,N,010.2,K*48'
GSV = '$GPGSV,2,1,08,01,40,083,46,02,17,308,41,12,07,344,39,14,22,228,45*75'


class Clock:
    t = 100.0

    def __call__(self):
        return self.t


def feed(state, *lines):
    for line in lines:
        m = pynmea2.parse(line)
        getattr(state, type(m).__name__.lower())(m)


def test_fix_and_quality():
    s = GnssState(Clock())
    feed(s, GGA_NOFIX)
    assert not s.has_fix() and s.position is None
    level, msg, _ = s.diagnostics(5.0)
    assert level == 1 and msg.startswith('no fix (0 satellites used')
    feed(s, GGA, GSA, GSV)
    assert s.has_fix() and s.position[0] == pytest.approx(48.1173)
    assert (s.satellites, s.fix_type, s.vdop) == (8, 3, 2.1)
    level, msg, values = s.diagnostics(5.0)
    assert level == 0 and msg == 'GPS fix, 3D fix, 8 satellites, HDOP 1.3'
    assert dict(values)['satellites in view'] == '8' and dict(values)['constellations'] == 'GPS'


def test_fix_goes_stale():
    clock = Clock()
    s = GnssState(clock)
    feed(s, GGA)
    clock.t += 5.0
    assert not s.has_fix()
    assert s.diagnostics(5.0)[0] == 1


def test_poor_hdop_warns():
    s = GnssState(Clock())
    feed(s, GGA)
    s.hdop = 7.5
    level, msg, _ = s.diagnostics(5.0)
    assert level == 1 and 'poor geometry' in msg


def test_velocity_from_rmc():
    s = GnssState(Clock())
    feed(s, RMC)
    east, north, speed, course = s.velocity(0.3)
    assert speed == pytest.approx(22.4 * 0.514444)
    assert course == 84.4
    assert east == pytest.approx(speed * math.sin(math.radians(84.4)))
    assert north == pytest.approx(speed * math.cos(math.radians(84.4)))
    assert s.utc.year == 1994


def test_slow_has_no_course_and_vtg_fallback():
    clock = Clock()
    s = GnssState(clock)
    feed(s, VTG)                                    # no RMC yet: VTG is used
    assert s.speed == pytest.approx(10.2 / 3.6)
    s.speed = 0.1
    assert s.velocity(0.3) == (0.0, 0.0, 0.1, pytest.approx(math.nan, nan_ok=True))
    feed(s, RMC)
    clock.t += 0.5
    assert not s.vtg(pynmea2.parse(VTG))           # RMC seen recently: VTG ignored


def test_covariance():
    clock = Clock()
    s = GnssState(clock)
    feed(s, GGA, GSA)
    (e, n, u), known = s.covariance(4.0)
    assert not known and e == pytest.approx((1.3 * 4) ** 2) and u == pytest.approx((2.1 * 4) ** 2)
    feed(s, GST)
    (e, n, u), known = s.covariance(4.0)
    assert known and (e, n, u) == pytest.approx((0.020 ** 2, 0.023 ** 2, 0.031 ** 2))   # E = lon, N = lat
    clock.t += 10
    assert not s.covariance(4.0)[1]                 # GST too old


@pytest.fixture
def node(ros):
    from xpi_sensors.gps_node import GPSNode

    def make(**params):
        ros.OVERRIDES.update({'mock_hardware': True, **params})
        return GPSNode()
    return make


def test_node_from_lines(node):
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    n = node()
    n.ser.read(n.ser.in_waiting)                    # drop the simulated epoch
    n.ser.out += (GGA_NOFIX + '\r\n').encode()
    n.timer_callback()
    assert n.fix_pub.messages[-1].status.status == NavSatStatus.STATUS_NO_FIX
    assert math.isnan(n.fix_pub.messages[-1].latitude)
    n.ser.out += ('\r\n'.join([GSV, GSA, GST, GGA, RMC]) + '\r\n').encode()
    n.timer_callback()
    fix = n.fix_pub.messages[-1]
    assert fix.status.status == NavSatStatus.STATUS_FIX and fix.latitude == pytest.approx(48.1173)
    assert fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    assert n.speed_pub.messages[-1].data == pytest.approx(11.52, abs=0.01)
    assert n.course_pub.messages[-1].data == pytest.approx(84.4)
    t = n.time_pub.messages[-1]
    assert t.time_ref.sec == 764426119 and t.source == 'gps'      # 1994-03-23 12:35:19 UTC
    st, level = n.diagnostic_status()
    assert level == 'OK' and st.message.startswith('GPS fix, 3D fix, 8 satellites')
    n.ser.out += b'$GPGGA,garbage*00\r\n'
    n.timer_callback()
    st, level = n.diagnostic_status()
    assert n.bad_sentences == 1 and level == 'WARN'
    assert st.message.startswith('GPS fix')                         # still says what the fix is


def test_node_no_fix_is_warn_in_diagnostics(node):
    n = node()
    n.ser.read(n.ser.in_waiting)
    n.ser.out += (GGA_NOFIX + '\r\n').encode()
    n.timer_callback()
    st, level = n.diagnostic_status()
    assert level == 'WARN' and st.message.startswith('no fix')
    assert any(kv.key == 'satellites in view' for kv in st.values)


def test_mock_receiver_moves(node):
    n = node()
    n.ser.t0 -= 3.0
    n.timer_callback()
    assert n.fix_pub.messages and n.fix_pub.messages[-1].latitude == pytest.approx(52.52, abs=0.001)
    assert n.speed_pub.messages[-1].data == pytest.approx(1.5, abs=0.01)
    assert n.vel_pub.messages and 'GLONASS' in n.state.services()


def test_bad_params(node):
    with pytest.raises(ValueError):
        node(uere=0.0)


def test_no_port(ros, monkeypatch):
    import sys
    import types

    from xpi_commons.hardware import HardwareUnavailableError
    from xpi_sensors.gps_node import GPSNode

    def broken(*a, **k):
        raise OSError('no such port')
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=broken))
    with pytest.raises(HardwareUnavailableError):
        GPSNode()
