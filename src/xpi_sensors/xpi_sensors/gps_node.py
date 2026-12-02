#!/usr/bin/env python3
"""NMEA GNSS receiver on a serial port (u-blox NEO-6M/M8N/M10, Quectel, Beitian BN-220/880, ...).

Publishes NavSatFix, TimeReference, velocity (east/north TwistStamped, speed, course) and the
fix quality — fix type, satellites, DOP, error estimate — in /diagnostics. See gnss.py.
"""
import calendar
import math
import time

import pynmea2
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import NavSatFix, NavSatStatus, TimeReference
from std_msgs.msg import Float32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_sensors.gnss import GnssState

T = pynmea2.types.talker
SERVICE_BITS = {'GPS': NavSatStatus.SERVICE_GPS, 'GLONASS': NavSatStatus.SERVICE_GLONASS,
                'BeiDou': NavSatStatus.SERVICE_COMPASS, 'Galileo': NavSatStatus.SERVICE_GALILEO}


class SimulatedReceiver:
    """mock_hardware: NMEA of a receiver driving a 20 m circle at 1.5 m/s, 1 Hz, 9 satellites."""

    def __init__(self, lat=52.52, lon=13.405):
        self.lat0, self.lon0, self.t0, self.next = lat, lon, time.monotonic(), 0.0
        self.out = bytearray()

    @property
    def in_waiting(self):
        now = time.monotonic() - self.t0
        while self.next <= now:
            self.out += self._epoch(self.next)
            self.next += 1.0
        return len(self.out)

    def read(self, n):
        chunk, self.out[:] = bytes(self.out[:n]), self.out[n:]
        return chunk

    def close(self):
        pass

    def _epoch(self, t):
        r, v = 20.0, 1.5
        a = v * t / r
        north, east = r * math.sin(a), r * (1 - math.cos(a))
        lat = self.lat0 + north / 111320.0
        lon = self.lon0 + east / (111320.0 * math.cos(math.radians(self.lat0)))
        course = math.degrees(math.atan2(math.cos(a), math.sin(a)))     # tangent, clockwise from north
        course = (90.0 - course) % 360.0
        utc = time.gmtime()
        hms, dmy = time.strftime('%H%M%S.00', utc), time.strftime('%d%m%y', utc)

        def dm(x, deg_digits):
            d = int(abs(x))
            return f'{d:0{deg_digits}d}{(abs(x) - d) * 60:08.5f}'
        la, lo = dm(lat, 2), dm(lon, 3)
        ns, ew = ('N' if lat >= 0 else 'S'), ('E' if lon >= 0 else 'W')
        sentences = [
            pynmea2.GGA('GN', 'GGA', (hms, la, ns, lo, ew, '1', '09', '0.9', '34.5', 'M', '44.0', 'M', '', '')),
            pynmea2.RMC('GN', 'RMC', (hms, 'A', la, ns, lo, ew, f'{v / 0.514444:.3f}', f'{course:.2f}', dmy, '', '', 'A')),
            pynmea2.GSA('GN', 'GSA', ('A', '3', '02', '05', '12', '14', '25', '29', '', '', '', '', '', '', '1.6', '0.9', '1.3')),
            pynmea2.GSV('GP', 'GSV', ('1', '1', '07', '02', '40', '083', '46', '05', '17', '308', '41', '12', '07', '344', '39', '14', '22', '228', '45')),
            pynmea2.GSV('GL', 'GSV', ('1', '1', '04', '65', '40', '083', '40', '66', '17', '308', '38', '', '', '', '', '', '', '', '')),
            pynmea2.GST('GN', 'GST', (hms, '1.2', '2.1', '1.6', '45.0', '1.5', '1.8', '3.1')),
        ]
        return ''.join(s.render() + '\r\n' for s in sentences).encode('ascii')


class GPSNode(SensorNode):
    def __init__(self):
        super().__init__('gps_node')

        self.declare_parameter('port', '/dev/ttyS0')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('uere', 4.0)                 # m, receiver error per unit DOP (no GST)
        self.declare_parameter('max_hdop', 5.0)             # above: WARN in /diagnostics
        self.declare_parameter('min_course_speed', 0.3)     # m/s: below, the course is NaN
        self.declare_parameter('mock_hardware', False)

        self.frame_id = self.get_parameter('frame_id').value
        self.uere = float(self.get_parameter('uere').value)
        self.max_hdop = float(self.get_parameter('max_hdop').value)
        self.min_course_speed = float(self.get_parameter('min_course_speed').value)
        if self.uere <= 0 or self.max_hdop <= 0 or self.min_course_speed < 0:
            raise ValueError('uere and max_hdop must be > 0, min_course_speed >= 0')
        port = self.get_parameter('port').value
        baud = int(self.get_parameter('baudrate').value)
        if self.get_parameter('mock_hardware').value:
            self.ser = SimulatedReceiver()
        else:
            try:
                import serial
                self.ser = serial.Serial(port, baud, timeout=0)
            except Exception as e:  # noqa: BLE001 - no pyserial, no port
                hardware_unavailable(self, f'GPS on {port}', e)
        self.state = GnssState()
        self.buf = bytearray()
        self.bad_sentences = 0

        self.fix_pub = self.create_publisher(NavSatFix, '~/fix', 10)
        self.time_pub = self.create_publisher(TimeReference, '~/time_reference', 10)
        self.vel_pub = self.create_publisher(TwistStamped, '~/vel', 10)
        self.speed_pub = self.create_publisher(Float32, '~/speed', 10)
        self.course_pub = self.create_publisher(Float32, '~/course', 10)
        self.expect_data_every(5.0)                          # NMEA comes at 1-10 Hz
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info(f'GPS on {port} @ {baud}{" (MOCK)" if isinstance(self.ser, SimulatedReceiver) else ""}')

    # --- input ---------------------------------------------------------------------------------
    def timer_callback(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except OSError as e:
            self.get_logger().warning(f'GPS serial read failed: {e}', throttle_duration_sec=10.0)
            return
        while b'\n' in self.buf:
            line, _, rest = self.buf.partition(b'\n')
            self.buf = bytearray(rest)
            self.handle_line(line.decode('ascii', errors='replace').strip())
        if len(self.buf) > 4096:                             # binary garbage, wrong baud rate
            self.buf.clear()

    def handle_line(self, line):
        if not line.startswith('$'):
            return
        try:
            msg = pynmea2.parse(line)
        except (pynmea2.ParseError, ValueError, AttributeError):
            self.bad_sentences += 1
            if self.bad_sentences % 50 == 1:
                self.get_logger().warning(f'unreadable NMEA ({self.bad_sentences} so far): {line[:40]!r}',
                                          throttle_duration_sec=30.0)
            return
        s = self.state
        if isinstance(msg, T.GGA):
            s.gga(msg)
            self.publish_fix()
        elif isinstance(msg, T.RMC):
            if s.rmc(msg):
                self.publish_time()
            self.publish_velocity()
        elif isinstance(msg, T.VTG):
            if s.vtg(msg):
                self.publish_velocity()
        elif isinstance(msg, T.GSA):
            s.gsa(msg)
        elif isinstance(msg, T.GSV):
            s.gsv(msg)
        elif isinstance(msg, T.GST):
            s.gst(msg)

    # --- output --------------------------------------------------------------------------------
    def publish_fix(self):
        s = self.state
        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = self.frame_id
        if s.quality == 0 or s.position is None:
            fix.status.status = NavSatStatus.STATUS_NO_FIX
            fix.latitude = fix.longitude = fix.altitude = math.nan
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        else:
            fix.status.status = {2: NavSatStatus.STATUS_SBAS_FIX, 4: NavSatStatus.STATUS_GBAS_FIX,
                                 5: NavSatStatus.STATUS_GBAS_FIX}.get(s.quality, NavSatStatus.STATUS_FIX)
            fix.latitude, fix.longitude, fix.altitude = s.position
            (e, n, u), known = s.covariance(self.uere)
            fix.position_covariance = [e, 0.0, 0.0, 0.0, n, 0.0, 0.0, 0.0, u]
            fix.position_covariance_type = (NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN if known
                                            else NavSatFix.COVARIANCE_TYPE_APPROXIMATED)
        service = 0
        for name in s.services():
            service |= SERVICE_BITS.get(name, 0)
        fix.status.service = service or NavSatStatus.SERVICE_GPS
        self.fix_pub.publish(fix)

    def publish_time(self):
        utc = self.state.utc
        if utc is None:
            return
        msg = TimeReference()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        secs = calendar.timegm(utc.utctimetuple())
        msg.time_ref.sec = int(secs)
        msg.time_ref.nanosec = int(utc.microsecond * 1000)
        msg.source = 'gps'
        self.time_pub.publish(msg)

    def publish_velocity(self):
        v = self.state.velocity(self.min_course_speed)
        if v is None:
            return
        east, north, speed, course = v
        tw = TwistStamped()
        tw.header.stamp = self.get_clock().now().to_msg()
        tw.header.frame_id = self.frame_id
        tw.twist.linear.x, tw.twist.linear.y = float(east), float(north)   # ENU
        self.vel_pub.publish(tw)
        self.speed_pub.publish(Float32(data=float(speed)))
        self.course_pub.publish(Float32(data=float(course)))

    def extra_diagnostics(self):
        level, message, values = self.state.diagnostics(self.max_hdop)
        if self.bad_sentences:
            values.append(('unreadable sentences', str(self.bad_sentences)))
        return level, message, values

    def destroy_node(self):
        ser = getattr(self, 'ser', None)
        if ser is not None:
            ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GPSNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
