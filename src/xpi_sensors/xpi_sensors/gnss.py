"""GNSS receiver state from NMEA sentences (parsed by pynmea2): position, fix quality,
satellites, dilution of precision, accuracy, speed and course.

GGA  position, fix quality, satellites used, HDOP, altitude
RMC  validity, speed over ground (knots), true course, UTC date and time
VTG  speed and course (receivers without RMC velocity)
GSA  2D / 3D fix, PDOP, HDOP, VDOP
GSV  satellites in view (per constellation talker: GP GPS, GL GLONASS, GA Galileo, GB/BD BeiDou)
GST  position error standard deviations in metres (u-blox, Quectel, ... when enabled)
"""
import math
import time

KNOT = 0.514444
QUALITY = {0: 'no fix', 1: 'GPS fix', 2: 'DGPS / SBAS fix', 3: 'PPS fix', 4: 'RTK fixed',
           5: 'RTK float', 6: 'dead reckoning', 7: 'manual input', 8: 'simulation'}
FIX_TYPE = {1: 'no fix', 2: '2D fix', 3: '3D fix'}
CONSTELLATIONS = {'GP': 'GPS', 'GL': 'GLONASS', 'GA': 'Galileo', 'GB': 'BeiDou', 'BD': 'BeiDou',
                  'GQ': 'QZSS', 'GI': 'NavIC'}


def _num(value, cast=float):
    try:
        v = cast(value)
    except (TypeError, ValueError):
        return None
    return v if not (isinstance(v, float) and math.isnan(v)) else None


class GnssState:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.quality = 0
        self.satellites = None             # used in the fix (GGA)
        self.in_view = {}                  # talker -> satellites in view (GSV)
        self.hdop = self.pdop = self.vdop = None
        self.fix_type = None               # GSA: 1 none, 2 2D, 3 3D
        self.sigma = None                  # GST: (lat m, lon m, alt m)
        self.sigma_time = -math.inf
        self.speed = None                  # m/s
        self.course = None                 # deg true
        self.utc = None                    # datetime of the last valid RMC
        self.position = None               # (lat, lon, alt) of the last fix
        self.last_fix = -math.inf          # monotonic time of the last fix
        self.rmc_time = -math.inf

    # --- sentences ------------------------------------------------------------------------------
    def gga(self, m):
        self.quality = _num(m.gps_qual, int) or 0
        self.satellites = _num(m.num_sats, int)
        self.hdop = _num(m.horizontal_dil) if m.horizontal_dil else self.hdop
        if self.quality > 0 and m.lat:
            alt = _num(m.altitude)
            self.position = (float(m.latitude), float(m.longitude), alt if alt is not None else math.nan)
            self.last_fix = self.clock()
        return self.quality > 0

    def rmc(self, m):
        self.rmc_time = self.clock()
        if m.status != 'A':
            self.speed = self.course = None
            return False
        knots = _num(m.spd_over_grnd)
        self.speed = knots * KNOT if knots is not None else None
        self.course = _num(m.true_course)
        try:
            self.utc = m.datetime
        except (TypeError, ValueError, AttributeError):
            pass
        return True

    def vtg(self, m):
        if self.clock() - self.rmc_time < 2.0:
            return False                   # RMC carries the same and comes with a validity flag
        if getattr(m, 'faa_mode', '') == 'N':
            self.speed = self.course = None
            return False
        kmh = _num(m.spd_over_grnd_kmph)
        self.speed = kmh / 3.6 if kmh is not None else None
        self.course = _num(m.true_track)
        return self.speed is not None

    def gsa(self, m):
        self.fix_type = _num(m.mode_fix_type, int)
        self.pdop, self.vdop = _num(m.pdop), _num(m.vdop)
        self.hdop = _num(m.hdop) or self.hdop

    def gsv(self, m):
        n = _num(m.num_sv_in_view, int)
        if n is not None:
            self.in_view[m.talker] = n

    def gst(self, m):
        s = (_num(m.std_dev_latitude), _num(m.std_dev_longitude), _num(m.std_dev_altitude))
        if None not in s[:2]:
            self.sigma, self.sigma_time = s, self.clock()

    # --- derived ------------------------------------------------------------------------------
    def has_fix(self, timeout=3.0):
        return self.quality > 0 and self.clock() - self.last_fix < timeout

    def covariance(self, uere):
        """(diagonal ENU variances m^2, known?) from GST if recent, else DOP x UERE."""
        if self.sigma is not None and self.clock() - self.sigma_time < 3.0:
            lat, lon, alt = self.sigma
            alt = alt if alt is not None else 2.0 * max(lat, lon)
            return (lon ** 2, lat ** 2, alt ** 2), True
        h = (self.hdop if self.hdop else 99.0) * uere
        v = (self.vdop if self.vdop else 2.0 * (self.hdop or 99.0)) * uere
        return (h ** 2, h ** 2, v ** 2), False

    def velocity(self, min_course_speed):
        """(east, north m/s, speed, course or NaN); None without a valid speed."""
        if self.speed is None:
            return None
        if self.course is None or self.speed < min_course_speed:
            return 0.0, 0.0, self.speed, math.nan       # too slow: the course is noise
        c = math.radians(self.course)
        return self.speed * math.sin(c), self.speed * math.cos(c), self.speed, self.course

    def services(self):
        return {CONSTELLATIONS[t] for t in self.in_view if t in CONSTELLATIONS}

    def diagnostics(self, max_hdop, timeout=3.0):
        """(level 0/1/2, message, [(key, value)])."""
        fix = self.has_fix(timeout)
        q = QUALITY.get(self.quality, f'quality {self.quality}') if fix else 'no fix'
        kind = FIX_TYPE.get(self.fix_type, '') if fix else ''
        sats = self.satellites if self.satellites is not None else 0
        view = sum(self.in_view.values())
        values = [('fix', q), ('fix type', kind or 'unknown'),
                  ('satellites used', str(sats)), ('satellites in view', str(view)),
                  ('constellations', ', '.join(sorted(self.services())) or 'unknown')]
        for name, v in (('HDOP', self.hdop), ('VDOP', self.vdop), ('PDOP', self.pdop)):
            values.append((name, f'{v:.1f}' if v is not None else 'unknown'))
        if self.sigma is not None:
            values.append(('error (1 sigma)', f'lat {self.sigma[0]:.2f} m, lon {self.sigma[1]:.2f} m'))
        values.append(('last fix', 'never' if self.last_fix == -math.inf
                       else f'{self.clock() - self.last_fix:.1f} s ago'))
        if not fix:
            return 1, f'no fix ({sats} satellites used, {view} in view)', values
        summary = f'{q}{", " + kind if kind else ""}, {sats} satellites'
        if self.hdop is not None:
            summary += f', HDOP {self.hdop:.1f}'
        if self.quality == 6:
            return 1, f'{summary} (dead reckoning, no satellite fix)', values
        if self.hdop is not None and self.hdop > max_hdop:
            return 1, f'{summary}: poor geometry (HDOP above {max_hdop:g})', values
        return 0, summary, values
