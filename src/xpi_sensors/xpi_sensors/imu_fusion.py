"""Gyroscope bias at start and Madgwick orientation filter, for IMUs without on-chip fusion.

GyroBias: while the robot stands still for ``duration`` seconds, the mean gyro reading is the bias
(the zero-rate offset, often 1-3 deg/s on MEMS gyros, which integrates into a heading drift of
minutes per minute). Movement during the window (gyro spread or accelerometer far from 1 g) or an
implausibly large mean rejects the window, and it starts again.

Madgwick: S. Madgwick, "An efficient orientation filter for inertial and inertial/magnetic sensor
arrays" (2010), the IMU (gyro + accel) and MARG (+ magnetometer) gradient-descent updates as in
his reference implementation. Quaternion (w, x, y, z), sensor frame to world frame; with the
magnetometer the world frame is north-referenced (x north for an NWU-like result), without it
yaw starts at 0 and drifts slowly.
"""
import math
import statistics

G = 9.80665


class GyroBias:
    def __init__(self, duration=2.0, max_spread=0.02, max_bias=0.35, accel_tolerance=0.1):
        """max_spread: rad/s standard deviation allowed while still; max_bias: rad/s (20 deg/s);
        accel_tolerance: allowed |a| deviation from 1 g as a fraction."""
        if duration <= 0:
            raise ValueError(f'gyro calibration time must be > 0 s, got {duration}')
        self.duration, self.max_spread, self.max_bias = duration, max_spread, max_bias
        self.accel_tolerance = accel_tolerance
        self.bias = (0.0, 0.0, 0.0)
        self.done = False
        self.attempts = 0
        self._reset(None)

    def _reset(self, now):
        self.start = now
        self.samples = []

    def add(self, now, gyro, accel=None):
        """Feed one sample; returns 'collecting', 'moved', 'done' (bias set) or 'idle'."""
        if self.done:
            return 'idle'
        if self.start is None:
            self.start = now
        if accel is not None:
            norm = math.sqrt(sum(a * a for a in accel))
            if abs(norm - G) > self.accel_tolerance * G:
                self.attempts += 1
                self._reset(now)
                return 'moved'
        self.samples.append(tuple(gyro))
        if now - self.start < self.duration or len(self.samples) < 10:
            return 'collecting'
        axes = list(zip(*self.samples))
        spread = max(statistics.pstdev(a) for a in axes)
        mean = tuple(statistics.fmean(a) for a in axes)
        if spread > self.max_spread or max(abs(m) for m in mean) > self.max_bias:
            self.attempts += 1
            self._reset(now)
            return 'moved'
        self.bias, self.done = mean, True
        return 'done'

    def restart(self):
        self.done = False
        self.attempts = 0
        self._reset(None)

    def apply(self, gyro):
        return tuple(g - b for g, b in zip(gyro, self.bias))


def _normalize(v):
    n = math.sqrt(sum(x * x for x in v))
    return None if n == 0 else tuple(x / n for x in v)


class Madgwick:
    def __init__(self, beta=0.1):
        if not beta > 0:
            raise ValueError(f'madgwick_beta must be > 0, got {beta}')
        self.beta = beta
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.initialized = False

    def init_from_accel(self, accel):
        """Start level-correct: roll and pitch from gravity, yaw 0."""
        a = _normalize(accel)
        if a is None:
            return
        ax, ay, az = a
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        self.q = (cr * cp, sr * cp, cr * sp, -sr * sp)
        self.initialized = True

    def update(self, gyro, accel, dt, mag=None):
        """gyro rad/s, accel any unit (only its direction is used), mag any unit; dt in s."""
        if dt <= 0:
            return self.q
        if not self.initialized:
            self.init_from_accel(accel)
        if mag is not None and any(mag):
            return self._update_marg(gyro, accel, mag, dt)
        return self._update_imu(gyro, accel, dt)

    def _integrate(self, q, gx, gy, gz, s, dt):
        q0, q1, q2, q3 = q
        qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz) - self.beta * s[0]
        qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy) - self.beta * s[1]
        qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx) - self.beta * s[2]
        qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx) - self.beta * s[3]
        q = (q0 + qd0 * dt, q1 + qd1 * dt, q2 + qd2 * dt, q3 + qd3 * dt)
        self.q = _normalize(q) or (1.0, 0.0, 0.0, 0.0)
        return self.q

    def _update_imu(self, gyro, accel, dt):
        gx, gy, gz = gyro
        q0, q1, q2, q3 = self.q
        a = _normalize(accel)
        if a is None:
            return self._integrate(self.q, gx, gy, gz, (0, 0, 0, 0), dt)
        ax, ay, az = a
        _2q0, _2q1, _2q2, _2q3 = 2 * q0, 2 * q1, 2 * q2, 2 * q3
        _4q0, _4q1, _4q2 = 4 * q0, 4 * q1, 4 * q2
        _8q1, _8q2 = 8 * q1, 8 * q2
        q0q0, q1q1, q2q2, q3q3 = q0 * q0, q1 * q1, q2 * q2, q3 * q3
        s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay
        s1 = _4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az
        s2 = 4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az
        s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay
        s = _normalize((s0, s1, s2, s3)) or (0, 0, 0, 0)
        return self._integrate(self.q, gx, gy, gz, s, dt)

    def _update_marg(self, gyro, accel, mag, dt):
        gx, gy, gz = gyro
        a, m = _normalize(accel), _normalize(mag)
        if a is None or m is None:
            return self._update_imu(gyro, accel, dt)
        ax, ay, az = a
        mx, my, mz = m
        q0, q1, q2, q3 = self.q
        _2q0mx, _2q0my, _2q0mz, _2q1mx = 2 * q0 * mx, 2 * q0 * my, 2 * q0 * mz, 2 * q1 * mx
        _2q0, _2q1, _2q2, _2q3 = 2 * q0, 2 * q1, 2 * q2, 2 * q3
        _2q0q2, _2q2q3 = 2 * q0 * q2, 2 * q2 * q3
        q0q0, q0q1, q0q2, q0q3 = q0 * q0, q0 * q1, q0 * q2, q0 * q3
        q1q1, q1q2, q1q3 = q1 * q1, q1 * q2, q1 * q3
        q2q2, q2q3, q3q3 = q2 * q2, q2 * q3, q3 * q3
        # reference direction of Earth's magnetic field
        hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3
        hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3
        _2bx = math.sqrt(hx * hx + hy * hy)
        _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3
        _4bx, _4bz = 2 * _2bx, 2 * _2bz
        s0 = (-_2q2 * (2 * q1q3 - _2q0q2 - ax) + _2q1 * (2 * q0q1 + _2q2q3 - ay)
              - _2bz * q2 * (_2bx * (0.5 - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
              + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
              + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5 - q1q1 - q2q2) - mz))
        s1 = (_2q3 * (2 * q1q3 - _2q0q2 - ax) + _2q0 * (2 * q0q1 + _2q2q3 - ay)
              - 4 * q1 * (1 - 2 * q1q1 - 2 * q2q2 - az)
              + _2bz * q3 * (_2bx * (0.5 - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
              + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
              + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5 - q1q1 - q2q2) - mz))
        s2 = (-_2q0 * (2 * q1q3 - _2q0q2 - ax) + _2q3 * (2 * q0q1 + _2q2q3 - ay)
              - 4 * q2 * (1 - 2 * q1q1 - 2 * q2q2 - az)
              + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5 - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
              + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
              + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5 - q1q1 - q2q2) - mz))
        s3 = (_2q1 * (2 * q1q3 - _2q0q2 - ax) + _2q2 * (2 * q0q1 + _2q2q3 - ay)
              + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5 - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
              + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
              + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5 - q1q1 - q2q2) - mz))
        s = _normalize((s0, s1, s2, s3)) or (0, 0, 0, 0)
        return self._integrate(self.q, gx, gy, gz, s, dt)


def euler_deg(q):
    """(roll, pitch, yaw) in degrees from (w, x, y, z)."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


def parse_axes(spec):
    """'y,x,-z' -> function mapping (x, y, z) to (y, x, -z): align a magnetometer to the IMU axes."""
    parts = [p.strip().lower() for p in str(spec).split(',')]
    if len(parts) != 3 or sorted(p.lstrip('+-') for p in parts) != ['x', 'y', 'z']:
        raise ValueError(f"mag_axes must name x, y and z once each, e.g. 'y,x,-z', got {spec!r}")
    idx = [('xyz'.index(p.lstrip('+-')), -1.0 if p.startswith('-') else 1.0) for p in parts]
    return lambda v: tuple(sign * v[i] for i, sign in idx)


ORIENTATION_COVARIANCE_IMU = [0.0012, 0.0, 0.0, 0.0, 0.0012, 0.0, 0.0, 0.0, 0.1]      # yaw drifts
ORIENTATION_COVARIANCE_MARG = [0.0012, 0.0, 0.0, 0.0, 0.0012, 0.0, 0.0, 0.0, 0.0076]


class ImuProcessor:
    """What the IMU nodes share: startup gyro calibration, then the filter.

    process(now, gyro, accel, mag) -> (gyro corrected, quaternion or None, status change or None)
    """

    def __init__(self, calibrate=True, duration=2.0, orientation=True, beta=0.1, use_mag=False):
        self.bias = GyroBias(duration) if calibrate else None
        self.filter = Madgwick(beta) if orientation else None
        self.use_mag = use_mag
        self.last = None

    @property
    def calibrating(self):
        return self.bias is not None and not self.bias.done

    def recalibrate(self):
        if self.bias is None:
            return False
        self.bias.restart()
        if self.filter is not None:
            self.filter.initialized = False
        self.last = None
        return True

    def process(self, now, gyro, accel, mag=None):
        event = None
        if self.calibrating:
            event = self.bias.add(now, gyro, accel)
            if event != 'done':
                return tuple(gyro), None, event
        if self.bias is not None:
            gyro = self.bias.apply(gyro)
        if self.filter is None:
            return tuple(gyro), None, event
        dt = 0.0 if self.last is None else min(now - self.last, 0.5)
        self.last = now
        q = self.filter.update(gyro, accel, dt, mag if self.use_mag else None)
        return tuple(gyro), q, event


def fill_orientation(msg, q, use_mag):
    """Imu orientation from the filter, or 'unknown' (covariance[0] = -1) while there is none."""
    if q is None:
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = 1.0, 0.0, 0.0, 0.0
        msg.orientation_covariance[0] = -1.0
        return
    msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = (float(v) for v in q)
    cov = ORIENTATION_COVARIANCE_MARG if use_mag else ORIENTATION_COVARIANCE_IMU
    for i, c in enumerate(cov):
        msg.orientation_covariance[i] = c


def report(node, proc, event):
    """Log the calibration outcome of one ImuProcessor.process() call."""
    if event == 'moved':
        node.get_logger().warning('gyro calibration: the IMU moved, starting again (keep the robot '
                                  'still for a moment)', throttle_duration_sec=5.0)
    elif event == 'done':
        b = ', '.join(f'{math.degrees(v):+.2f}' for v in proc.bias.bias)
        node.get_logger().info(f'gyro calibrated: bias ({b}) deg/s')


def recalibrate_service(proc):
    """Callback for a ~/calibrate_gyro std_srvs/Trigger service."""
    def callback(request, response):
        response.success = proc.recalibrate()
        response.message = (f'calibrating for {proc.bias.duration:g} s: keep the robot still'
                            if response.success else 'calibrate_gyro is off')
        return response
    return callback
