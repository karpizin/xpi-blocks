"""Magnetometer calibration (hard and soft iron) and compass heading.

A magnetometer on a robot measures the Earth's field plus the robot's own: steel, motors,
batteries and wires add a constant offset (hard iron) and stretch the field unevenly along the
axes (soft iron). Turned through a full circle, the readings should trace a circle around 0;
instead they trace a shifted ellipse, and the heading can be off by tens of degrees.

Calibration: turn the robot through every direction (a full turn or two on the floor; for a
drone or a hand-held sensor, also tilt it) while samples are collected. Per axis the middle of
min/max is the hard-iron offset, and scaling each axis to the mean radius removes the main
soft-iron stretch. An axis that was not turned through enough (z on a robot that only drives on
the floor) keeps offset 0 and scale 1, and that is reported.

Heading: degrees clockwise from north (0 = north, 90 = east) of the sensor's x axis, in the ROS
body convention (x forward, y left, z up). Tilt-compensated when an accelerometer is given.
"""
import json
import math
import os

MIN_SAMPLES = 100
MIN_SPAN = 15.0            # uT: a full turn spans about twice the horizontal field (25-50 uT)


class MagCalibration:
    def __init__(self, offset=(0.0, 0.0, 0.0), scale=(1.0, 1.0, 1.0), axes='xyz'):
        self.offset = tuple(float(v) for v in offset)
        self.scale = tuple(float(v) for v in scale)
        self.axes = axes                    # which axes were calibrated

    def apply(self, m):
        return tuple((v - o) * s for v, o, s in zip(m, self.offset, self.scale))

    def to_dict(self):
        return {'offset_ut': list(self.offset), 'scale': list(self.scale), 'axes': self.axes}

    @classmethod
    def from_dict(cls, d):
        if not isinstance(d, dict):
            raise ValueError('not a JSON object')
        offset, scale = d.get('offset_ut'), d.get('scale')
        ok = (isinstance(offset, list) and isinstance(scale, list) and len(offset) == len(scale) == 3
              and all(isinstance(v, (int, float)) and math.isfinite(v) for v in offset + scale)
              and all(0.2 < s < 5.0 for s in scale) and all(abs(o) < 2000 for o in offset))
        if not ok:
            raise ValueError(f'offset_ut and scale must be 3 numbers each (scale 0.2..5), got {d!r}')
        return cls(offset, scale, str(d.get('axes', 'xyz')))

    def save(self, path):
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        tmp = path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.to_dict(), f, indent=1)
        os.replace(tmp, path)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls.from_dict(json.load(f))


class MagCalibrator:
    """Collects samples (in uT) and fits a MagCalibration."""

    def __init__(self, duration=30.0):
        if duration <= 0:
            raise ValueError(f'mag_calibration_time must be > 0 s, got {duration}')
        self.duration = duration
        self.samples = []
        self.start = None

    @property
    def active(self):
        return self.start is not None

    def begin(self, now):
        self.samples, self.start = [], now

    def add(self, now, m):
        """Returns True when the collection time is over."""
        if self.start is None:
            return False
        if all(math.isfinite(v) for v in m):
            self.samples.append(tuple(m))
        return now - self.start >= self.duration

    def finish(self):
        """MagCalibration, or ValueError saying what was missing."""
        samples, self.start = self.samples, None
        if len(samples) < MIN_SAMPLES:
            raise ValueError(f'only {len(samples)} samples (need {MIN_SAMPLES})')
        axes = list(zip(*samples))
        lo, hi = [min(a) for a in axes], [max(a) for a in axes]
        spans = [high - low for low, high in zip(lo, hi)]
        widest = max(spans)
        used = [i for i in range(3) if spans[i] >= MIN_SPAN and spans[i] >= 0.25 * widest]
        if len(used) < 2:
            raise ValueError(f'the field changed by only {", ".join(f"{s:.0f}" for s in spans)} uT on '
                             'x, y, z: turn the robot through a full circle (or two) while calibrating')
        offset = [(lo[i] + hi[i]) / 2 if i in used else 0.0 for i in range(3)]
        radii = {i: spans[i] / 2 for i in used}
        mean = sum(radii.values()) / len(radii)
        scale = [mean / radii[i] if i in used else 1.0 for i in range(3)]
        return MagCalibration(offset, scale, ''.join('xyz'[i] for i in used))


def heading_deg(m, accel=None, declination=0.0, offset=0.0):
    """Compass heading of the x axis, degrees clockwise from north, in [0, 360).

    m: field in the body frame (x forward, y left, z up); accel: gravity reaction in the same
    frame (+z when level) for tilt compensation, or None for a level sensor. declination: degrees,
    east positive (magnetic -> true north); offset: degrees, sensor mounted turned.
    """
    mx, my, mz = m
    if accel is not None and any(accel):
        ax, ay, az = accel
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        # rotate into the level frame: Ry(pitch) * Rx(roll)
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        y1 = my * cr - mz * sr
        z1 = my * sr + mz * cr
        mx, my = mx * cp + z1 * sp, y1
    if mx == 0 and my == 0:
        return float('nan')
    return (math.degrees(math.atan2(my, mx)) + declination + offset) % 360.0
