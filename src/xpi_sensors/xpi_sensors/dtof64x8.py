"""DFRobot SEN0682 "Gravity: 64x8 Matrix DTOF" solid-state LiDAR over UART.

Protocol (DFRobot_64x8DTOF library and wiki): 921600 baud 8N1, ASCII commands ending in '\\n';
the sensor answers every command with ``\\nOK\\n``.

    AT+STREAM_CONTROL=0/1             stop / start the data output
    AT+SPAD_FRAME_MODE=1              single-frame mode: one frame per trigger
    AT+SPAD_OUTPUT_LINE_DATA=0,32,63  all 8 lines x 64 points (line 0 = all; the library's values)
    AT+SAVE_CONFIG                    keep the settings over a power cycle
    AT+SPAD_TRIG_ONE_FRAME=1          measure: ``\\nOK\\n`` then 512 points

A point is 8 bytes, little-endian int16: x, y, z in mm and an intensity; z is the distance
along the optical axis. 120 deg x 20 deg field of view, 0.1 to 5 m. The points come line by
line, 64 per line.
"""
import math
import time

import numpy as np

BAUD = 921600
LINES, POINTS_PER_LINE = 8, 64
POINTS = LINES * POINTS_PER_LINE
POINT_SIZE = 8
FRAME_BYTES = POINTS * POINT_SIZE
SYNC = b'\nOK\n'
SETTLE = 0.7                       # s between configuration commands (DFRobot's library)
FOV_H, FOV_V = 120.0, 20.0         # degrees


def parse_axes(spec):
    """'z,-x,-y' -> [(sensor axis index, sign)] for ROS x, y, z."""
    parts = [p.strip().lower() for p in str(spec).split(',')]
    if len(parts) != 3 or sorted(p.lstrip('+-') for p in parts) != ['x', 'y', 'z']:
        raise ValueError(f"axes must name x, y and z once each, e.g. 'z,-x,-y', got {spec!r}")
    return [('xyz'.index(p.lstrip('+-')), -1.0 if p.startswith('-') else 1.0) for p in parts]


def parse_frame(data):
    """512 x 8 bytes -> (points (8, 64, 3) in m in the sensor frame, intensity (8, 64))."""
    if len(data) != FRAME_BYTES:
        raise ValueError(f'frame of {len(data)} bytes, expected {FRAME_BYTES}')
    raw = np.frombuffer(bytes(data), dtype='<i2').reshape(LINES, POINTS_PER_LINE, 4)
    return raw[..., :3].astype(np.float32) / 1000.0, raw[..., 3].astype(np.float32)


def to_ros(sensor_pts, axes, min_range, max_range):
    """Sensor-frame points -> ROS body frame (x forward, y left, z up); invalid -> NaN.

    A point is invalid when the sensor reports no distance (z <= 0) or it is outside
    [min_range, max_range] (straight-line distance)."""
    pts = np.stack([sign * sensor_pts[..., i] for i, sign in axes], axis=-1)
    dist = np.linalg.norm(sensor_pts, axis=-1)
    bad = (sensor_pts[..., 2] <= 0) | (dist < min_range) | (dist > max_range)
    pts[bad] = np.nan
    return pts


def depth_image(pts):
    """Forward distance (ROS x) per point, NaN where invalid: (8, 64) float32."""
    return pts[..., 0].astype(np.float32)


def nearest(pts, min_z=-math.inf, max_z=math.inf):
    """Smallest forward distance among valid points with min_z <= z <= max_z, else +inf."""
    x, z = pts[..., 0], pts[..., 2]
    sel = np.isfinite(x) & (z >= min_z) & (z <= max_z)
    return float(x[sel].min()) if sel.any() else math.inf


def scan(pts, beams=POINTS_PER_LINE, fov_deg=FOV_H, min_z=-math.inf, max_z=math.inf):
    """LaserScan ranges: per angular bin the closest horizontal distance among points with
    min_z <= z <= max_z; +inf where nothing was seen. Returns (angle_min, increment, ranges)."""
    half = math.radians(fov_deg) / 2.0
    inc = 2.0 * half / beams
    ranges = np.full(beams, np.inf, dtype=np.float32)
    x, y, z = pts[..., 0].ravel(), pts[..., 1].ravel(), pts[..., 2].ravel()
    sel = np.isfinite(x) & (z >= min_z) & (z <= max_z)
    if sel.any():
        r = np.hypot(x[sel], y[sel])
        b = np.floor((np.arctan2(y[sel], x[sel]) + half) / inc).astype(int)
        ok = (b >= 0) & (b < beams)
        np.minimum.at(ranges, b[ok], r[ok])
    return -half + inc / 2.0, inc, ranges


class DTof64x8:
    """The sensor on a pyserial-like port (write, read, reset_input_buffer)."""

    def __init__(self, port):
        self.port = port

    def _wait_sync(self, timeout):
        deadline = time.monotonic() + timeout
        tail = b''
        while time.monotonic() < deadline:
            b = self.port.read(1)
            if not b:
                continue
            tail = (tail + b)[-len(SYNC):]
            if tail == SYNC:
                return True
        return False

    def command(self, cmd, timeout=1.0):
        self.port.reset_input_buffer()
        self.port.write((cmd + '\n').encode('ascii'))
        if not self._wait_sync(timeout):
            raise OSError(f'no OK from the SEN0682 for {cmd}')

    def configure(self, save=True, sleep=time.sleep):
        """Single-frame mode, all 512 points."""
        self.command('AT+STREAM_CONTROL=0')
        sleep(SETTLE)
        self.command('AT+SPAD_FRAME_MODE=1')
        sleep(SETTLE)
        self.command('AT+SPAD_OUTPUT_LINE_DATA=0,32,63')
        sleep(SETTLE)
        if save:
            self.command('AT+SAVE_CONFIG')
            sleep(SETTLE)
        self.command('AT+STREAM_CONTROL=1')

    def read_frame(self, timeout=0.5):
        """Trigger one frame; returns its raw bytes."""
        self.command('AT+SPAD_TRIG_ONE_FRAME=1', timeout)
        data = bytearray()
        deadline = time.monotonic() + timeout
        while len(data) < FRAME_BYTES:
            if time.monotonic() > deadline:
                raise OSError(f'SEN0682 frame incomplete: {len(data)} of {FRAME_BYTES} bytes')
            chunk = self.port.read(FRAME_BYTES - len(data))
            if chunk:
                data.extend(chunk)
        return bytes(data)

    def stop(self):
        self.command('AT+STREAM_CONTROL=0')


class SimulatedPort:
    """A SEN0682 looking at a wall 2 m ahead with a box 0.8 m ahead in the middle, through the
    serial protocol (sensor frame: x right, y down, z forward)."""

    def __init__(self, wall=2.0, box=0.8):
        self.out = bytearray()
        self.commands = []
        self.wall, self.box = wall, box

    def reset_input_buffer(self):
        self.out.clear()

    def write(self, data):
        cmd = data.decode('ascii').strip()
        self.commands.append(cmd)
        self.out += SYNC
        if cmd == 'AT+SPAD_TRIG_ONE_FRAME=1':
            self.out += self.frame()

    def read(self, n=1):
        chunk, self.out[:] = bytes(self.out[:n]), self.out[n:]
        return chunk

    def close(self):
        pass

    def frame(self):
        raw = np.zeros((LINES, POINTS_PER_LINE, 4), dtype='<i2')
        for r in range(LINES):
            v = math.radians(FOV_V / 2 - (r + 0.5) * FOV_V / LINES)        # row 0 looks up
            for c in range(POINTS_PER_LINE):
                h = math.radians(-FOV_H / 2 + (c + 0.5) * FOV_H / POINTS_PER_LINE)  # c 0 = left
                fwd = self.box if 28 <= c < 36 else self.wall
                d = fwd / (math.cos(v) * math.cos(h))
                if d > 5.0:
                    continue                                                  # no return
                raw[r, c] = (round(1000 * d * math.cos(v) * math.sin(h)),
                             round(-1000 * d * math.sin(v)),
                             round(1000 * fwd), 200 if fwd == self.box else 80)
        return raw.tobytes()
