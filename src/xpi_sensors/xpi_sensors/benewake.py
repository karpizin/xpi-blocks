"""Benewake single-point LiDARs over UART (TF-Luna, TFmini / TFmini-S / TFmini Plus, TF02-Pro,
TF03): data frames, commands and the shared node logic.

Data frame, 9 bytes: 0x59 0x59 Dist_L Dist_H Strength_L Strength_H Temp_L Temp_H Checksum
(low byte of the sum of bytes 0-7). Distance in cm, temperature raw / 8 - 256 degC (TF-Luna,
TFmini family; reserved on TF02-Pro / TF03). Below strength 100 the distance is unreliable;
the sensors then report 0 (TF-Luna, TFmini Plus) or negative codes (TFmini-S: -1 weak, -2
saturated, -4 ambient light), and strength 65535 means the receiver is saturated.

Command frame: 0x5A Len ID Payload... Checksum (low byte of the sum). Used here:
    0x5A 0x06 0x03 LL HH SU   output frame rate in Hz (0 = only on trigger)
The rate setting is not saved (no 0x11 "save" command), so it applies until power-off and the
node sets it again at every start.
"""
import math
import time

HEADER = b'\x59\x59'
FRAME_LEN = 9
SATURATED = 65535

# model: (max range m, full beam angle deg, frame-rate base: rate must be base / n, max rate, temperature)
MODELS = {
    'tf_luna': (8.0, 2.0, 250, 250, True),
    'tfmini': (12.0, 2.3, 1000, 1000, True),
    'tfmini_plus': (12.0, 3.6, 1000, 1000, True),
    'tf02_pro': (40.0, 3.0, 1000, 1000, False),
    'tf03': (100.0, 0.5, 10000, 10000, False),
}
ALIASES = {'luna': 'tf_luna', 'mini': 'tfmini', 'tfmini_s': 'tfmini', 'tfminiplus': 'tfmini_plus'}
MIN_RANGE = {'tf_luna': 0.2}           # others 0.1 m


def model_info(name):
    key = ALIASES.get(str(name).lower(), str(name).lower())
    if key not in MODELS:
        raise ValueError(f"model must be one of {', '.join(MODELS)}, not '{name}'")
    return key, MODELS[key]


def checksum(data):
    return sum(data) & 0xFF


def command(cmd_id, payload=b''):
    body = bytes([0x5A, 4 + len(payload), cmd_id]) + bytes(payload)
    return body + bytes([checksum(body)])


def frame_rate_command(hz):
    hz = int(hz)
    return command(0x03, bytes([hz & 0xFF, (hz >> 8) & 0xFF]))


def nearest_rate(hz, base, max_rate):
    """The closest rate the sensor can do (base / n), or 0 for trigger-only."""
    if hz <= 0:
        return 0
    n = max(1, round(base / min(hz, max_rate)))
    while base / n > max_rate:
        n += 1
    return base / n


class FrameParser:
    """Feeds raw bytes, returns (distance cm (signed), strength, temperature raw) of valid frames.

    Reads strictly in sequence: a data frame (0x59 0x59 ...) or, at a frame boundary, a command
    reply (0x5A Len ...), collected in ``replies``. Anything else, or a frame with a wrong
    checksum (counted in ``bad``), moves on by one byte until the stream is in step again."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0
        self.replies = []

    def feed(self, data):
        self.buf += data
        out = []
        buf = self.buf
        while buf:
            if buf[0] == 0x59:
                if len(buf) < FRAME_LEN:
                    break
                frame = buf[:FRAME_LEN]
                if frame[1] == 0x59 and checksum(frame[:8]) == frame[8]:
                    dist = frame[2] | (frame[3] << 8)
                    if dist >= 0x8000:
                        dist -= 0x10000                       # TFmini-S error codes
                    out.append((dist, frame[4] | (frame[5] << 8), frame[6] | (frame[7] << 8)))
                    del buf[:FRAME_LEN]
                    continue
                if frame[1] == 0x59:
                    self.bad += 1
            elif buf[0] == 0x5A:
                if len(buf) < 2:
                    break
                n = buf[1]
                if 4 <= n <= 16:
                    if len(buf) < n:
                        break
                    if checksum(buf[:n - 1]) == buf[n - 1]:
                        self.replies.append(bytes(buf[:n]))
                        del buf[:n]
                        continue
            del buf[:1]
        return out


def classify(dist_cm, strength, min_strength, use_strength=True):
    """Range in m, +inf for no target (REP 117), or None for a reading to drop (saturated)."""
    if use_strength and strength == SATURATED:
        return None
    if dist_cm <= 0 or (use_strength and strength < min_strength):
        return math.inf
    return dist_cm / 100.0


class SimulatedPort:
    """A Benewake LiDAR on a serial port: a target swinging 0.5..3 m, out of range now and then
    (strength drops), answering the frame-rate command."""

    def __init__(self, rate=100.0):
        self.rate, self.t0, self.sent = rate, time.monotonic(), 0
        self.written = []
        self.pending = bytearray()

    @property
    def in_waiting(self):
        self._produce()
        return len(self.pending)

    def _produce(self):
        if not self.rate:
            return
        due = int((time.monotonic() - self.t0) * self.rate)
        for k in range(self.sent, min(due, self.sent + 200)):
            t = k / self.rate
            phase = (t % 20.0) / 20.0
            dist = int(100 * (1.75 + 1.25 * math.sin(2 * math.pi * phase)))
            strength = 40 if 0.9 < phase < 0.95 else 1500
            body = HEADER + bytes([dist & 0xFF, dist >> 8, strength & 0xFF, strength >> 8,
                                   (2448 & 0xFF), 2448 >> 8])          # 50 degC
            self.pending += body + bytes([checksum(body)])
        self.sent = max(self.sent, due)

    def read(self, n=1):
        self._produce()
        chunk, self.pending[:] = bytes(self.pending[:n]), self.pending[n:]
        return chunk

    def write(self, data):
        self.written.append(bytes(data))
        if data[:3] == b'\x5A\x06\x03':
            self.rate = data[3] | (data[4] << 8)
            self.t0, self.sent = time.monotonic(), 0
            self.pending += bytes(data)                       # the sensor echoes the command

    def close(self):
        pass


class RangeReader:
    """Reads everything the sensor sent since the last call and reduces it to one reading:
    the median of the valid distances if most frames saw a target, else +inf.

    Never lets a backlog build up: the old code took one frame per timer tick from a sensor
    sending 100 frames/s, so the published range lagged further and further behind."""

    def __init__(self, port, model, min_strength):
        self.port = port
        self.model, (self.max_range, self.fov_deg, self.base, self.max_rate, self.has_temp) = model_info(model)
        self.min_range = MIN_RANGE.get(self.model, 0.1)
        self.use_strength = self.model != 'tf03'               # TF03 reports no strength
        self.min_strength = min_strength
        self.parser = FrameParser()
        self.saturated = 0

    def set_frame_rate(self, hz, wait=0.5):
        """Returns the rate set (base / n); True in ``confirmed`` if the sensor echoed it."""
        rate = nearest_rate(hz, self.base, self.max_rate)
        cmd = frame_rate_command(round(rate))
        self.port.write(cmd)
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            self.parser.feed(self.port.read(max(1, self.port.in_waiting)))
            if any(r[:3] == cmd[:3] for r in self.parser.replies):
                return rate, True
            time.sleep(0.01)
        return rate, False

    def read(self):
        """(range m or +inf, strength, temperature degC or NaN) or None if nothing new."""
        frames = self.parser.feed(self.port.read(self.port.in_waiting))
        if not frames:
            return None
        values = [classify(d, s, self.min_strength, self.use_strength) for d, s, _ in frames]
        self.saturated += sum(v is None for v in values)
        values = [v for v in values if v is not None]
        if not values:
            return None
        finite = sorted(v for v in values if math.isfinite(v))
        rng = finite[len(finite) // 2] if 2 * len(finite) > len(values) else math.inf
        _, strength, temp = frames[-1]
        temp_c = temp / 8.0 - 256.0 if self.has_temp else math.nan
        return rng, strength, temp_c
