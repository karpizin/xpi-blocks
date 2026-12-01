"""Hi-Link mmWave radar protocols: stream parsers and the few commands the node sends.

HLK-LD2450 (24 GHz, up to 3 targets in 2D), UART 256000 8N1, about 10 frames/s:
    AA FF 03 00 | 3 x [x, y, speed, resolution] (uint16 little endian) | 55 CC     (30 bytes)
    x, y in mm and speed in cm/s are sign-magnitude: bit 15 set = positive, clear = negative.
    x: lateral (+ to the right seen from the sensor), y: distance straight ahead. An unused
    slot is all zeros. Datasheet example: 0E 03 B1 86 10 00 40 01 -> x -782, y 1713, -16 cm/s.
    Commands: FD FC FB FA | length (uint16 LE) | command word (LE) + value | 04 03 02 01,
    inside "enable configuration" (0x00FF, value 0x0001) ... "end configuration" (0x00FE).
    0x0080 single-target, 0x0090 multi-target tracking. ACK: command word | 0x0100.

HLK-LD6004 (60 GHz, up to 3 targets in 3D; same protocol as the LD6002B), UART 115200 8N1:
    TinyFrame: SOF 01 | ID (2, BE) | LEN (2, BE) | TYPE (2, BE) | header checksum |
               data (LEN bytes, little endian) | data checksum
    checksum = NOT (XOR of the bytes); an empty data part has checksum FF.
    TYPE 0x0A04 target location: int32 count, then per target float x, y, z (m), int32 doppler,
    int32 cluster id (20 bytes). x lateral, y depth (forward), z vertical.
    TYPE 0x0201 control (uint32 command): 0x13 top (ceiling) / 0x14 side installation.
    Based on the MIT-licensed HLK-LD6004 Arduino library (swherdman).
"""
import math
import struct
from dataclasses import dataclass

LD2450_BAUD = 256000
LD6004_BAUD = 115200

LD2450_HEADER = bytes([0xAA, 0xFF, 0x03, 0x00])
LD2450_TAIL = bytes([0x55, 0xCC])
LD2450_FRAME = 30
CMD_HEADER = bytes([0xFD, 0xFC, 0xFB, 0xFA])
CMD_TAIL = bytes([0x04, 0x03, 0x02, 0x01])
LD2450_ENABLE_CONFIG, LD2450_END_CONFIG = 0x00FF, 0x00FE
LD2450_SINGLE_TARGET, LD2450_MULTI_TARGET = 0x0080, 0x0090

TF_SOF = 0x01
TF_TARGETS = 0x0A04
TF_CONTROL = 0x0201
TF_MAX_DATA = 1024
LD6004_INSTALL = {'top': 0x13, 'side': 0x14}
LD6004_RECORD = 20


@dataclass
class Target:
    """One radar target in the sensor's own axes: x lateral (m, + right), y ahead (m), z up (m)."""
    x: float
    y: float
    z: float = 0.0
    speed: float = float('nan')    # m/s, + approaching (LD2450 only)
    ident: int = -1                # cluster/track id (LD6004 only)

    @property
    def distance(self):
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

    @property
    def bearing(self):
        """Degrees from straight ahead, + to the right."""
        return math.degrees(math.atan2(self.x, self.y))


def sign_magnitude(value):
    """LD2450 16-bit value: bit 15 set = positive."""
    return value & 0x7FFF if value & 0x8000 else -(value & 0x7FFF)


def parse_ld2450_targets(payload):
    """24 bytes (3 slots of 8) -> [Target] of the used slots."""
    out = []
    for i in range(3):
        x, y, speed, res = struct.unpack_from('<4H', payload, 8 * i)
        if x == 0 and y == 0 and speed == 0 and res == 0:
            continue
        out.append(Target(sign_magnitude(x) / 1000.0, sign_magnitude(y) / 1000.0,
                          speed=sign_magnitude(speed) / 100.0))
    return out


class LD2450Parser:
    """Feed bytes, get lists of targets (one list per complete data frame)."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0
        self.acks = []                 # (command word, status) of configuration ACKs

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(LD2450_HEADER)
            j = self.buf.find(CMD_HEADER)
            if i < 0 and j < 0:
                del self.buf[:max(0, len(self.buf) - 3)]   # keep a possibly split header
                return frames
            if j >= 0 and (i < 0 or j < i):
                if not self._ack(j):
                    return frames
                continue
            del self.buf[:i]
            if len(self.buf) < LD2450_FRAME:
                return frames
            if self.buf[LD2450_FRAME - 2:LD2450_FRAME] != LD2450_TAIL:
                self.bad_frames += 1
                del self.buf[:1]
                continue
            frames.append(parse_ld2450_targets(bytes(self.buf[4:28])))
            del self.buf[:LD2450_FRAME]

    def _ack(self, j):
        del self.buf[:j]
        if len(self.buf) < 6:
            return False
        n = self.buf[4] | (self.buf[5] << 8)
        if n > 64:                                      # not a real ACK: skip the header
            del self.buf[:1]
            return True
        if len(self.buf) < 10 + n:
            return False
        body = bytes(self.buf[6:6 + n])
        if bytes(self.buf[6 + n:10 + n]) == CMD_TAIL and n >= 4:
            word, status = struct.unpack_from('<HH', body)
            self.acks.append((word & ~0x0100, status))
            del self.buf[:10 + n]
        else:
            del self.buf[:1]
        return True


def ld2450_command(word, value=b''):
    body = struct.pack('<H', word) + bytes(value)
    return CMD_HEADER + struct.pack('<H', len(body)) + body + CMD_TAIL


def ld2450_tracking_commands(multi=True):
    """Enable configuration, set single/multi-target tracking, end configuration."""
    return [ld2450_command(LD2450_ENABLE_CONFIG, struct.pack('<H', 1)),
            ld2450_command(LD2450_MULTI_TARGET if multi else LD2450_SINGLE_TARGET),
            ld2450_command(LD2450_END_CONFIG)]


def tf_checksum(data):
    x = 0
    for b in data:
        x ^= b
    return ~x & 0xFF


def tf_frame(frame_type, data=b'', ident=0):
    head = bytes([TF_SOF]) + struct.pack('>HHH', ident & 0xFFFF, len(data), frame_type)
    head += bytes([tf_checksum(head)])
    return head + bytes(data) + bytes([tf_checksum(data) if data else 0xFF])


def ld6004_install_command(mounting, ident=1):
    if mounting not in LD6004_INSTALL:
        raise ValueError(f"mounting must be 'top' or 'side', not '{mounting}'")
    return tf_frame(TF_CONTROL, struct.pack('<I', LD6004_INSTALL[mounting]), ident)


def parse_ld6004_targets(data):
    if len(data) < 4:
        raise ValueError('target frame too short')
    (count,) = struct.unpack_from('<i', data)
    if not 0 <= count <= 8 or len(data) < 4 + count * LD6004_RECORD:
        raise ValueError(f'target frame: {count} targets in {len(data)} bytes')
    out = []
    for i in range(count):
        x, y, z, _doppler, cid = struct.unpack_from('<fffii', data, 4 + i * LD6004_RECORD)
        if all(math.isfinite(v) for v in (x, y, z)):
            out.append(Target(x, y, z, ident=cid))
    return out


class LD6004Parser:
    """TinyFrame stream parser; feed bytes, get lists of targets."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(bytes([TF_SOF]))
            if i < 0:
                self.buf.clear()
                return frames
            del self.buf[:i]
            if len(self.buf) < 8:
                return frames
            head = bytes(self.buf[:8])
            length, ftype = struct.unpack_from('>HH', head, 3)
            if tf_checksum(head[:7]) != head[7] or length > TF_MAX_DATA:
                del self.buf[:1]                 # not a frame start: resync
                continue
            if len(self.buf) < 9 + length:
                return frames
            data = bytes(self.buf[8:8 + length])
            check = self.buf[8 + length]
            if check != (tf_checksum(data) if length else 0xFF):
                self.bad_frames += 1
                del self.buf[:1]
                continue
            del self.buf[:9 + length]
            if ftype == TF_TARGETS:
                try:
                    frames.append(parse_ld6004_targets(data))
                except ValueError:
                    self.bad_frames += 1
