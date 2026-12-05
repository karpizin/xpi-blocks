"""Recognise a device from a fragment of what it sends on a serial line.

Each matcher looks for its frames in the bytes and counts only frames whose checksum is right,
so random noise at a wrong baud rate does not match. ``describe_bytes`` summarises a fragment no
matcher knows (text or binary, likely frame starts and length) for the AI identification step.
"""
import re
from collections import Counter
from dataclasses import dataclass, field

S = 'xpi_sensors'


@dataclass
class Match:
    protocol: str
    device: str
    block: tuple = None            # (package, launch file)
    frames: int = 0                # frames with a good checksum
    bad: int = 0                   # frames with the start bytes but a bad checksum
    baud: int = None               # the usual baud rate of this device
    detail: str = ''
    alternatives: list = field(default_factory=list)

    @property
    def confidence(self):
        if self.frames == 0:
            return 0.0
        share = self.frames / (self.frames + self.bad)
        return round(min(1.0, 0.5 + 0.1 * self.frames) * share, 2)

    @property
    def launch(self):
        return f'ros2 launch {self.block[0]} {self.block[1]}.launch.py' if self.block else None


def _frames(data, start, length_of, check, max_len=1024):
    """Count frames that begin with ``start``: (good, bad, first good frame)."""
    good = bad = 0
    first = None
    i = data.find(start)
    while i >= 0:
        n = length_of(data, i)
        if n is None or n > max_len:
            i = data.find(start, i + 1)
            continue
        frame = data[i:i + n]
        if len(frame) < n:
            break
        if check(frame):
            good += 1
            first = first or frame
            i = data.find(start, i + n)
        else:
            bad += 1
            i = data.find(start, i + 1)
    return good, bad, first


# --- checksums ---

def xor8(data):
    x = 0
    for b in data:
        x ^= b
    return x


def sum8(data):
    return sum(data) & 0xFF


def crc8(data, poly, init=0):
    crc = init
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def fletcher8(data):
    a = b = 0
    for x in data:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return bytes([a, b])


def crc24q(data):
    crc = 0
    for x in data:
        crc ^= x << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


# --- matchers: each returns a Match or None ---

NMEA = re.compile(rb'\$([A-Z]{2})([A-Z]{3}),([^*\r\n$]{0,80})\*([0-9A-Fa-f]{2})')
TALKERS = {b'GP': 'GPS', b'GN': 'multi-GNSS', b'GL': 'GLONASS', b'GA': 'Galileo', b'GB': 'BeiDou',
           b'BD': 'BeiDou', b'GQ': 'QZSS'}


def nmea(data):
    good = bad = 0
    talkers = Counter()
    sentences = Counter()
    for m in NMEA.finditer(data):
        body = m.group(0)[1:m.group(0).index(b'*')]
        if xor8(body) == int(m.group(4), 16):
            good += 1
            talkers[m.group(1)] += 1
            sentences[m.group(2).decode()] += 1
        else:
            bad += 1
    if not good:
        return None
    systems = ', '.join(TALKERS.get(t, t.decode()) for t, _ in talkers.most_common())
    return Match('NMEA 0183', f'GNSS receiver ({systems})', (S, 'gps'), good, bad, 9600,
                 'sentences: ' + ', '.join(s for s, _ in sentences.most_common(6)),
                 ['u-blox receivers also speak UBX: if UBX frames show up too, gps_rtk fits'])


def ubx(data):
    def length(d, i):
        return 8 + int.from_bytes(d[i + 4:i + 6], 'little') if len(d) >= i + 6 else None
    good, bad, first = _frames(data, b'\xb5\x62', length, lambda f: fletcher8(f[2:-2]) == f[-2:])
    if not good:
        return None
    return Match('u-blox UBX', 'u-blox GNSS receiver', (S, 'gps_rtk'), good, bad, 38400,
                 f'first message class 0x{first[2]:02X} id 0x{first[3]:02X}')


def rtcm3(data):
    def length(d, i):
        return 6 + ((d[i + 1] & 0x03) << 8 | d[i + 2]) if len(d) >= i + 3 else None
    good, bad, first = _frames(data, b'\xd3', length,
                               lambda f: crc24q(f[:-3]) == int.from_bytes(f[-3:], 'big'))
    if not good:
        return None
    msg = (first[3] << 4 | first[4] >> 4) if len(first) > 5 else 0
    return Match('RTCM 3', 'RTK correction stream (a base station or an NTRIP caster)',
                 (S, 'gps_rtk'), good, bad, None, f'first message type {msg}')


def ld19(data):
    good, bad, first = _frames(data, b'\x54\x2c', lambda d, i: 47,
                               lambda f: crc8(f[:46], 0x4D) == f[46])
    if not good:
        return None
    speed = int.from_bytes(first[2:4], 'little')
    return Match('LDROBOT LiDAR', 'LD19 / LD06 2D LiDAR', ('xpi_realtime', 'ld19'), good, bad,
                 230400, f'{speed} deg/s')


def benewake(data):
    good, bad, first = _frames(data, b'\x59\x59', lambda d, i: 9, lambda f: sum8(f[:8]) == f[8])
    if not good:
        return None
    dist = int.from_bytes(first[2:4], 'little')
    return Match('Benewake TF', 'TFmini / TFmini-S / TFmini Plus / TF-Luna LiDAR', (S, 'tf_lidar'),
                 good, bad, 115200, f'distance {dist} cm')


def pms5003(data):
    def length(d, i):
        return 4 + int.from_bytes(d[i + 2:i + 4], 'big') if len(d) >= i + 4 else None

    def ok(f):
        return (sum(f[:-2]) & 0xFFFF) == int.from_bytes(f[-2:], 'big')
    good, bad, first = _frames(data, b'\x42\x4d', length, ok, max_len=40)
    if not good:
        return None
    device = 'Plantower PMS5003 / PMS7003' if len(first) == 32 else f'Plantower ({len(first)}-byte frames)'
    return Match('Plantower', device, (S, 'pms5003'), good, bad, 9600,
                 f'PM2.5 {int.from_bytes(first[12:14], "big")} ug/m3')


def sbus(data):
    good = bad = 0
    for i in range(len(data) - 24):
        if data[i] == 0x0F:
            if data[i + 24] in (0x00, 0x04, 0x14, 0x24, 0x34):
                if i + 25 < len(data) and data[i + 25] == 0x0F:
                    good += 1
    if good < 3:
        return None
    return Match('SBUS', 'RC receiver with SBUS output (FrSky, Futaba, ...)', ('xpi_inputs', 'sbus'),
                 good, bad, 100000, '25-byte frames, 100000 baud 8E2; the signal is inverted '
                 '(needs an inverter on a Pi UART)')


def crsf(data):
    good = bad = 0
    types = Counter()
    for i, b in enumerate(data):
        if b in (0xC8, 0xEA, 0xEE) and i + 2 < len(data):
            n = data[i + 1]
            if 2 <= n <= 62 and i + 2 + n <= len(data):
                frame = data[i + 2:i + 2 + n]
                if crc8(frame[:-1], 0xD5) == frame[-1]:
                    good += 1
                    types[frame[0]] += 1
                elif frame[0] in (0x16, 0x14, 0x08, 0x02, 0x1E, 0x21, 0x29):
                    bad += 1
    if good < 2:
        return None
    detail = 'frame types ' + ', '.join(f'0x{t:02X}' for t, _ in types.most_common(4))
    return Match('CRSF', 'ExpressLRS / TBS Crossfire receiver', ('xpi_inputs', 'crsf'), good, bad,
                 420000, detail + (' (0x16 = RC channels)' if 0x16 in types else ''))


def ld2450(data):
    good, bad, _ = _frames(data, b'\xaa\xff\x03\x00', lambda d, i: 30, lambda f: f[28:30] == b'\x55\xcc')
    if not good:
        return None
    return Match('Hi-Link LD2450', 'HLK-LD2450 24 GHz mmWave radar', (S, 'mmwave_radar'), good, bad,
                 256000, 'model:=ld2450')


def ld6004(data):
    def ok(f):
        n = int.from_bytes(f[3:5], 'big')
        if (~xor8(f[:7])) & 0xFF != f[7]:
            return False
        return (~xor8(f[8:8 + n])) & 0xFF == f[8 + n] if n else f[8] == 0xFF

    def length2(d, i):
        if len(d) < i + 8:
            return None
        n = int.from_bytes(d[i + 3:i + 5], 'big')
        return 9 + n if n <= 1024 else None
    good, bad, first = _frames(data, b'\x01', length2, ok)
    if good < 2:
        return None
    return Match('TinyFrame (Hi-Link)', 'HLK-LD6004 / LD6002B 60 GHz mmWave radar', (S, 'mmwave_radar'),
                 good, bad, 115200, 'model:=ld6004')


def meshtastic(data):
    def length(d, i):
        return 4 + int.from_bytes(d[i + 2:i + 4], 'big') if len(d) >= i + 4 else None
    good, bad, _ = _frames(data, b'\x94\xc3', length, lambda f: 0 < len(f) - 4 <= 512, max_len=516)
    text = data.count(b'INFO  |') + data.count(b'DEBUG |')
    if not good and not text:
        return None
    return Match('Meshtastic', 'Meshtastic node (serial API)', ('xpi_comms', 'meshtastic_swarm'),
                 good + text, bad, 115200, 'protobuf frames 0x94 0xC3' if good else 'debug log text')


def micro_ros(data):
    # XRCE-DDS serial transport: HDLC-like framing (0x7E); a client without an agent keeps
    # sending CREATE_CLIENT, which carries the 'XRCE' cookie.
    n = data.count(b'XRCE')
    if not n or b'\x7e' not in data:
        return None
    return Match('micro-ROS (XRCE-DDS)', 'microcontroller running micro-ROS (xpi_mcu firmware?)',
                 ('xpi_projects', 'rover_mcu'), n, 0, 115200,
                 'start an agent: ros2 run micro_ros_agent micro_ros_agent serial --dev <port> -b 115200')


AT_REPLY = re.compile(rb'(\r\n(OK|ERROR|RDY|\+CPIN: READY|\+CSQ: \d+,\d+|OK\+[A-Z0-9:+.]+)\r\n)')


def at_modem(data):
    replies = AT_REPLY.findall(data)
    if not replies:
        return None
    seen = sorted({r[1].decode(errors='replace') for r in replies})
    hc12 = any(s.startswith('OK+') for s in seen)
    if hc12:
        return Match('AT commands', 'HC-12 433 MHz radio module (in AT mode)', ('xpi_comms', 'hc12'),
                     len(replies), 0, 9600, ', '.join(seen[:5]))
    return Match('AT commands', 'cellular modem (SIM7600, SIM800, Quectel ...)', ('xpi_comms', 'lte_modem'),
                 len(replies), 0, 115200, ', '.join(seen[:5]))


MATCHERS = (ubx, rtcm3, nmea, ld19, benewake, pms5003, ld2450, ld6004, crsf, sbus, meshtastic,
            micro_ros, at_modem)


def identify(data):
    """All protocols found in the bytes, best first."""
    found = [m for m in (f(data) for f in MATCHERS) if m]
    return sorted(found, key=lambda m: (m.confidence, m.frames), reverse=True)


def describe_bytes(data, limit=192):
    """What a fragment looks like, for a person or the AI step."""
    if not data:
        return {'length': 0}
    printable = sum(32 <= b < 127 or b in (9, 10, 13) for b in data) / len(data)
    info = {
        'length': len(data),
        'printable_share': round(printable, 2),
        'hex': data[:limit].hex(' '),
    }
    if printable > 0.85:
        info['text'] = data[:limit * 2].decode('ascii', errors='replace')
        return info
    # frame starts: two-byte sequences that repeat at a steady distance
    pairs = Counter(data[i:i + 2] for i in range(len(data) - 1))
    starts = []
    for pair, count in pairs.most_common(5):
        if count < 3:
            break
        pos = [m.start() for m in re.finditer(re.escape(pair), data)]
        gaps = Counter(b - a for a, b in zip(pos, pos[1:]))
        gap, seen = gaps.most_common(1)[0]
        starts.append({'bytes': pair.hex(' '), 'count': count, 'period': gap,
                       'steady': round(seen / max(1, len(pos) - 1), 2)})
    info['repeating'] = starts
    info['top_bytes'] = [f'{b:02x}:{c}' for b, c in Counter(data).most_common(6)]
    return info


def parse_bytes(text):
    """Bytes from what a user pastes: hex ('59 59 0a', '0x59,0x59', '59590a') or quoted text."""
    t = text.strip()
    if len(t) >= 2 and t[0] == t[-1] and t[0] in '"\'':
        return t[1:-1].encode().decode('unicode_escape').encode('latin-1')
    cleaned = re.sub(r'0x', '', t, flags=re.I)
    cleaned = re.sub(r'[\s,;:\-]', '', cleaned)
    if re.fullmatch(r'[0-9a-fA-F]*', cleaned) and len(cleaned) % 2 == 0:
        return bytes.fromhex(cleaned)
    return t.encode('latin-1', errors='replace')
