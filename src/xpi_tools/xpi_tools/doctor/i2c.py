"""I2C scan and read-only identification.

The scan detects devices as i2cdetect does (a read where a quick write could disturb EEPROMs).
Identification only reads, but setting a register pointer is a write, and a few common chips act
on any write: a PCF8574 drives its pins with the byte (LCD backlight, relay boards), an MCP4725
changes its output voltage, a TCA9548A switches its channels, an HT16K33 takes it as a command.
At addresses where such chips are usual nothing is written unless ``deep``; reads without a
pointer still run there, and when they rule the sensitive chip out the address is probed normally.
"""
import time
from dataclasses import dataclass, field

from . import kb

SCAN_FIRST, SCAN_LAST = 0x03, 0x77

# addresses where a chip that acts on any write is usual (see the module docstring)
# (0x76 / 0x77 left out: they are the BME280 / BMP280 / BME680 addresses, and a multiplexer
# strapped there is rare)
WRITE_SENSITIVE = set(range(0x20, 0x28)) | {0x3F} | set(range(0x60, 0x68)) | set(range(0x70, 0x76))
SENSITIVE_CHIPS = ('PCF8574 / PCF8574A (LCD backpack)', 'MCP4725', 'TCA9548A', 'HT16K33')


class SmbusBus:
    """A Linux I2C bus through smbus2."""

    def __init__(self, number):
        from smbus2 import SMBus, i2c_msg
        self.number = number
        self.bus = SMBus(number)
        self.msg = i2c_msg

    def present(self, addr):
        try:
            if 0x30 <= addr <= 0x37 or 0x50 <= addr <= 0x5F:
                self.bus.read_byte(addr)
            else:
                self.bus.write_quick(addr)
            return True
        except OSError:
            return False

    def read(self, addr, n):
        r = self.msg.read(addr, n)
        self.bus.i2c_rdwr(r)
        return bytes(r)

    def read_reg(self, addr, reg, n, reg16=False):
        ptr = [reg >> 8 & 0xFF, reg & 0xFF] if reg16 else [reg & 0xFF]
        w, r = self.msg.write(addr, ptr), self.msg.read(addr, n)
        self.bus.i2c_rdwr(w, r)
        return bytes(r)

    def command(self, addr, cmd, n, delay=0.002):
        """A Sensirion command: write it, wait, read the answer in a separate transfer."""
        self.bus.i2c_rdwr(self.msg.write(addr, [cmd >> 8 & 0xFF, cmd & 0xFF]))
        time.sleep(delay)
        return self.read(addr, n)

    def close(self):
        self.bus.close()


def sensirion_crc(data):
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


@dataclass
class ProbeResult:
    probe: kb.Probe
    raw: bytes = None
    value: int = None
    match: bool = None          # None: no answer or not checked
    error: str = ''

    def as_dict(self):
        return {'what': self.probe.what, 'kind': self.probe.kind, 'register': hex(self.probe.reg),
                'raw': self.raw.hex(' ') if self.raw is not None else None,
                'value': hex(self.value) if self.value is not None else None,
                'expected': [hex(v) for v in self.probe.expect], 'match': self.match,
                'weak': self.probe.weak, 'error': self.error}


def run_probe(bus, addr, probe):
    res = ProbeResult(probe)
    try:
        if probe.kind == 'read':
            raw = bus.read(addr, probe.length)
            data = raw
        elif probe.kind == 'cmd':
            raw = bus.command(addr, probe.reg, probe.length * 3)
            words = []
            for i in range(0, len(raw), 3):
                if sensirion_crc(raw[i:i + 2]) != raw[i + 2]:
                    res.raw, res.match, res.error = raw, False, 'Sensirion CRC wrong'
                    return res
                words.append(raw[i:i + 2])
            data = b''.join(words)
        else:
            raw = bus.read_reg(addr, probe.reg, probe.dummy + probe.length, probe.reg16)
            data = raw[probe.dummy:]
    except OSError as e:
        res.error = f'no answer ({e.__class__.__name__})'
        return res
    res.raw = raw
    n = probe.length * 2 if probe.kind == 'cmd' else probe.length
    value = int.from_bytes(data[:n] if probe.kind != 'cmd' else data[:2],
                           'little' if probe.little else 'big')
    if probe.mask >= 0:
        value &= probe.mask
    res.value = value
    if probe.expect:
        res.match = value in probe.expect
    elif probe.kind == 'cmd':
        res.match = True                       # every word had a good CRC
    elif probe.kind == 'read':
        res.match = None                       # an answer, nothing to compare
    return res


@dataclass
class Candidate:
    device: kb.Device
    score: float = 0.0
    results: list = field(default_factory=list)

    def as_dict(self):
        return {'device': self.device.name, 'score': self.score, 'start': kb.start_command(self.device),
                'note': self.device.note, 'probes': [r.as_dict() for r in self.results]}


@dataclass
class Found:
    bus: int
    address: int
    candidates: list = field(default_factory=list)
    skipped_writes: bool = False

    @property
    def verdict(self):
        """'identified', 'likely', 'possible' or 'unknown'."""
        if not self.candidates:
            return 'unknown'
        top = self.candidates[0].score
        second = self.candidates[1].score if len(self.candidates) > 1 else -99
        if top >= 3 and top - second >= 3:
            return 'identified'
        if top > 0 and top > second:
            return 'likely'
        return 'possible'

    def as_dict(self):
        return {'bus': self.bus, 'address': f'0x{self.address:02X}', 'verdict': self.verdict,
                'writes_skipped': self.skipped_writes,
                'candidates': [c.as_dict() for c in self.candidates]}


def score(results):
    s = 0.0
    for r in results:
        if r.match is True:
            s += 1.0 if r.probe.weak else 3.0
        elif r.match is False:
            s -= 0.5 if r.probe.weak else 3.0
    return s


def identify(bus, addr, deep=False, bus_number=0):
    """Candidates for one address, probed and ranked."""
    found = Found(bus_number, addr, [Candidate(d) for d in kb.candidates(addr)])
    writes_ok = deep or addr not in WRITE_SENSITIVE
    if not writes_ok:
        # Reads without a pointer first: a sensitive chip that does not answer them is not there.
        sensitive_left = False
        for c in found.candidates:
            if c.device.name not in SENSITIVE_CHIPS:
                continue
            reads = [p for p in c.device.probes if p.kind == 'read']
            results = [run_probe(bus, addr, p) for p in reads]
            c.results += results
            if reads and all(r.raw is None for r in results):
                c.score = -10.0                  # no answer to a plain read: not this chip
            else:
                sensitive_left = True
        writes_ok = not sensitive_left
        found.skipped_writes = sensitive_left
    for c in found.candidates:
        if c.score <= -10:
            continue
        todo = [p for p in c.device.probes if (writes_ok or p.kind == 'read') and
                not any(r.probe is p for r in c.results)]
        c.results += [run_probe(bus, addr, p) for p in todo]
        c.score = score(c.results)
    found.candidates.sort(key=lambda c: c.score, reverse=True)
    return found


def scan(bus, first=SCAN_FIRST, last=SCAN_LAST):
    return [a for a in range(first, last + 1) if bus.present(a)]


def may_read(addr, present, deep):
    """Whether the AI step may read registers at this address."""
    return addr in present and (deep or addr not in WRITE_SENSITIVE)
