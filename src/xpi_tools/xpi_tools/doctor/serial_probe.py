"""Serial ports: which there are, what USB device is behind them, and what they send.

Listening is passive: nothing is written to the port. The port is opened with DTR and RTS left
low, because toggling them resets ESP32 and Arduino boards. A port another process has open (a
running node) is skipped: reading it would take that node's bytes away.
"""
import glob
import os
import time
from dataclasses import dataclass, field

from . import kb, protocols

# (baud, parity, stop bits); SBUS last: 8E2 at 100000
BAUDS = ((115200, 'N', 1), (9600, 'N', 1), (230400, 'N', 1), (256000, 'N', 1), (38400, 'N', 1),
         (420000, 'N', 1), (100000, 'E', 2))
PATTERNS = ('/dev/serial0', '/dev/serial1', '/dev/ttyAMA*', '/dev/ttyS0', '/dev/ttyUSB*', '/dev/ttyACM*')


def list_ports(patterns=PATTERNS):
    seen, ports = set(), []
    for pat in patterns:
        for p in sorted(glob.glob(pat)):
            real = os.path.realpath(p)
            if real not in seen:
                seen.add(real)
                ports.append(p)
    return ports


def usb_info(port, sys_root='/sys/class/tty'):
    """'vid:pid' and the product string of the USB device behind a tty, or None."""
    name = os.path.basename(os.path.realpath(port))
    d = os.path.realpath(os.path.join(sys_root, name, 'device'))
    for _ in range(6):
        vid = os.path.join(d, 'idVendor')
        if os.path.exists(vid):
            def rd(f):
                try:
                    with open(os.path.join(d, f)) as fh:
                        return fh.read().strip()
                except OSError:
                    return ''
            key = f'{rd("idVendor")}:{rd("idProduct")}'.lower()
            return {'id': key, 'product': rd('product'), 'manufacturer': rd('manufacturer'),
                    'known_as': kb.USB_IDS.get(key)}
        d = os.path.dirname(d)
    return None


def users_of(port, proc='/proc'):
    """PIDs and names of processes that have the port open."""
    target = os.path.realpath(port)
    users = []
    for pid in os.listdir(proc):
        if not pid.isdigit():
            continue
        fd_dir = os.path.join(proc, pid, 'fd')
        try:
            for fd in os.listdir(fd_dir):
                if os.path.realpath(os.path.join(fd_dir, fd)) == target:
                    with open(os.path.join(proc, pid, 'comm')) as f:
                        users.append(f'{f.read().strip()} ({pid})')
                    break
        except OSError:
            continue
    return users


def listen(port, baud, parity='N', stopbits=1, seconds=1.5, opener=None):
    """Bytes received in ``seconds``; nothing is sent."""
    if opener is None:
        import serial

        def opener(port, baud, parity, stopbits):
            s = serial.Serial()
            s.port, s.baudrate, s.parity, s.stopbits, s.timeout = port, baud, parity, stopbits, 0.1
            s.dtr = False                  # set before open: no reset pulse to ESP32 / Arduino
            s.rts = False
            s.open()
            return s
    s = opener(port, baud, parity, stopbits)
    data = bytearray()
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end and len(data) < 8192:
            data += s.read(512)
    finally:
        s.close()
    return bytes(data)


@dataclass
class PortReport:
    port: str
    usb: dict = None
    busy: list = field(default_factory=list)
    matches: list = field(default_factory=list)       # protocols.Match, best first
    baud: int = None
    samples: dict = field(default_factory=dict)       # baud -> bytes (for an unknown device)
    error: str = ''

    def as_dict(self):
        best = self.matches[0] if self.matches else None
        return {
            'port': self.port, 'usb': self.usb, 'busy': self.busy, 'error': self.error,
            'baud': self.baud,
            'matches': [{'protocol': m.protocol, 'device': m.device, 'confidence': m.confidence,
                         'frames': m.frames, 'bad': m.bad, 'detail': m.detail,
                         'start': kb.serial_start(m.block, self.port) if m.block else None}
                        for m in self.matches],
            'samples': {str(b): protocols.describe_bytes(d) for b, d in self.samples.items()}
            if not best or best.confidence < 0.6 else {},
        }


def probe_port(port, bauds=BAUDS, seconds=1.5, force=False, opener=None):
    rep = PortReport(port, usb_info(port))
    rep.busy = users_of(port)
    if rep.busy and not force:
        rep.error = 'in use by ' + ', '.join(rep.busy) + ' (not read; stop it or use --force)'
        return rep
    for baud, parity, stop in bauds:
        try:
            data = listen(port, baud, parity, stop, seconds, opener)
        except Exception as e:                      # permission, unplugged, unsupported baud
            rep.error = f'{e.__class__.__name__}: {e}'
            if 'ermission' in str(e):
                break
            continue
        rep.error = ''
        if not data:
            continue
        found = protocols.identify(data)
        if found and found[0].confidence >= 0.6:
            rep.matches, rep.baud = found, baud
            return rep
        rep.samples[baud] = data[:1024]
        if found and not rep.matches:
            rep.matches, rep.baud = found, baud
    return rep
