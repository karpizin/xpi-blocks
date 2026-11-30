"""Qorvo (Decawave) DWM1001 with PANS firmware: TLV API over UART.

The module (DWM1001-DEV, MDEK1001 or a bare DWM1001C) runs the factory PANS firmware,
configured as a *tag* (with the Decawave/Qorvo DRTLS app). Its UART (115200 8N1; on the
DWM1001-DEV also the USB port, /dev/ttyACM0) speaks a binary TLV API at power-up:
type (1 byte), length (1 byte), value.

``dwm_loc_get`` (request ``0C 00``) returns
  * ``40 01 <err>``: error code, 0 = OK;
  * ``41 0D <x y z int32 mm, LE> <qf u8>``: the tag's position from its location engine
    (quality 0 when the anchors have no positions configured or the engine is off);
  * ``49 <len> <count> count x [<addr u16> <dist u32 mm> <qf u8> <x y z int32> <qf u8>]``:
    distances to the anchors (20 bytes each). An anchor answers with ``48`` and 8-byte addresses.

If the UART is in shell mode (someone pressed Enter twice in a terminal), the TLV API does
not answer; ``quit`` returns to it.
"""
import struct
import time

TLV_RET_VAL = 0x40
TLV_POS_XYZ = 0x41
TLV_RNG_AN_DIST = 0x48   # ranges, reported by an anchor (8-byte addresses)
TLV_RNG_AN_POS_DIST = 0x49   # ranges with anchor positions, reported by a tag (2-byte addresses)
CMD_LOC_GET = bytes([0x0C, 0x00])


class DwmError(IOError):
    pass


def _position(raw):
    x, y, z, qf = struct.unpack('<iiiB', raw)
    return {'x': x / 1000.0, 'y': y / 1000.0, 'z': z / 1000.0, 'quality': qf}


def parse_ranges(tlv_type, value):
    """Anchor list of a 0x48/0x49 TLV: dicts id, distance (m), quality, position (or None)."""
    if not value:
        return []
    count = value[0]
    addr_len = 8 if tlv_type == TLV_RNG_AN_DIST else 2
    size = addr_len + 4 + 1 + 13
    if len(value) < 1 + count * size:
        raise DwmError(f'range list too short: {count} anchors in {len(value)} bytes')
    anchors = []
    for i in range(count):
        rec = value[1 + i * size:1 + (i + 1) * size]
        addr = int.from_bytes(rec[:addr_len], 'little')
        dist_mm, qf = struct.unpack('<IB', rec[addr_len:addr_len + 5])
        pos = _position(rec[addr_len + 5:])
        anchors.append({'id': f'{addr:04X}', 'distance': dist_mm / 1000.0, 'quality': qf,
                        'position': pos if pos['quality'] > 0 else None})
    return anchors


def parse_loc_get(tlvs):
    """(position dict or None, anchor list) of the TLVs answering dwm_loc_get."""
    tlvs = list(tlvs)
    if not tlvs or tlvs[0][0] != TLV_RET_VAL or len(tlvs[0][1]) != 1:
        raise DwmError(f'unexpected response {tlvs[:1]!r} (is the UART in shell mode?)')
    if tlvs[0][1][0] != 0:
        raise DwmError(f'dwm_loc_get error code {tlvs[0][1][0]}')
    position, anchors = None, []
    for t, v in tlvs[1:]:
        if t == TLV_POS_XYZ and len(v) == 13:
            p = _position(v)
            position = p if p['quality'] > 0 else None
        elif t in (TLV_RNG_AN_DIST, TLV_RNG_AN_POS_DIST):
            anchors = parse_ranges(t, v)
    return position, anchors


class DWM1001:
    """dwm_loc_get over a pyserial-like port (read/write/reset_input_buffer)."""

    def __init__(self, port, timeout=0.2):
        self.port = port
        self.timeout = timeout

    def _read_exact(self, n, deadline):
        buf = b''
        while len(buf) < n:
            if time.monotonic() > deadline:
                raise DwmError(f'timeout: got {len(buf)} of {n} bytes')
            buf += self.port.read(n - len(buf))
        return buf

    def _read_tlv(self, deadline):
        t, n = self._read_exact(2, deadline)
        return t, self._read_exact(n, deadline) if n else b''

    def loc_get(self):
        self.port.reset_input_buffer()
        self.port.write(CMD_LOC_GET)
        deadline = time.monotonic() + self.timeout
        head = self._read_exact(2, deadline)
        if head != bytes([TLV_RET_VAL, 1]):   # shell text or noise: do not wait for its "length"
            raise DwmError(f'unexpected response {head!r} (is the UART in shell mode?)')
        first = (TLV_RET_VAL, self._read_exact(1, deadline))
        tlvs = [first]
        if first[0] == TLV_RET_VAL and first[1] == b'\x00':
            # position, then the range list (the last TLV of the answer)
            while tlvs[-1][0] not in (TLV_RNG_AN_DIST, TLV_RNG_AN_POS_DIST) and len(tlvs) < 4:
                tlvs.append(self._read_tlv(deadline))
        return parse_loc_get(tlvs)

    def leave_shell(self):
        """Return a UART in shell mode to the TLV API."""
        self.port.write(b'quit\r')
        time.sleep(0.2)
        self.port.reset_input_buffer()
