"""Lite-On LTR-390UV-01 ambient light / UV sensor: register driver over an SMBus-like object.

Datasheet (DS86-2015-0004): I2C address 0x53, 8-bit registers.

    0x00 MAIN_CTRL   UVS_MODE[3] (1 = UV, 0 = ambient light), ALS/UVS_ENABLE[1], SW_RESET[4]
    0x04 MEAS_RATE   resolution[6:4] (20..13 bit), measurement rate[2:0]
    0x05 GAIN        0..4 = x1, x3, x6, x9, x18
    0x06 PART_ID     0xB2 (part 0xB, revision 2)
    0x07 MAIN_STATUS data status[3] (new result), power-on status[5]
    0x0D..0x0F ALS_DATA, 0x10..0x12 UVS_DATA  20-bit little endian

The sensor measures either visible light or UV, not both at once: the node alternates.
lux = 0.6 * ALS / (gain * int_factor) * window_factor            (datasheet, section 8)
UVI = UVS / (2300 * gain/18 * 2^bits/2^20) * window_factor       (sensitivity 2300 counts per
UVI at gain x18 and 20 bit)
"""
ADDRESS = 0x53
REG_MAIN_CTRL = 0x00
REG_MEAS_RATE = 0x04
REG_GAIN = 0x05
REG_PART_ID = 0x06
REG_MAIN_STATUS = 0x07
REG_ALS_DATA = 0x0D
REG_UVS_DATA = 0x10

PART_ID = 0xB
CTRL_ENABLE = 0x02
CTRL_UVS_MODE = 0x08
STATUS_DATA = 0x08

GAINS = {1: 0, 3: 1, 6: 2, 9: 3, 18: 4}
# resolution bits -> (register code, conversion time ms, ALS int_factor)
RESOLUTIONS = {20: (0, 400.0, 4.0), 19: (1, 200.0, 2.0), 18: (2, 100.0, 1.0),
               17: (3, 50.0, 0.5), 16: (4, 25.0, 0.25), 13: (5, 12.5, 0.03125)}
# measurement rate ms -> register code
RATES = {25: 0, 50: 1, 100: 2, 200: 3, 500: 4, 1000: 5, 2000: 6}
UV_SENSITIVITY = 2300.0           # counts per UVI at gain x18, 20 bit


def meas_rate_code(bits, rate_ms):
    if bits not in RESOLUTIONS:
        raise ValueError(f'resolution must be one of {sorted(RESOLUTIONS)} bits, got {bits}')
    if rate_ms not in RATES:
        raise ValueError(f'measurement rate must be one of {sorted(RATES)} ms, got {rate_ms}')
    if RESOLUTIONS[bits][1] > rate_ms:
        raise ValueError(f'{bits}-bit conversion takes {RESOLUTIONS[bits][1]} ms, longer than the '
                         f'{rate_ms} ms measurement rate')
    return (RESOLUTIONS[bits][0] << 4) | RATES[rate_ms]


def lux_from_counts(counts, gain, bits, window_factor=1.0):
    return 0.6 * counts / (gain * RESOLUTIONS[bits][2]) * window_factor


def uvi_from_counts(counts, gain, bits, window_factor=1.0):
    sensitivity = UV_SENSITIVITY * (gain / 18.0) * (2 ** bits / 2 ** 20)
    return counts / sensitivity * window_factor


class LTR390:
    def __init__(self, bus, address=ADDRESS, gain=3, resolution_bits=18, rate_ms=100,
                 window_factor=1.0):
        if gain not in GAINS:
            raise ValueError(f'gain must be one of {sorted(GAINS)}, got {gain}')
        self.bus, self.address = bus, address
        self.gain, self.bits, self.window_factor = gain, resolution_bits, float(window_factor)
        self.conversion_ms = RESOLUTIONS[resolution_bits][1]
        rate = meas_rate_code(resolution_bits, rate_ms)
        part = self.bus.read_byte_data(address, REG_PART_ID) >> 4
        if part != PART_ID and not getattr(bus, 'mock_mode', False):
            raise OSError(f'no LTR-390 at 0x{address:02X}: part ID 0x{part:X}, expected 0x{PART_ID:X}')
        self.bus.write_byte_data(address, REG_MEAS_RATE, rate)
        self.bus.write_byte_data(address, REG_GAIN, GAINS[gain])
        self.set_mode('als')

    def set_mode(self, mode):
        """'als' (visible light) or 'uvs' (UV); the first result arrives one conversion later."""
        self.mode = mode
        ctrl = CTRL_ENABLE | (CTRL_UVS_MODE if mode == 'uvs' else 0)
        self.bus.write_byte_data(self.address, REG_MAIN_CTRL, ctrl)

    def data_ready(self):
        return bool(self.bus.read_byte_data(self.address, REG_MAIN_STATUS) & STATUS_DATA)

    def read_counts(self):
        reg = REG_UVS_DATA if self.mode == 'uvs' else REG_ALS_DATA
        b = self.bus.read_i2c_block_data(self.address, reg, 3)
        return (b[0] | (b[1] << 8) | (b[2] << 16)) & 0xFFFFF

    def read(self):
        """(mode, value, counts) of the current mode if a new result is there, else None.

        value: lux for 'als', UV index for 'uvs'.
        """
        if not self.data_ready():
            return None
        counts = self.read_counts()
        if self.mode == 'uvs':
            return 'uvs', uvi_from_counts(counts, self.gain, self.bits, self.window_factor), counts
        return 'als', lux_from_counts(counts, self.gain, self.bits, self.window_factor), counts

    def shutdown(self):
        self.bus.write_byte_data(self.address, REG_MAIN_CTRL, 0)
