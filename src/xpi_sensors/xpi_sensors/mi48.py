"""Meridian MI48 thermal image processor with an 80x62 SenXor array (Waveshare Thermal Camera HAT
and Thermal-44/90 Camera Module): registers over I2C, frames over SPI.

MI48x3 datasheet v3.1.3. I2C address 0x40 (0x41 with the ADDR resistor moved).

    0xB1 FRAME_MODE      b0 single frame, b1 continuous stream, b5 NO_HEADER (reset value 0x20)
    0xB2/0xB3 FW_VERSION MAJOR.MINOR (b7:4, b3:0), BUILD
    0xB4 FRAME_RATE      divider: fps = FPS_MAX / divider, 0 = FPS_MAX
    0xB6 STATUS          b1 readout too slow, b2 SenXor interface error, b3 capture error,
                         b4 DATA_READY, b5 booting up
    0xBA SENXOR_TYPE     b4:0 camera type
    0xCA EMISSIVITY      percent (95)
    0xCB OFFSET_CORR     signed, 0.05 K steps
    0xD0 FILTER_CONTROL  b0 temporal filter, b1 its re-init, b2 rolling average,
                         b5 median 5x5 (else 3x3), b6 median filter

SPI: mode 0, 16-bit words MSB first, the host clocks out zeros. A frame with header is 5040
words: 80 header words (word 0 frame counter, 1 VDD in 0.1 mV, 2 die temperature in 0.01 K,
3-4 time stamp, 5 max and 6 min pixel in 0.1 K, 7 CRC-16/CCITT-FALSE of the pixel bytes) and
then 80 x 62 pixels, row by row, in 0.1 K. DATA_READY goes high when a frame is buffered and
low once it has been read completely.
"""
import binascii
import struct
import time

ADDRESS = 0x40
WIDTH, HEIGHT = 80, 62
HEADER_WORDS = 80
FRAME_WORDS = HEADER_WORDS + WIDTH * HEIGHT
FPS_MAX = 25.0               # Waveshare: "up to 25 FPS"

REG_FRAME_MODE, REG_FW_1, REG_FW_2, REG_FRAME_RATE = 0xB1, 0xB2, 0xB3, 0xB4
REG_STATUS, REG_SENXOR_TYPE = 0xB6, 0xBA
REG_EMISSIVITY, REG_OFFSET_CORR, REG_FILTER_CONTROL = 0xCA, 0xCB, 0xD0

MODE_SINGLE, MODE_CONTINUOUS, MODE_NO_HEADER = 0x01, 0x02, 0x20
STATUS_TOO_SLOW, STATUS_IF_ERROR, STATUS_CAPTURE_ERROR = 0x02, 0x04, 0x08
STATUS_DATA_READY, STATUS_BOOTING = 0x10, 0x20
FILTER_TEMPORAL, FILTER_TEMPORAL_INIT, FILTER_MEDIAN = 0x01, 0x02, 0x40


def crc16_ccitt_false(data):
    """CRC-16/CCITT-FALSE (polynomial 0x1021, init 0xFFFF, not reflected)."""
    return binascii.crc_hqx(bytes(data), 0xFFFF)


def swap_bytes(data):
    """Pixel bytes with each 16-bit word byte-swapped."""
    b = bytearray(data)
    b[0::2], b[1::2] = data[1::2], data[0::2]
    return bytes(b)


def divider_for(fps):
    """FRAME_RATE register value for about fps frames per second."""
    if fps <= 0 or fps > FPS_MAX:
        raise ValueError(f'fps must be in (0, {FPS_MAX}], got {fps}')
    return min(127, max(1, round(FPS_MAX / fps)))


def offset_code(kelvin):
    """OFFSET_CORR byte for a temperature offset (0.05 K steps, -6.4 .. +6.35 K)."""
    steps = round(kelvin / 0.05)
    if not -128 <= steps <= 127:
        raise ValueError(f'offset must be within -6.4 .. +6.35 K, got {kelvin}')
    return steps & 0xFF


def parse_frame(data, check_crc=True):
    """data: 2 * FRAME_WORDS bytes from SPI -> (header dict, pixels as a flat list in degC)."""
    if len(data) != 2 * FRAME_WORDS:
        raise ValueError(f'frame must be {2 * FRAME_WORDS} bytes, got {len(data)}')
    data = bytes(data)
    words = struct.unpack(f'>{HEADER_WORDS}H', data[:2 * HEADER_WORDS])
    pixel_bytes = data[2 * HEADER_WORDS:]
    # the datasheet does not say in which byte order the CRC runs over the 16-bit pixels
    if check_crc and words[7] not in (crc16_ccitt_false(pixel_bytes),
                                      crc16_ccitt_false(swap_bytes(pixel_bytes))):
        raise ValueError('frame CRC mismatch')
    header = {
        'counter': words[0], 'vdd': words[1] / 10000.0, 'die_temp': words[2] / 100.0 - 273.15,
        'max': words[5] / 10.0 - 273.15, 'min': words[6] / 10.0 - 273.15,
    }
    pixels = [v / 10.0 - 273.15 for v in struct.unpack(f'>{WIDTH * HEIGHT}H', pixel_bytes)]
    return header, pixels


class MI48:
    def __init__(self, bus, spi, address=ADDRESS, data_ready=None, cs=None, chunk=4000):
        """bus: SMBus-like; spi: spidev-like (readbytes); data_ready: callable -> bool or None
        to poll the STATUS register; cs: object with on()/off() for a GPIO chip select, or None.
        """
        self.bus, self.spi, self.address = bus, spi, address
        self.data_ready_pin, self.cs, self.chunk = data_ready, cs, chunk

    def read_reg(self, reg):
        return self.bus.read_byte_data(self.address, reg)

    def write_reg(self, reg, value):
        self.bus.write_byte_data(self.address, reg, value & 0xFF)

    def wait_boot(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        while self.read_reg(REG_STATUS) & STATUS_BOOTING:
            if time.monotonic() > deadline:
                raise OSError('MI48 still booting after reset')
            time.sleep(0.05)

    def info(self):
        fw1, fw2 = self.read_reg(REG_FW_1), self.read_reg(REG_FW_2)
        return {'type': self.read_reg(REG_SENXOR_TYPE) & 0x1F,
                'firmware': f'{fw1 >> 4}.{fw1 & 0xF}.{fw2}'}

    def check_status(self):
        status = self.read_reg(REG_STATUS)
        if status & STATUS_IF_ERROR:
            raise OSError('MI48: SenXor interface error (camera module not detected)')
        if status & STATUS_CAPTURE_ERROR:
            raise OSError('MI48: capture error')
        return status

    def configure(self, fps=12.5, emissivity=0.95, offset=0.0, temporal_filter=False,
                  median_filter=False):
        if not 0.01 <= emissivity <= 1.0:
            raise ValueError(f'emissivity must be in [0.01, 1], got {emissivity}')
        self.write_reg(REG_FRAME_MODE, 0)                 # stop a running stream first
        self.write_reg(REG_EMISSIVITY, round(emissivity * 100))
        self.write_reg(REG_OFFSET_CORR, offset_code(offset))
        flags = (FILTER_TEMPORAL | FILTER_TEMPORAL_INIT if temporal_filter else 0) | \
                (FILTER_MEDIAN if median_filter else 0)
        self.write_reg(REG_FILTER_CONTROL, flags)
        if temporal_filter:
            time.sleep(0.05)                              # TEMPORAL_INIT clears in about 40 ms
        self.write_reg(REG_FRAME_RATE, divider_for(fps))

    def start(self):
        self.write_reg(REG_FRAME_MODE, MODE_CONTINUOUS)   # header on: NO_HEADER bit clear

    def stop(self):
        self.write_reg(REG_FRAME_MODE, 0)

    def data_ready(self):
        if self.data_ready_pin is not None:
            return bool(self.data_ready_pin())
        return bool(self.read_reg(REG_STATUS) & STATUS_DATA_READY)

    def read_frame_bytes(self):
        n = 2 * FRAME_WORDS
        out = []
        if self.cs is not None:
            self.cs.off()
        try:
            while len(out) < n:                           # nSS may be released between words
                out += self.spi.readbytes(min(self.chunk, n - len(out)))
        finally:
            if self.cs is not None:
                self.cs.on()
        return out

    def read_frame(self, check_crc=True):
        """(header, pixels in degC) or None when no frame is ready."""
        if not self.data_ready():
            return None
        return parse_frame(self.read_frame_bytes(), check_crc)
