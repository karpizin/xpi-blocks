"""Semtech SX1276/77/78/79 (RFM95/96/98, Ai-Thinker Ra-01/Ra-02) in LoRa mode, over spidev.

Register-level driver without third-party libraries: it needs only an SPI object with
``xfer2`` (spidev.SpiDev, or a fake in the tests), so it runs on every Raspberry Pi, the
Pi 5 included. Register numbers and values follow the SX1276/77/78/79 datasheet (rev. 7).
"""
import math
import time

# Registers (LoRa mode)
REG_FIFO = 0x00
REG_OP_MODE = 0x01
REG_FRF_MSB = 0x06
REG_FRF_MID = 0x07
REG_FRF_LSB = 0x08
REG_PA_CONFIG = 0x09
REG_OCP = 0x0B
REG_LNA = 0x0C
REG_FIFO_ADDR_PTR = 0x0D
REG_FIFO_TX_BASE = 0x0E
REG_FIFO_RX_BASE = 0x0F
REG_FIFO_RX_CURRENT = 0x10
REG_IRQ_FLAGS = 0x12
REG_RX_NB_BYTES = 0x13
REG_PKT_SNR = 0x19
REG_PKT_RSSI = 0x1A
REG_MODEM_CONFIG1 = 0x1D
REG_MODEM_CONFIG2 = 0x1E
REG_PREAMBLE_MSB = 0x20
REG_PREAMBLE_LSB = 0x21
REG_PAYLOAD_LENGTH = 0x22
REG_MODEM_CONFIG3 = 0x26
REG_DETECTION_OPTIMIZE = 0x31
REG_DETECTION_THRESHOLD = 0x37
REG_SYNC_WORD = 0x39
REG_DIO_MAPPING1 = 0x40
REG_VERSION = 0x42
REG_PA_DAC = 0x4D

# RegOpMode
LONG_RANGE = 0x80
LOW_FREQ = 0x08          # registers for the low-frequency port (below 525 MHz)
MODE_SLEEP = 0x00
MODE_STDBY = 0x01
MODE_TX = 0x03
MODE_RX_CONTINUOUS = 0x05

# RegIrqFlags
IRQ_RX_DONE = 0x40
IRQ_CRC_ERROR = 0x20
IRQ_TX_DONE = 0x08

CHIP_VERSION = 0x12
FXOSC = 32e6
MAX_PAYLOAD = 255

# RegModemConfig1 bandwidth codes
BANDWIDTHS = {7800: 0, 10400: 1, 15600: 2, 20800: 3, 31250: 4, 41700: 5,
              62500: 6, 125000: 7, 250000: 8, 500000: 9}


class Sx127xError(RuntimeError):
    pass


def time_on_air(payload_len, sf, bw, cr=5, preamble=8, crc=True, ldro=None):
    """Packet air time in seconds (explicit header), Semtech AN1200.13. cr: 5..8 for 4/5..4/8."""
    tsym = (2 ** sf) / bw
    if ldro is None:
        ldro = tsym > 0.016
    de = 1 if ldro else 0
    n = 8 * payload_len - 4 * sf + 28 + 16 * (1 if crc else 0)
    symbols = 8 + max(math.ceil(n / (4 * (sf - 2 * de))) * cr, 0)
    return (preamble + 4.25) * tsym + symbols * tsym


class Sx127x:
    """Configure once with ``configure()``, then ``send()`` and ``poll_receive()``."""

    def __init__(self, spi, reset=None, sleep=time.sleep):
        """``spi``: object with xfer2(list) -> list. ``reset``: callable(level) driving
        the RESET pin (active low), or None when it is not wired."""
        self.spi = spi
        self._reset = reset
        self._sleep = sleep
        self.freq_hz = 433e6
        self.sf = 7
        self.bw = 125000
        self.cr = 5
        self.preamble = 8
        self.crc = True
        self.crc_errors = 0

    # ------------------------------------------------------------------ SPI
    def read(self, reg):
        return self.spi.xfer2([reg & 0x7F, 0x00])[1]

    def write(self, reg, value):
        self.spi.xfer2([reg | 0x80, value & 0xFF])

    def _read_fifo(self, n):
        return self.spi.xfer2([REG_FIFO] + [0x00] * n)[1:]

    def _write_fifo(self, data):
        self.spi.xfer2([REG_FIFO | 0x80] + list(data))

    def _mode(self, mode):
        lf = LOW_FREQ if self.freq_hz < 525e6 else 0
        self.write(REG_OP_MODE, LONG_RANGE | lf | mode)

    # ------------------------------------------------------------------ setup
    def reset(self):
        if self._reset is None:
            return
        self._reset(False)
        self._sleep(0.001)   # datasheet: > 100 us low
        self._reset(True)
        self._sleep(0.006)   # ready 5 ms after reset

    def configure(self, freq_mhz, sf=7, bw=125000, cr=5, tx_power=17, sync_word=0x12,
                  preamble=8, crc=True):
        """Puts the chip in LoRa mode with these settings and starts receiving."""
        if not 137.0 <= freq_mhz <= 1020.0:
            raise ValueError(f'frequency {freq_mhz} MHz is outside 137..1020 MHz')
        if not 7 <= sf <= 12:
            raise ValueError('spreading_factor must be 7..12 (SF6 needs implicit headers)')
        if bw not in BANDWIDTHS:
            raise ValueError(f'bandwidth must be one of {sorted(BANDWIDTHS)} Hz')
        if not 5 <= cr <= 8:
            raise ValueError('coding_rate must be 5..8 (4/5 .. 4/8)')
        if not 2 <= tx_power <= 20:
            raise ValueError('tx_power must be 2..20 dBm (PA_BOOST)')
        if not 6 <= preamble <= 65535:
            raise ValueError('preamble_length must be 6..65535')

        self.reset()
        version = self.read(REG_VERSION)
        if version != CHIP_VERSION:
            raise Sx127xError(
                f'no SX127x on SPI (RegVersion 0x{version:02X}, expected 0x{CHIP_VERSION:02X}): '
                'check wiring, the CS line (spi_cs) and that SPI is enabled')

        self.freq_hz, self.sf, self.bw, self.cr = freq_mhz * 1e6, sf, bw, cr
        self.preamble, self.crc = preamble, crc

        # LoRa mode can only be selected in sleep
        self.write(REG_OP_MODE, MODE_SLEEP)
        self._mode(MODE_SLEEP)
        self._sleep(0.01)
        self._mode(MODE_STDBY)

        frf = int(round(self.freq_hz * (1 << 19) / FXOSC))
        self.write(REG_FRF_MSB, frf >> 16)
        self.write(REG_FRF_MID, frf >> 8)
        self.write(REG_FRF_LSB, frf)

        self.write(REG_FIFO_TX_BASE, 0x00)   # half duplex: the whole FIFO for either
        self.write(REG_FIFO_RX_BASE, 0x00)
        self.write(REG_LNA, self.read(REG_LNA) | 0x03)   # LNA boost (HF port)

        self.write(REG_MODEM_CONFIG1, (BANDWIDTHS[bw] << 4) | ((cr - 4) << 1))  # explicit header
        self.write(REG_MODEM_CONFIG2, (sf << 4) | (0x04 if crc else 0))
        ldro = (2 ** sf) / bw > 0.016   # required when a symbol lasts longer than 16 ms
        self.write(REG_MODEM_CONFIG3, (0x08 if ldro else 0) | 0x04)   # + AGC auto
        self.write(REG_DETECTION_OPTIMIZE, 0xC3)    # SF7..12
        self.write(REG_DETECTION_THRESHOLD, 0x0A)
        self.write(REG_PREAMBLE_MSB, preamble >> 8)
        self.write(REG_PREAMBLE_LSB, preamble)
        self.write(REG_SYNC_WORD, sync_word)

        # PA_BOOST output (RFM9x, Ra-01/02 and most modules have only this one wired)
        if tx_power > 17:
            self.write(REG_PA_DAC, 0x87)   # +20 dBm mode
            self.write(REG_OCP, 0x20 | 17)  # 140 mA
            level = tx_power - 5
        else:
            self.write(REG_PA_DAC, 0x84)
            self.write(REG_OCP, 0x20 | 11)  # 100 mA
            level = tx_power - 2
        self.write(REG_PA_CONFIG, 0x80 | level)

        self.receive()

    # ------------------------------------------------------------------ traffic
    def receive(self):
        self.write(REG_DIO_MAPPING1, 0x00)   # DIO0 = RxDone
        self.write(REG_IRQ_FLAGS, 0xFF)
        self._mode(MODE_RX_CONTINUOUS)

    def send(self, payload, timeout=None):
        """Transmits ``payload`` (bytes, at most 255), waits for TxDone, returns to RX."""
        data = bytes(payload)
        if not data or len(data) > MAX_PAYLOAD:
            raise ValueError(f'payload must be 1..{MAX_PAYLOAD} bytes, got {len(data)}')
        air = time_on_air(len(data), self.sf, self.bw, self.cr, self.preamble, self.crc)
        if timeout is None:
            timeout = air * 1.5 + 0.1
        self._mode(MODE_STDBY)
        self.write(REG_FIFO_ADDR_PTR, 0x00)
        self._write_fifo(data)
        self.write(REG_PAYLOAD_LENGTH, len(data))
        self.write(REG_DIO_MAPPING1, 0x40)   # DIO0 = TxDone
        self.write(REG_IRQ_FLAGS, 0xFF)
        self._mode(MODE_TX)
        deadline = time.monotonic() + timeout
        try:
            while not self.read(REG_IRQ_FLAGS) & IRQ_TX_DONE:
                if time.monotonic() > deadline:
                    raise Sx127xError(f'TX timeout after {timeout:.2f} s (no TxDone)')
                self._sleep(min(0.002, air / 10))
        finally:
            self.receive()
        return air

    def poll_receive(self):
        """Returns (payload bytes, rssi dBm, snr dB) for a received packet, else None.
        Packets with a CRC error are dropped and counted in ``crc_errors``."""
        flags = self.read(REG_IRQ_FLAGS)
        if not flags & IRQ_RX_DONE:
            return None
        self.write(REG_IRQ_FLAGS, 0xFF)
        if flags & IRQ_CRC_ERROR:
            self.crc_errors += 1
            return None
        n = self.read(REG_RX_NB_BYTES)
        self.write(REG_FIFO_ADDR_PTR, self.read(REG_FIFO_RX_CURRENT))
        data = bytes(self._read_fifo(n))
        snr_raw = self.read(REG_PKT_SNR)
        snr = (snr_raw - 256 if snr_raw > 127 else snr_raw) / 4.0
        rssi = self.read(REG_PKT_RSSI) - (164 if self.freq_hz < 525e6 else 157)
        if snr < 0:
            rssi += snr   # below the noise floor (datasheet 5.5.5)
        return data, int(round(rssi)), snr

    def sleep(self):
        self._mode(MODE_SLEEP)
