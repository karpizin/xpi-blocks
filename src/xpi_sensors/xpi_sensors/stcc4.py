"""Sensirion STCC4 CO2 sensor (thermal conductivity): command driver over an SMBus-like object.

Datasheet STCC4 (D1, June 2025) and Sensirion's python-i2c-stcc4 driver. I2C address 0x64
(ADDR pin low) or 0x65. Commands are 16-bit words; every 16-bit data word is followed by a
Sensirion CRC-8 (polynomial 0x31, init 0xFF).

    0x218B start_continuous_measurement     one sample per second
    0x3F86 stop_continuous_measurement      1.2 s until idle
    0xEC05 read_measurement                 CO2 (int16, ppm), T, RH, status: 4 words + CRC
    0xE000 set_rht_compensation             T ticks, RH ticks (SHT4x format)
    0xE016 set_pressure_compensation        Pa / 2
    0x362F perform_forced_recalibration     target ppm (int16) -> applied correction (int16)
    0x365B get_product_id                   32-bit product ID + 64-bit serial
    0x3632 perform_factory_reset            0 = ok

    T  [degC] = -45 + 175 * ticks / 65535      RH [%] = -6 + 125 * ticks / 65535

Boards with an SHT4x on the STCC4's own controller bus (Adafruit, DFRobot, SparkFun) let the
STCC4 read it and compensate by itself; temperature and humidity then come from that SHT4x.
Without one, give the ambient values with set_rht_compensation (defaults 25 degC / 50 %RH).
"""
import struct
import time

try:
    from smbus2 import i2c_msg
except ImportError:          # tests and machines without smbus2 use a bus with send/recv
    i2c_msg = None

ADDRESS = 0x64
ADDRESS_ALT = 0x65

CMD_START_CONTINUOUS = 0x218B
CMD_STOP_CONTINUOUS = 0x3F86
CMD_READ_MEASUREMENT = 0xEC05
CMD_SET_RHT = 0xE000
CMD_SET_PRESSURE = 0xE016
CMD_FRC = 0x362F
CMD_PRODUCT_ID = 0x365B
CMD_FACTORY_RESET = 0x3632
CMD_SELF_TEST = 0x278C

STOP_TIME = 1.2              # s, stop_continuous_measurement


def crc8(data):
    """Sensirion CRC-8 (polynomial 0x31, init 0xFF) over 2 bytes."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def pack_words(words):
    out = []
    for w in words:
        b = [(w >> 8) & 0xFF, w & 0xFF]
        out += b + [crc8(b)]
    return out


def unpack_words(data):
    words = []
    for i in range(0, len(data), 3):
        b = data[i:i + 2]
        if crc8(b) != data[i + 2]:
            raise OSError(f'STCC4 CRC error in word {i // 3}')
        words.append((b[0] << 8) | b[1])
    return words


def temperature_from_ticks(ticks):
    return -45.0 + 175.0 * ticks / 65535.0


def humidity_from_ticks(ticks):
    return -6.0 + 125.0 * ticks / 65535.0


def temperature_to_ticks(deg_c):
    return max(0, min(0xFFFF, round((deg_c + 45.0) * 65535.0 / 175.0)))


def humidity_to_ticks(rh_percent):
    return max(0, min(0xFFFF, round((rh_percent + 6.0) * 65535.0 / 125.0)))


class STCC4:
    def __init__(self, bus, address=ADDRESS):
        self.bus, self.address = bus, address
        self.running = False

    # --- transport -------------------------------------------------------------------------
    def _write(self, data):
        if hasattr(self.bus, 'send'):
            self.bus.send(self.address, data)
        else:
            self.bus.i2c_rdwr(i2c_msg.write(self.address, data))

    def _read(self, n):
        if hasattr(self.bus, 'recv'):
            return list(self.bus.recv(self.address, n))
        msg = i2c_msg.read(self.address, n)
        self.bus.i2c_rdwr(msg)
        return list(msg)

    def command(self, cmd, words=(), read_words=0, wait=0.001):
        self._write([(cmd >> 8) & 0xFF, cmd & 0xFF] + pack_words(words))
        if not read_words:
            return []
        time.sleep(wait)
        return unpack_words(self._read(3 * read_words))

    # --- API -------------------------------------------------------------------------------
    def product_id(self):
        """(product id, serial number); also a communication check."""
        w = self.command(CMD_PRODUCT_ID, read_words=6)
        return (w[0] << 16) | w[1], (w[2] << 48) | (w[3] << 32) | (w[4] << 16) | w[5]

    def start(self):
        self.command(CMD_START_CONTINUOUS)
        self.running = True

    def stop(self):
        self.command(CMD_STOP_CONTINUOUS)
        self.running = False
        time.sleep(STOP_TIME)

    def read(self):
        """(co2 ppm, temperature degC, humidity %RH, status word)."""
        co2, t, rh, status = self.command(CMD_READ_MEASUREMENT, read_words=4)
        co2 = struct.unpack('>h', struct.pack('>H', co2))[0]
        return co2, temperature_from_ticks(t), humidity_from_ticks(rh), status

    def set_rht_compensation(self, deg_c, rh_percent):
        self.command(CMD_SET_RHT, [temperature_to_ticks(deg_c), humidity_to_ticks(rh_percent)])

    def set_pressure_compensation(self, pascal):
        self.command(CMD_SET_PRESSURE, [max(0, min(0xFFFF, int(pascal / 2)))])

    def forced_recalibration(self, target_ppm):
        """Calibrate against a known CO2 level; returns the applied correction in ppm.

        The sensor must be idle: a running measurement is stopped and restarted.
        """
        was_running = self.running
        if was_running:
            self.stop()
        try:
            (corr,) = self.command(CMD_FRC, [int(target_ppm) & 0xFFFF], read_words=1, wait=0.09)
        finally:
            if was_running:
                self.start()
        return struct.unpack('>h', struct.pack('>H', corr))[0]
