"""Sensirion SCD40 / SCD41 CO2 sensor (NDIR): command driver over an SMBus-like object.

SCD4x datasheet (version 1.6). I2C address 0x62. 16-bit commands; every data word is followed by
a Sensirion CRC-8 (polynomial 0x31, init 0xFF).

    0x21B1 start_periodic_measurement            a sample every 5 s
    0x21AC start_low_power_periodic_measurement  a sample every 30 s (about 3 mA instead of 15)
    0x219D measure_single_shot                   SCD41 only: one sample in 5 s, idle otherwise
    0x3F86 stop_periodic_measurement             idle after 500 ms
    0xEC05 read_measurement                      CO2 ppm, T ticks, RH ticks
    0xE4B8 get_data_ready_status                 ready when the low 11 bits are not 0
    0x362F perform_forced_recalibration          target ppm -> correction + 0x8000 (0xFFFF = failed)
    0x2416 set_automatic_self_calibration_enabled 1 / 0 (idle only)
    0x2427 set_sensor_altitude                   metres above sea level (idle only)
    0xE000 set_ambient_pressure                  hPa, also while measuring; overrides the altitude
    0x3682 get_serial_number                     3 words

    T [degC] = -45 + 175 * ticks / 65535      RH [%] = 100 * ticks / 65535
"""
import time

try:
    from smbus2 import i2c_msg
except ImportError:
    i2c_msg = None

ADDRESS = 0x62

CMD_START_PERIODIC = 0x21B1
CMD_START_LOW_POWER = 0x21AC
CMD_SINGLE_SHOT = 0x219D
CMD_STOP = 0x3F86
CMD_READ = 0xEC05
CMD_DATA_READY = 0xE4B8
CMD_FRC = 0x362F
CMD_SET_ASC = 0x2416
CMD_SET_ALTITUDE = 0x2427
CMD_SET_PRESSURE = 0xE000
CMD_SERIAL = 0x3682

MODES = {'periodic': (CMD_START_PERIODIC, 5.0), 'low_power': (CMD_START_LOW_POWER, 30.0),
         'single_shot': (None, 5.0)}
STOP_TIME = 0.5
SINGLE_SHOT_TIME = 5.0


def crc8(data):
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
        b = list(data[i:i + 2])
        if crc8(b) != data[i + 2]:
            raise OSError(f'SCD4x CRC error in word {i // 3}')
        words.append((b[0] << 8) | b[1])
    return words


class SCD4x:
    def __init__(self, bus, address=ADDRESS):
        self.bus, self.address = bus, address
        self.mode = None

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

    def serial_number(self):
        w = self.command(CMD_SERIAL, read_words=3)
        return (w[0] << 32) | (w[1] << 16) | w[2]

    def stop(self):
        self.command(CMD_STOP)
        self.mode = None
        time.sleep(STOP_TIME)

    def start(self, mode):
        if mode not in MODES:
            raise ValueError(f"measurement_mode must be one of {', '.join(MODES)}, not '{mode}'")
        cmd = MODES[mode][0]
        if cmd is not None:
            self.command(cmd)
        self.mode = mode

    def trigger_single_shot(self):
        self.command(CMD_SINGLE_SHOT)

    def data_ready(self):
        (status,) = self.command(CMD_DATA_READY, read_words=1)
        return (status & 0x07FF) != 0

    def read(self):
        """(co2 ppm, temperature degC, relative humidity 0..1)."""
        co2, t, rh = self.command(CMD_READ, read_words=3)
        return co2, -45.0 + 175.0 * t / 65535.0, rh / 65535.0

    def set_asc(self, enabled):
        self.command(CMD_SET_ASC, [1 if enabled else 0])

    def set_altitude(self, metres):
        self.command(CMD_SET_ALTITUDE, [max(0, min(0xFFFF, int(round(metres))))])

    def set_pressure(self, pascal):
        self.command(CMD_SET_PRESSURE, [max(0, min(0xFFFF, int(round(pascal / 100.0))))])

    def forced_recalibration(self, target_ppm):
        """Returns the correction in ppm; restarts the measurement mode it interrupted."""
        mode = self.mode
        self.stop()
        try:
            (word,) = self.command(CMD_FRC, [int(target_ppm)], read_words=1, wait=0.4)
        finally:
            if mode is not None:
                self.start(mode)
        if word == 0xFFFF:
            raise OSError('SCD4x refused the forced recalibration (run it after at least 3 minutes '
                          'of measuring in stable air)')
        return word - 0x8000
