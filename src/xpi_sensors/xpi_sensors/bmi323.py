"""Bosch BMI323 6-axis IMU: register driver over an SMBus-like object.

Datasheet BST-BMI323-DS000 and Bosch's BMI323_SensorAPI (BSD-3-Clause). I2C address 0x68 (SDO
low) or 0x69 (SDO high; DFRobot boards default to 0x69). Registers are 16 bit, little endian.
An I2C read returns two dummy bytes before the data.

    0x00 CHIP_ID   low byte 0x43
    0x01 ERR_REG   b0 fatal error, b5 accel / b6 gyro configuration error
    0x02 STATUS    b5 temperature, b6 gyro, b7 accel data ready
    0x03..0x05 ACC_DATA_X/Y/Z, 0x06..0x08 GYR_DATA_X/Y/Z, 0x09 TEMP_DATA (int16)
    0x20 ACC_CONF  [3:0] ODR, [6:4] range, [7] bandwidth, [10:8] averaging, [14:12] mode
    0x21 GYR_CONF  same layout
    0x7E CMD       0xDEAF soft reset

    T [degC] = raw / 512 + 23;  accel LSB/g = 32768 / range;  gyro LSB/(deg/s) = 32768 / range
"""
import math
import struct
import time

ADDRESSES = (0x68, 0x69)
CHIP_ID = 0x43

REG_CHIP_ID, REG_ERR, REG_STATUS = 0x00, 0x01, 0x02
REG_ACC_DATA_X, REG_TEMP_DATA = 0x03, 0x09
REG_ACC_CONF, REG_GYR_CONF, REG_CMD = 0x20, 0x21, 0x7E
CMD_SOFT_RESET = 0xDEAF
DUMMY = 2

MODE_NORMAL = 0x4
ODRS = {25: 0x6, 50: 0x7, 100: 0x8, 200: 0x9, 400: 0xA, 800: 0xB, 1600: 0xC, 3200: 0xD, 6400: 0xE}
ACC_RANGES = {2: 0, 4: 1, 8: 2, 16: 3}                  # g
GYR_RANGES = {125: 0, 250: 1, 500: 2, 1000: 3, 2000: 4}  # deg/s
INVALID = -32768                                         # 0x8000: axis disabled / not ready
G = 9.80665


def conf_word(odr_hz, range_code, mode=MODE_NORMAL, bw_quarter=False, avg=0):
    return (mode << 12) | (avg << 8) | (int(bw_quarter) << 7) | (range_code << 4) | ODRS[odr_hz]


def odr_for(rate_hz):
    """Smallest output data rate of at least rate_hz (the newest sample is read each time)."""
    for odr in sorted(ODRS):
        if odr >= rate_hz:
            return odr
    raise ValueError(f'rate {rate_hz} Hz above the highest ODR {max(ODRS)} Hz')


class BMI323:
    def __init__(self, bus, address=0x68, accel_range=8, gyro_range=2000, odr=100):
        if accel_range not in ACC_RANGES:
            raise ValueError(f'accel_range must be one of {sorted(ACC_RANGES)} g, got {accel_range}')
        if gyro_range not in GYR_RANGES:
            raise ValueError(f'gyro_range must be one of {sorted(GYR_RANGES)} deg/s, got {gyro_range}')
        if odr not in ODRS:
            raise ValueError(f'odr must be one of {sorted(ODRS)} Hz, got {odr}')
        self.bus, self.address = bus, address
        self.accel_range, self.gyro_range, self.odr = accel_range, gyro_range, odr
        self.write(REG_CMD, CMD_SOFT_RESET)
        time.sleep(0.002)
        self.read(REG_CHIP_ID)                       # dummy read after reset (datasheet)
        chip = self.read(REG_CHIP_ID) & 0xFF
        if chip != CHIP_ID:
            raise OSError(f'no BMI323 at 0x{address:02X}: chip ID 0x{chip:02X}, expected 0x{CHIP_ID:02X}')
        if self.read(REG_ERR) & 0x1:
            raise OSError('BMI323 reports a fatal error after reset')
        self.write(REG_ACC_CONF, conf_word(odr, ACC_RANGES[accel_range]))
        self.write(REG_GYR_CONF, conf_word(odr, GYR_RANGES[gyro_range]))
        time.sleep(0.05)                             # gyro start-up
        if self.read(REG_ERR) & 0x60:                # b5/b6: accel/gyro configuration error
            raise OSError(f'BMI323 rejected the configuration (ERR_REG 0x{self.read(REG_ERR):04X})')

    def read_words(self, reg, n):
        b = self.bus.read_i2c_block_data(self.address, reg, DUMMY + 2 * n)[DUMMY:]
        return list(struct.unpack(f'<{n}H', bytes(b)))

    def read(self, reg):
        return self.read_words(reg, 1)[0]

    def write(self, reg, value):
        self.bus.write_i2c_block_data(self.address, reg, [value & 0xFF, (value >> 8) & 0xFF])

    def read_all(self):
        """(accel m/s^2 xyz, gyro rad/s xyz, temperature degC or None)."""
        raw = struct.unpack('<7h', struct.pack('<7H', *self.read_words(REG_ACC_DATA_X, 7)))
        acc = tuple(v * self.accel_range / 32768.0 * G for v in raw[0:3])
        gyr = tuple(math.radians(v * self.gyro_range / 32768.0) for v in raw[3:6])
        temp = None if raw[6] == INVALID else raw[6] / 512.0 + 23.0
        return acc, gyr, temp

    def shutdown(self):
        self.write(REG_ACC_CONF, 0)                  # mode 0: disabled
        self.write(REG_GYR_CONF, 0)


def probe(bus, addresses=ADDRESSES):
    """First address of the list that answers with the BMI323 chip ID, or None."""
    for a in addresses:
        try:
            b = bus.read_i2c_block_data(a, REG_CHIP_ID, DUMMY + 2)
        except OSError:
            continue
        if b[DUMMY] == CHIP_ID:
            return a
    return None
