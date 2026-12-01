"""Bosch BMM350 3-axis magnetometer: register driver with the factory (OTP) compensation.

Ported from Bosch's BMM350_SensorAPI (bmm350.c, floating point build), BSD-3-Clause,
Copyright (c) 2023 Bosch Sensortec GmbH. I2C address 0x14 (ADSEL low) or 0x15. An I2C read
returns two dummy bytes before the data.

Start-up: soft reset, read the 32 OTP words (offset, sensitivity, temperature coefficients,
cross-axis terms), power the OTP off, magnetic reset (bit reset BR, then flux-guide reset FGR)
in suspend mode, then set ODR/averaging and normal mode. Each reading is X, Y, Z and temperature
as signed 24-bit values, converted with fixed gains and then corrected with the OTP terms.
"""
import time

ADDRESSES = (0x14, 0x15)
CHIP_ID = 0x33

REG_CHIP_ID = 0x00
REG_PMU_AGGR_SET, REG_PMU_AXIS_EN, REG_PMU_CMD, REG_PMU_STATUS_0 = 0x04, 0x05, 0x06, 0x07
REG_MAG_X_XLSB = 0x31
REG_OTP_CMD, REG_OTP_DATA_MSB, REG_OTP_DATA_LSB, REG_OTP_STATUS = 0x50, 0x52, 0x53, 0x55
REG_CMD = 0x7E
DUMMY = 2

CMD_SOFTRESET = 0xB6
OTP_CMD_DIR_READ, OTP_CMD_PWR_OFF = 0x20, 0x80
OTP_STATUS_DONE, OTP_STATUS_ERROR = 0x01, 0xE0
PMU_SUS, PMU_NM, PMU_UPD_OAE, PMU_FGR, PMU_BR = 0x00, 0x01, 0x02, 0x05, 0x07

ODRS = {400: 0x2, 200: 0x3, 100: 0x4, 50: 0x5, 25: 0x6, 12.5: 0x7, 6.25: 0x8, 3.125: 0x9,
        1.5625: 0xA}
AVERAGING = {1: 0, 2: 1, 4: 2, 8: 3}
# highest averaging the API allows at the fast rates
MAX_AVG = {400: 1, 200: 2, 100: 4}

# OTP word indices
TEMP_OFF_SENS = 0x0D
OFFSET_X, OFFSET_Y, OFFSET_Z = 0x0E, 0x0F, 0x10
SENS_X, SENS_Y, SENS_Z = 0x10, 0x11, 0x11
TCO_X, TCO_Y, TCO_Z = 0x12, 0x13, 0x14
TCS_X, TCS_Y, TCS_Z = 0x12, 0x13, 0x14
CROSS_X_Y, CROSS_Y_X, CROSS_Z_X, CROSS_Z_Y = 0x15, 0x15, 0x16, 0x16
DUT_T0 = 0x18


def fix_sign(value, bits):
    half = 1 << (bits - 1)
    return value - 2 * half if value >= half else value


def _lsb(w):
    return w & 0x00FF


def _msb(w):
    return (w & 0xFF00) >> 8


def lsb_to_ut_degc():
    """Fixed conversion gains (update_default_coefiecents in the Bosch API)."""
    bxy_sens, bz_sens, temp_sens = 14.55, 9.0, 0.00204
    ina_xy, ina_z = 19.46, 31.0
    adc_gain, lut_gain = 1 / 1.5, 0.714607238769531
    power = 1000000.0 / 1048576.0
    xy = power / (bxy_sens * ina_xy * adc_gain * lut_gain)
    z = power / (bz_sens * ina_z * adc_gain * lut_gain)
    t = 1 / (temp_sens * adc_gain * lut_gain * 1048576)
    return xy, xy, z, t


def coefficients(otp):
    """Compensation terms from the 32 OTP words (update_mag_off_sens)."""
    off_x = otp[OFFSET_X] & 0x0FFF
    off_y = ((otp[OFFSET_X] & 0xF000) >> 4) + _lsb(otp[OFFSET_Y])
    off_z = (otp[OFFSET_Y] & 0x0F00) + _lsb(otp[OFFSET_Z])
    return {
        'offset': [fix_sign(off_x, 12), fix_sign(off_y, 12), fix_sign(off_z, 12)],
        't_offs': fix_sign(_lsb(otp[TEMP_OFF_SENS]), 8) / 5.0,
        'sens': [fix_sign(_msb(otp[SENS_X]), 8) / 256.0, fix_sign(_lsb(otp[SENS_Y]), 8) / 256.0,
                 fix_sign(_msb(otp[SENS_Z]), 8) / 256.0],
        't_sens': fix_sign(_msb(otp[TEMP_OFF_SENS]), 8) / 512.0,
        'tco': [fix_sign(_lsb(otp[i]), 8) / 32.0 for i in (TCO_X, TCO_Y, TCO_Z)],
        'tcs': [fix_sign(_msb(otp[i]), 8) / 16384.0 for i in (TCS_X, TCS_Y, TCS_Z)],
        't0': fix_sign(otp[DUT_T0], 16) / 512.0 + 23.0,
        'cross_x_y': fix_sign(_lsb(otp[CROSS_X_Y]), 8) / 800.0,
        'cross_y_x': fix_sign(_msb(otp[CROSS_Y_X]), 8) / 800.0,
        'cross_z_x': fix_sign(_lsb(otp[CROSS_Z_X]), 8) / 800.0,
        'cross_z_y': fix_sign(_msb(otp[CROSS_Z_Y]), 8) / 800.0,
    }


def compensate(raw, c):
    """raw: signed 24-bit (x, y, z, t) -> (x, y, z in uT, temperature degC).

    bmm350_get_compensated_mag_xyz_temp_data of the Bosch API.
    """
    gains = lsb_to_ut_degc()
    out = [raw[i] * gains[i] for i in range(4)]
    out[3] -= 25.49
    out[3] = (1 + c['t_sens']) * out[3] + c['t_offs']
    dt = out[3] - c['t0']
    for i in range(3):
        out[i] *= 1 + c['sens'][i]
        out[i] += c['offset'][i]
        out[i] += c['tco'][i] * dt
        out[i] /= 1 + c['tcs'][i] * dt
    xy, yx, zx, zy = c['cross_x_y'], c['cross_y_x'], c['cross_z_x'], c['cross_z_y']
    den = 1 - yx * xy
    x = (out[0] - xy * out[1]) / den
    y = (out[1] - yx * out[0]) / den
    z = out[2] + (out[0] * (yx * zy - zx) - out[1] * (zy - xy * zx)) / den
    return x, y, z, out[3]


class BMM350:
    def __init__(self, bus, address=0x14, odr=25, averaging=4):
        if odr not in ODRS:
            raise ValueError(f'odr must be one of {sorted(ODRS)} Hz, got {odr}')
        if averaging not in AVERAGING:
            raise ValueError(f'averaging must be one of {sorted(AVERAGING)}, got {averaging}')
        averaging = min(averaging, MAX_AVG.get(odr, 8))
        self.bus, self.address, self.odr, self.averaging = bus, address, odr, averaging
        time.sleep(0.003)
        self.write(REG_CMD, CMD_SOFTRESET)
        time.sleep(0.024)
        chip = self.read(REG_CHIP_ID, 1)[0]
        if chip != CHIP_ID:
            raise OSError(f'no BMM350 at 0x{address:02X}: chip ID 0x{chip:02X}, expected 0x{CHIP_ID:02X}')
        self.otp = [self.read_otp_word(i) for i in range(32)]
        self.write(REG_OTP_CMD, OTP_CMD_PWR_OFF)
        self.coef = coefficients(self.otp)
        self.magnetic_reset()
        self.write(REG_PMU_AGGR_SET, ODRS[odr] | (AVERAGING[averaging] << 4))
        self.write(REG_PMU_CMD, PMU_UPD_OAE)
        time.sleep(0.001)
        self.write(REG_PMU_AXIS_EN, 0x07)
        self.write(REG_PMU_CMD, PMU_NM)
        time.sleep(0.038)

    def read(self, reg, n):
        return self.bus.read_i2c_block_data(self.address, reg, DUMMY + n)[DUMMY:]

    def write(self, reg, value):
        self.bus.write_byte_data(self.address, reg, value)

    def read_otp_word(self, index, timeout=0.05):
        self.write(REG_OTP_CMD, OTP_CMD_DIR_READ | (index & 0x1F))
        deadline = time.monotonic() + timeout
        while True:
            time.sleep(0.0003)
            status = self.read(REG_OTP_STATUS, 1)[0]
            if status & OTP_STATUS_ERROR:
                raise OSError(f'BMM350 OTP read error 0x{status & OTP_STATUS_ERROR:02X} at word {index}')
            if status & OTP_STATUS_DONE:
                break
            if time.monotonic() > deadline:
                raise OSError(f'BMM350 OTP read of word {index} timed out')
        msb = self.read(REG_OTP_DATA_MSB, 1)[0]
        lsb = self.read(REG_OTP_DATA_LSB, 1)[0]
        return (msb << 8) | lsb

    def _pmu_value(self):
        return (self.read(REG_PMU_STATUS_0, 1)[0] & 0xE0) >> 5

    def magnetic_reset(self):
        """Bit reset, then flux-guide reset; the sensor must be in suspend mode (it is after reset)."""
        self.write(REG_PMU_CMD, PMU_BR)
        time.sleep(0.014)
        if self._pmu_value() != PMU_BR:
            raise OSError('BMM350 bit reset (BR) not confirmed')
        self.write(REG_PMU_CMD, PMU_FGR)
        time.sleep(0.018)
        if self._pmu_value() != PMU_FGR:
            raise OSError('BMM350 flux-guide reset (FGR) not confirmed')

    def read_raw(self):
        b = self.read(REG_MAG_X_XLSB, 12)
        return tuple(fix_sign(b[i] | (b[i + 1] << 8) | (b[i + 2] << 16), 24) for i in range(0, 12, 3))

    def read_compensated(self):
        """(x, y, z in microtesla, temperature degC)."""
        return compensate(self.read_raw(), self.coef)

    def shutdown(self):
        self.write(REG_PMU_CMD, PMU_SUS)


def probe(bus, addresses=ADDRESSES):
    for a in addresses:
        try:
            b = bus.read_i2c_block_data(a, REG_CHIP_ID, DUMMY + 1)
        except OSError:
            continue
        if b[DUMMY] == CHIP_ID:
            return a
    return None
