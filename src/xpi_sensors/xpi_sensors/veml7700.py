"""Vishay VEML7700 ambient light sensor: register driver over an SMBus-like object.

Datasheet (rev. 1.7, 2024) and application note "Designing the VEML7700 Into an Application":
16-bit little-endian registers at I2C address 0x10.

    0x00 ALS_CONF  gain[12:11] integration time[9:6] persistence[5:4] INT_EN[1] SD[0]
    0x03 POWER_SAVING
    0x04 ALS       ambient light counts
    0x05 WHITE     white channel counts

lux = counts * resolution, resolution = 0.0042 lux/count at gain x2 and 800 ms, scaling
inversely with gain and integration time. Above about 1000 lux the response is not linear;
the application note's polynomial corrects it.
"""
ADDRESS = 0x10
REG_ALS_CONF = 0x00
REG_POWER_SAVING = 0x03
REG_ALS = 0x04
REG_WHITE = 0x05

# gain value -> register code (bits 12:11)
GAINS = {1.0: 0b00, 2.0: 0b01, 0.125: 0b10, 0.25: 0b11}
# integration time in ms -> register code (bits 9:6)
INTEGRATION_TIMES = {25: 0b1100, 50: 0b1000, 100: 0b0000, 200: 0b0001, 400: 0b0010, 800: 0b0011}

BASE_RESOLUTION = 0.0042          # lux per count at gain x2, 800 ms
# Auto-range ladder, least to most sensitive: (gain, integration time ms)
RANGES = [(0.125, 25), (0.125, 100), (0.25, 100), (1.0, 100), (2.0, 100),
          (2.0, 200), (2.0, 400), (2.0, 800)]
HIGH_COUNTS = 10000               # above: step to a less sensitive range (65535 saturates)
LOW_COUNTS = 100                  # below: step to a more sensitive range


def resolution(gain, it_ms):
    """lux per count for a gain and integration time."""
    return BASE_RESOLUTION * (2.0 / gain) * (800.0 / it_ms)


def correct_nonlinear(lux):
    """Application-note polynomial for readings above ~1000 lux."""
    if lux <= 1000.0:
        return lux
    return (6.0135e-13 * lux ** 4 - 9.3924e-9 * lux ** 3 + 8.1488e-5 * lux ** 2 + 1.0023 * lux)


def config_word(gain, it_ms, shutdown=False):
    if gain not in GAINS:
        raise ValueError(f'gain must be one of {sorted(GAINS)}, got {gain}')
    if it_ms not in INTEGRATION_TIMES:
        raise ValueError(f'integration time must be one of {sorted(INTEGRATION_TIMES)} ms, got {it_ms}')
    return (GAINS[gain] << 11) | (INTEGRATION_TIMES[it_ms] << 6) | (1 if shutdown else 0)


class VEML7700:
    def __init__(self, bus, address=ADDRESS, gain=0.25, it_ms=100, auto_range=True, max_it_ms=800):
        """max_it_ms: auto_range uses no integration time longer than this (the read period)."""
        self.bus, self.address, self.auto_range = bus, address, auto_range
        self.ranges = [r for r in RANGES if r[1] <= max_it_ms] or RANGES[:1]
        if auto_range:
            self.range_index = self.ranges.index((0.25, 100)) if (0.25, 100) in self.ranges else 0
            gain, it_ms = self.ranges[self.range_index]
        self.configure(gain, it_ms)

    def configure(self, gain, it_ms):
        self.gain, self.it_ms = float(gain), int(it_ms)
        self.bus.write_word_data(self.address, REG_POWER_SAVING, 0)        # power saving off
        self.bus.write_word_data(self.address, REG_ALS_CONF, config_word(self.gain, self.it_ms))
        self.settling = True       # the next result still belongs to the old settings

    def read(self):
        """(lux, white_lux, als_counts) or None while a new range settles.

        With auto_range the gain and integration time move one step when the counts leave
        [LOW_COUNTS, HIGH_COUNTS]; that reading is dropped and the next one uses the new range.
        """
        if self.settling:
            self.settling = False
            return None
        als = self.bus.read_word_data(self.address, REG_ALS) & 0xFFFF
        white = self.bus.read_word_data(self.address, REG_WHITE) & 0xFFFF
        if self.auto_range:
            step = -1 if als > HIGH_COUNTS else 1 if als < LOW_COUNTS else 0
            new = min(max(self.range_index + step, 0), len(self.ranges) - 1)
            if new != self.range_index:
                self.range_index = new
                self.configure(*self.ranges[new])
                return None
        res = resolution(self.gain, self.it_ms)
        return correct_nonlinear(als * res), correct_nonlinear(white * res), als

    def shutdown(self):
        self.bus.write_word_data(self.address, REG_ALS_CONF, config_word(self.gain, self.it_ms, True))
