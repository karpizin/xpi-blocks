"""Maxim / Analog Devices MAX17048 single-cell Li-ion fuel gauge (I2C 0x36), register driver.

Datasheet 19-6171. 16-bit registers, big-endian.

    0x02 VCELL   78.125 uV / LSB
    0x04 SOC     1/256 % / LSB (ModelGauge, no current sense resistor needed)
    0x08 VERSION 0x001x
    0x0C CONFIG  high byte RCOMP; low byte: SLEEP(7) ALSC(6) ALRT(5) ATHD(4:0),
                 SOC-low alert below (32 - ATHD) %, i.e. 1..32 %
    0x14 VALRT   high byte VALRT.MIN, low byte VALRT.MAX, 20 mV / LSB
    0x16 CRATE   signed, 0.208 %/h / LSB (+ charging, - discharging)
    0x1A STATUS  high byte: RI(0) VH(1) VL(2) VR(3) HD(4) SC(5); write 0 to clear
"""
REG_VCELL, REG_SOC, REG_MODE, REG_VERSION, REG_CONFIG = 0x02, 0x04, 0x06, 0x08, 0x0C
REG_VALRT, REG_CRATE, REG_STATUS = 0x14, 0x16, 0x1A
ADDRESS = 0x36

CONFIG_ALRT = 0x0020
STATUS_FLAGS = {0x01: 'reset', 0x02: 'voltage high', 0x04: 'voltage low', 0x08: 'voltage reset',
                0x10: 'SOC low', 0x20: 'SOC changed'}


class MAX17048:
    def __init__(self, bus, address=ADDRESS):
        self.bus, self.address = bus, address

    def read(self, reg):
        hi, lo = self.bus.read_i2c_block_data(self.address, reg, 2)
        return (hi << 8) | lo

    def write(self, reg, value):
        self.bus.write_i2c_block_data(self.address, reg, [(value >> 8) & 0xFF, value & 0xFF])

    def version(self):
        v = self.read(REG_VERSION)
        if v & 0xFFF0 != 0x0010:
            raise OSError(f'not a MAX17048/9 (version 0x{v:04X})')
        return v

    def voltage(self):
        return self.read(REG_VCELL) * 78.125e-6

    def soc(self):
        """State of charge in %, may read slightly above 100."""
        return self.read(REG_SOC) / 256.0

    def charge_rate(self):
        """%/h, positive while charging."""
        raw = self.read(REG_CRATE)
        return (raw - 0x10000 if raw & 0x8000 else raw) * 0.208

    def set_soc_alert(self, percent):
        """SOC-low alert threshold, 1..32 %."""
        percent = int(round(percent))
        if not 1 <= percent <= 32:
            raise ValueError(f'low_soc_alert must be 1..32 %, got {percent}')
        cfg = self.read(REG_CONFIG)
        self.write(REG_CONFIG, (cfg & ~0x001F & ~CONFIG_ALRT) | (32 - percent))

    def set_voltage_alerts(self, v_min, v_max):
        """0 V / 5.1 V switch an alert off."""
        lo = max(0, min(255, int(round(v_min / 0.02))))
        hi = max(0, min(255, int(round(v_max / 0.02))))
        self.write(REG_VALRT, (lo << 8) | hi)

    def alert_flags(self):
        """(alert pin active, set of reasons)."""
        active = bool(self.read(REG_CONFIG) & CONFIG_ALRT)
        status = self.read(REG_STATUS) >> 8
        return active, {name for bit, name in STATUS_FLAGS.items() if status & bit}

    def clear_alerts(self):
        self.write(REG_STATUS, self.read(REG_STATUS) & 0x40FF)   # keep EnVR, clear the flags
        self.write(REG_CONFIG, self.read(REG_CONFIG) & ~CONFIG_ALRT)


class SimulatedBus:
    """mock_hardware: a cell discharging at about 12 %/h from 60 %, with the chip's alert logic."""
    mock_mode = True

    def __init__(self, clock):
        self.clock, self.t0 = clock, clock()
        self.regs = {REG_VERSION: 0x0012, REG_CONFIG: 0x971C, REG_VALRT: 0x00FF, REG_STATUS: 0x0100}

    def _soc(self):
        return max(0.0, 60.0 - 12.0 * (self.clock() - self.t0) / 3600.0)

    def read_i2c_block_data(self, addr, reg, n):
        soc = self._soc()
        if reg == REG_SOC:
            v = int(soc * 256)
        elif reg == REG_VCELL:
            v = int((3.3 + 0.9 * soc / 100.0) / 78.125e-6)
        elif reg == REG_CRATE:
            v = int(-12.0 / 0.208) & 0xFFFF
        else:
            v = self.regs.get(reg, 0)
            if reg in (REG_CONFIG, REG_STATUS) and soc < 32 - (self.regs[REG_CONFIG] & 0x1F):
                self.regs[REG_CONFIG] |= CONFIG_ALRT
                self.regs[REG_STATUS] |= 0x1000
                v = self.regs[reg]
        return [(v >> 8) & 0xFF, v & 0xFF]

    def write_i2c_block_data(self, addr, reg, data):
        self.regs[reg] = (data[0] << 8) | data[1]

    def close(self):
        pass
