"""STCC4, BMV080 (DFRobot Gravity), BMI323 + BMM350 and MI48 thermal camera: protocol details
from the datasheets / vendor drivers, register traffic and node behaviour."""
import math
import struct

import pytest

from xpi_sensors import bmi323, bmm350, bmv080_gravity as bmv, mi48, stcc4


# --- STCC4 -----------------------------------------------------------------------------------

def test_stcc4_crc_and_conversions():
    assert stcc4.crc8([0xBE, 0xEF]) == 0x92                  # Sensirion datasheet example
    assert stcc4.temperature_to_ticks(25.0) == 26214          # power-on default in the driver docs
    assert abs(stcc4.humidity_to_ticks(50.0) - 29359) <= 1
    assert stcc4.temperature_from_ticks(26214) == pytest.approx(25.0, abs=0.01)
    assert stcc4.humidity_from_ticks(29359) == pytest.approx(50.0, abs=0.01)


class Stcc4Bus:
    """Answers STCC4 commands; records every command word."""
    def __init__(self, co2=650):
        self.co2, self.cmds, self.writes = co2, [], []

    def send(self, addr, data):
        assert addr == 0x64
        cmd = (data[0] << 8) | data[1]
        self.cmds.append(cmd)
        self.writes.append(stcc4.unpack_words(data[2:]) if len(data) > 2 else [])

    def recv(self, addr, n):
        cmd = self.cmds[-1]
        if cmd == stcc4.CMD_READ_MEASUREMENT:
            words = [self.co2 & 0xFFFF, stcc4.temperature_to_ticks(21.0),
                     stcc4.humidity_to_ticks(40.0), 0]
        elif cmd == stcc4.CMD_PRODUCT_ID:
            words = [0x0901, 0x018A, 0, 0, 0, 42]
        elif cmd == stcc4.CMD_FRC:
            words = [(-35) & 0xFFFF]
        else:
            words = [0]
        return stcc4.pack_words(words)[:n]


def test_stcc4_read_and_signed_co2():
    s = stcc4.STCC4(Stcc4Bus(co2=-5 & 0xFFFF))
    co2, t, rh, _ = s.read()
    assert co2 == -5 and t == pytest.approx(21.0, abs=0.01) and rh == pytest.approx(40.0, abs=0.01)


def test_stcc4_crc_error_detected():
    bus = Stcc4Bus()
    s = stcc4.STCC4(bus)
    good = bus.recv

    def corrupt(addr, n):
        data = good(addr, n)
        data[0] ^= 0xFF
        return data
    bus.recv = corrupt
    with pytest.raises(OSError, match='CRC'):
        s.read()


def test_stcc4_frc_stops_and_restarts(fast_sleep):
    bus = Stcc4Bus()
    s = stcc4.STCC4(bus)
    s.start()
    assert s.forced_recalibration(420) == -35
    assert bus.cmds[-3:] == [stcc4.CMD_STOP_CONTINUOUS, stcc4.CMD_FRC, stcc4.CMD_START_CONTINUOUS]
    assert bus.writes[-2] == [420]


def test_stcc4_pressure_is_sent_halved():
    bus = Stcc4Bus()
    stcc4.STCC4(bus).set_pressure_compensation(101300)
    assert bus.cmds[-1] == stcc4.CMD_SET_PRESSURE and bus.writes[-1] == [50650]


def test_stcc4_node(ros, monkeypatch):
    import xpi_sensors.stcc4_node as mod
    bus = Stcc4Bus(co2=900)
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id: bus)
    ros.OVERRIDES.update(temperature_topic='/t', humidity_topic='/rh')
    node = mod.STCC4Node()
    node.timer_callback()
    assert node.co2_pub.messages[-1].data == 900
    assert node.hum_pub.messages[-1].relative_humidity == pytest.approx(0.40, abs=0.001)
    # both ambient values known -> RH/T compensation sent
    from sensor_msgs.msg import RelativeHumidity, Temperature
    node.on_temperature(Temperature(temperature=30.0))
    assert stcc4.CMD_SET_RHT not in bus.cmds
    node.on_humidity(RelativeHumidity(relative_humidity=0.6))
    assert bus.cmds[-1] == stcc4.CMD_SET_RHT
    assert bus.writes[-1] == [stcc4.temperature_to_ticks(30.0), stcc4.humidity_to_ticks(60.0)]
    node.destroy_node()
    assert bus.cmds[-1] == stcc4.CMD_STOP_CONTINUOUS


def test_stcc4_node_rejects_fast_rate(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(publish_rate=5.0, mock_hardware=True)
    with pytest.raises(ValueError, match='publish_rate'):
        STCC4Node()


def test_stcc4_node_mock(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = STCC4Node()
    node.timer_callback()
    assert 400 < node.co2_pub.messages[-1].data < 1200


# --- BMV080 (DFRobot Gravity module) ---------------------------------------------------------

class BmvModule:
    """The module's register file behind either transport."""
    def __init__(self, pm25=15.0, flags=bmv.FLAG_DATA_READY):
        self.holding, self.pm25, self.flags, self.seq = {}, pm25, flags, 7
        self.writes = []

    def input_regs(self):
        running = self.holding.get(bmv.HOLD_ACTION) == bmv.ACTION_START
        return [bmv.PID, bmv.VID, 0, bmv.REG_MAP_VERSION, 2 if running else 4, 0,
                *bmv.float_to_regs(self.pm25 / 2), *bmv.float_to_regs(self.pm25),
                *bmv.float_to_regs(self.pm25 * 2), *bmv.float_to_regs(100.0), self.flags, self.seq]

    def read(self, fn, reg, count):
        if fn == bmv.FN_READ_INPUT:
            return self.input_regs()[reg:reg + count]
        return [self.holding.get(reg + i, 0) for i in range(count)]

    def write(self, reg, values):
        self.writes.append((reg, list(values)))
        for i, v in enumerate(values):
            self.holding[reg + i] = v


class BmvI2CBus:
    """Speaks the 0xA5 short-frame protocol on top of a BmvModule."""
    def __init__(self, module):
        self.m, self.pending = module, None

    def send(self, addr, req):
        assert addr == 0x57 and req[0] == bmv.HEADER
        fn, reg = req[1], (req[2] << 8) | req[3]
        if fn in (bmv.FN_READ_INPUT, bmv.FN_READ_HOLDING):
            regs = self.m.read(fn, reg, req[4])
            self.pending = [bmv.HEADER, fn, 2 * len(regs)] + [b for r in regs for b in (r >> 8, r & 0xFF)]
        elif fn == bmv.FN_WRITE:
            self.m.write(reg, [(req[4] << 8) | req[5]])
            self.pending = list(req)
        else:
            n = req[4]
            self.m.write(reg, [(req[6 + 2 * i] << 8) | req[7 + 2 * i] for i in range(n)])
            self.pending = [bmv.HEADER, fn, req[2], req[3], 0, n]

    def recv(self, addr, n):
        return self.pending[:n]


def test_bmv_float_and_crc_helpers():
    assert bmv.regs_to_float(*bmv.float_to_regs(12.5)) == 12.5
    assert bmv.modbus_crc(bytes([0x01, 0x03, 0x00, 0x00, 0x00, 0x01])) == 0x0A84   # 84 0A on the wire


def test_bmv_i2c_configure_and_read(fast_sleep):
    module = BmvModule(pm25=20.0)
    dev = bmv.BMV080Gravity(bmv.I2CTransport(BmvI2CBus(module)))
    assert dev.identify() == bmv.REG_MAP_VERSION
    dev.configure(mode='continuous', algorithm='high_precision', integration_time=5.0, duty_period=8)
    regs = [r for r, _ in module.writes]
    assert regs.index(bmv.HOLD_DUTY_PERIOD) < regs.index(bmv.HOLD_INTEGRATION)
    assert bmv.regs_to_float(module.holding[8], module.holding[9]) == 5.0
    assert module.holding[bmv.HOLD_ALGORITHM] == 3
    dev.start()
    d = dev.read()
    assert d['pm2_5'] == pytest.approx(20.0) and d['pm10'] == pytest.approx(40.0)
    module.flags = 0
    assert dev.read() is None


def test_bmv_rejects_short_duty_period():
    dev = bmv.BMV080Gravity(BmvModule())
    with pytest.raises(ValueError, match='duty_period'):
        dev.configure(mode='duty_cycle', integration_time=10.0, duty_period=11)


def test_bmv_i2c_error_frame(fast_sleep):
    class ErrBus(BmvI2CBus):
        def send(self, addr, req):
            self.pending = [bmv.HEADER, req[1] | 0x80, 2]
    with pytest.raises(bmv.ModuleError):
        bmv.I2CTransport(ErrBus(BmvModule())).read(bmv.FN_READ_INPUT, 0, 4)


class FakeSerial:
    """Modbus RTU slave 0x57 on top of a BmvModule."""
    def __init__(self, module):
        self.m, self.out = module, b''

    def reset_input_buffer(self):
        self.out = b''

    def write(self, frame):
        assert bmv.modbus_crc(frame[:-2]) == frame[-2] | (frame[-1] << 8)
        addr, fn, reg = frame[0], frame[1], (frame[2] << 8) | frame[3]
        if fn in (bmv.FN_READ_INPUT, bmv.FN_READ_HOLDING):
            regs = self.m.read(fn, reg, (frame[4] << 8) | frame[5])
            body = [addr, fn, 2 * len(regs)] + [b for r in regs for b in (r >> 8, r & 0xFF)]
        elif fn == bmv.FN_WRITE:
            self.m.write(reg, [(frame[4] << 8) | frame[5]])
            body = list(frame[:6])
        else:
            n = (frame[4] << 8) | frame[5]
            self.m.write(reg, [(frame[7 + 2 * i] << 8) | frame[8 + 2 * i] for i in range(n)])
            body = list(frame[:6])
        crc = bmv.modbus_crc(body)
        self.out = bytes(body + [crc & 0xFF, crc >> 8])

    def read(self, n):
        data, self.out = self.out[:n], self.out[n:]
        return data


def test_bmv_modbus_transport():
    module = BmvModule(pm25=33.0)
    dev = bmv.BMV080Gravity(bmv.ModbusTransport(FakeSerial(module)))
    assert dev.identify() == bmv.REG_MAP_VERSION
    dev.configure(integration_time=12.0, duty_period=30)
    assert bmv.regs_to_float(module.holding[8], module.holding[9]) == 12.0
    dev.start()
    assert dev.read()['pm2_5'] == pytest.approx(33.0)


def test_bmv_node_publishes_once_per_sample(ros, monkeypatch):
    import xpi_sensors.bmv080_node as mod
    module = BmvModule(pm25=8.0)
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id: BmvI2CBus(module))
    node = mod.BMV080Node()
    node.timer_callback()
    node.timer_callback()                      # same sequence number: nothing new
    assert len(node.pm25_pub.messages) == 1 and node.pm25_pub.messages[0].data == pytest.approx(8.0)
    module.seq += 1
    module.flags |= bmv.FLAG_OBSTRUCTED
    node.timer_callback()
    assert len(node.pm25_pub.messages) == 1 and node.obstructed_pub.messages[-1].data is True
    node.destroy_node()
    assert module.holding[bmv.HOLD_ACTION] == bmv.ACTION_STOP


def test_bmv_node_mock(ros):
    from xpi_sensors.bmv080_node import BMV080Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = BMV080Node()
    node.timer_callback()
    assert 0 < node.pm25_pub.messages[-1].data < 30


# --- BMI323 ----------------------------------------------------------------------------------

class Bmi323Bus:
    """16-bit little-endian registers with the two dummy bytes of an I2C read."""
    def __init__(self, address=0x69, chip=0x43, err=0):
        self.address = address
        self.regs = {bmi323.REG_CHIP_ID: chip, bmi323.REG_ERR: err}
        self.data = [0] * 7

    def write_i2c_block_data(self, addr, reg, data):
        assert addr == self.address
        self.regs[reg] = data[0] | (data[1] << 8)

    def read_i2c_block_data(self, addr, reg, length):
        if addr != self.address:
            raise OSError(121, 'Remote I/O error')
        if reg == bmi323.REG_ACC_DATA_X:
            words = self.data
        else:
            words = [self.regs.get(reg, 0)]
        out = [0xAA, 0xAA]                         # dummy bytes
        for w in words:
            w &= 0xFFFF
            out += [w & 0xFF, w >> 8]
        return out[:length]


def test_bmi323_config_word_and_odr():
    # normal mode, +-8 g, 100 Hz
    assert bmi323.conf_word(100, bmi323.ACC_RANGES[8]) == (0x4 << 12) | (2 << 4) | 0x8
    assert bmi323.odr_for(50.0) == 50 and bmi323.odr_for(60.0) == 100
    with pytest.raises(ValueError):
        bmi323.odr_for(10000)


def test_bmi323_init_and_scaling(fast_sleep):
    bus = Bmi323Bus()
    imu = bmi323.BMI323(bus, 0x69, accel_range=4, gyro_range=1000, odr=200)
    assert bus.regs[bmi323.REG_ACC_CONF] == bmi323.conf_word(200, 1)
    assert bus.regs[bmi323.REG_GYR_CONF] == bmi323.conf_word(200, 3)
    bus.data = [8192, -8192, 0, 32767, 0, -16384, 512]   # 1 g, -1 g; 1000 deg/s, -500 deg/s; 24 degC
    acc, gyr, temp = imu.read_all()
    assert acc[0] == pytest.approx(bmi323.G) and acc[1] == pytest.approx(-bmi323.G)
    assert gyr[0] == pytest.approx(math.radians(1000 * 32767 / 32768))
    assert gyr[2] == pytest.approx(math.radians(-500))
    assert temp == pytest.approx(24.0)
    bus.data[6] = -32768
    assert imu.read_all()[2] is None


def test_bmi323_wrong_chip_and_probe(fast_sleep):
    with pytest.raises(OSError, match='chip ID'):
        bmi323.BMI323(Bmi323Bus(address=0x68, chip=0x41), 0x68)
    assert bmi323.probe(Bmi323Bus(address=0x69)) == 0x69
    assert bmi323.probe(Bmi323Bus(address=0x69, chip=0)) is None


def test_bmi323_config_error_reported(fast_sleep):
    with pytest.raises(OSError, match='configuration'):
        bmi323.BMI323(Bmi323Bus(err=0x20), 0x69)


# --- BMM350 ----------------------------------------------------------------------------------

def test_bmm350_fix_sign():
    assert bmm350.fix_sign(0xFFFFFF, 24) == -1
    assert bmm350.fix_sign(0x7FFFFF, 24) == 0x7FFFFF
    assert bmm350.fix_sign(0x800, 12) == -2048


def test_bmm350_zero_otp_is_plain_gain():
    c = bmm350.coefficients([0] * 32)
    gains = bmm350.lsb_to_ut_degc()
    x, y, z, t = bmm350.compensate((1000, -2000, 3000, 0), c)
    # with zero OTP only the cross-axis-free gains and the -25.49 degC shift remain; t0 = 23 degC
    assert x == pytest.approx(1000 * gains[0]) and y == pytest.approx(-2000 * gains[1])
    assert z == pytest.approx(3000 * gains[2]) and t == pytest.approx(-25.49)


def test_bmm350_otp_bit_fields():
    otp = [0] * 32
    otp[bmm350.OFFSET_X] = 0xA000 | 0x7FF      # offset_x = 2047, upper nibble -> offset_y bits 11:8
    otp[bmm350.OFFSET_Y] = 0x0300 | 0x05       # offset_y low byte 5, offset_z bits 11:8 = 3
    otp[bmm350.OFFSET_Z] = 0x0010 | 0x0700     # offset_z low byte 0x10 / sens_x (MSB) = 7
    otp[bmm350.TEMP_OFF_SENS] = 0xFF0A         # t_sens = -1/512, t_offs = 10/5
    otp[bmm350.DUT_T0] = 1024                  # t0 = 2 + 23
    otp[bmm350.CROSS_X_Y] = 0xF808             # cross_y_x = -8/800, cross_x_y = 8/800
    c = bmm350.coefficients(otp)
    assert c['offset'] == [2047, bmm350.fix_sign(0xA05, 12), 0x310]
    assert c['sens'][0] == pytest.approx(7 / 256)
    assert c['t_offs'] == 2.0 and c['t_sens'] == pytest.approx(-1 / 512)
    assert c['t0'] == 25.0
    assert c['cross_x_y'] == pytest.approx(0.01) and c['cross_y_x'] == pytest.approx(-0.01)


class Bmm350Bus:
    def __init__(self, otp=None):
        self.otp = otp or [i * 3 for i in range(32)]
        self.reg8 = {bmm350.REG_CHIP_ID: bmm350.CHIP_ID}
        self.word = 0
        self.pmu = 0
        self.raw = (0, 0, 0, 0)
        self.writes = []

    def write_byte_data(self, addr, reg, value):
        assert addr == 0x14
        self.writes.append((reg, value))
        if reg == bmm350.REG_OTP_CMD and value & bmm350.OTP_CMD_DIR_READ:
            self.word = self.otp[value & 0x1F]
        if reg == bmm350.REG_PMU_CMD:
            self.pmu = value

    def read_i2c_block_data(self, addr, reg, length):
        if reg == bmm350.REG_OTP_STATUS:
            data = [bmm350.OTP_STATUS_DONE]
        elif reg == bmm350.REG_OTP_DATA_MSB:
            data = [self.word >> 8]
        elif reg == bmm350.REG_OTP_DATA_LSB:
            data = [self.word & 0xFF]
        elif reg == bmm350.REG_PMU_STATUS_0:
            data = [self.pmu << 5]
        elif reg == bmm350.REG_MAG_X_XLSB:
            data = []
            for v in self.raw:
                v &= 0xFFFFFF
                data += [v & 0xFF, (v >> 8) & 0xFF, v >> 16]
        else:
            data = [self.reg8.get(reg, 0)]
        return ([0, 0] + data)[:length]


def test_bmm350_init_sequence(fast_sleep):
    bus = Bmm350Bus()
    mag = bmm350.BMM350(bus, 0x14, odr=100, averaging=8)
    assert mag.otp == bus.otp and mag.averaging == 4          # 100 Hz allows at most 4
    cmds = [v for r, v in bus.writes if r == bmm350.REG_PMU_CMD]
    assert cmds == [bmm350.PMU_BR, bmm350.PMU_FGR, bmm350.PMU_UPD_OAE, bmm350.PMU_NM]
    assert (bmm350.REG_PMU_AGGR_SET, 0x4 | (2 << 4)) in bus.writes
    assert (bmm350.REG_OTP_CMD, bmm350.OTP_CMD_PWR_OFF) in bus.writes
    bus.raw = (100000, -50000, 20000, 0)
    x, y, z, _ = mag.read_compensated()
    assert (x, y, z) == pytest.approx(bmm350.compensate(bus.raw, mag.coef)[:3])


# --- BMI323 node -----------------------------------------------------------------------------

def test_bmi323_node_mock(ros):
    from xpi_sensors.bmi323_node import BMI323Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = BMI323Node()
    node.imu_callback()
    node.mag_callback()
    imu = node.imu_pub.messages[-1]
    assert imu.linear_acceleration.z == pytest.approx(bmi323.G, rel=0.01)
    assert imu.orientation_covariance[0] == -1.0
    m = node.mag_pub.messages[-1].magnetic_field
    assert math.sqrt(m.x ** 2 + m.y ** 2 + m.z ** 2) == pytest.approx(50e-6, rel=0.05)


def test_bmi323_node_without_magnetometer(ros, monkeypatch):
    import xpi_sensors.bmi323_node as mod
    bus = Bmi323Bus(address=0x68)
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id: bus)
    node = mod.BMI323Node()                     # BMM350 does not answer: warning, no ~/mag
    assert node.mag is None and not hasattr(node, 'mag_pub')
    assert any('BMM350' in r['msg'] for r in ros.LOG)
    bus.data = [0, 0, 8192, 0, 0, 0, 0]
    node.imu_callback()
    assert node.imu_pub.messages[-1].linear_acceleration.z == pytest.approx(2 * bmi323.G)


# --- MI48 thermal camera ---------------------------------------------------------------------

def make_frame(pixels_c, swap_crc=False, counter=5):
    raw = [round((p + 273.15) * 10) for p in pixels_c]
    pixel_bytes = struct.pack(f'>{len(raw)}H', *raw)
    crc_input = mi48.swap_bytes(pixel_bytes) if swap_crc else pixel_bytes
    header = [counter, 33000, 30000, 0, 0, max(raw), min(raw), mi48.crc16_ccitt_false(crc_input)]
    header += [0] * (mi48.HEADER_WORDS - len(header))
    return list(struct.pack(f'>{mi48.HEADER_WORDS}H', *header) + pixel_bytes)


def test_mi48_helpers():
    assert mi48.crc16_ccitt_false(b'123456789') == 0x29B1      # CRC catalogue check value
    assert mi48.divider_for(25.0) == 1 and mi48.divider_for(12.5) == 2
    assert mi48.offset_code(-0.75) == 0xF1                     # datasheet example
    with pytest.raises(ValueError):
        mi48.offset_code(7.0)


def test_mi48_parse_frame_both_crc_orders():
    pixels = [20.0] * (mi48.WIDTH * mi48.HEIGHT)
    pixels[mi48.WIDTH * 10 + 3] = 36.5
    for swap in (False, True):
        header, out = mi48.parse_frame(make_frame(pixels, swap_crc=swap))
        assert header['counter'] == 5 and header['vdd'] == pytest.approx(3.3)
        assert out[mi48.WIDTH * 10 + 3] == pytest.approx(36.5, abs=0.05)
        assert header['max'] == pytest.approx(36.5, abs=0.05)
    bad = make_frame(pixels)
    bad[-1] ^= 1
    with pytest.raises(ValueError, match='CRC'):
        mi48.parse_frame(bad)
    assert mi48.parse_frame(bad, check_crc=False)[1][0] == pytest.approx(20.0, abs=0.1)


class Mi48Bus:
    def __init__(self):
        self.regs = {mi48.REG_STATUS: 0, mi48.REG_FW_1: 0x21, mi48.REG_FW_2: 7,
                     mi48.REG_SENXOR_TYPE: 3}
        self.writes = []

    def read_byte_data(self, addr, reg):
        assert addr == 0x40
        return self.regs.get(reg, 0)

    def write_byte_data(self, addr, reg, value):
        self.writes.append((reg, value))
        self.regs[reg] = value


class FakeSpi:
    def __init__(self, frame):
        self.frame, self.pos, self.chunks = frame, 0, []

    def readbytes(self, n):
        self.chunks.append(n)
        out = self.frame[self.pos:self.pos + n]
        self.pos += n
        return out


def test_mi48_configure_and_chunked_read():
    bus = Mi48Bus()
    pixels = [25.0] * (mi48.WIDTH * mi48.HEIGHT)
    spi = FakeSpi(make_frame(pixels))
    ready = [True]
    cam = mi48.MI48(bus, spi, data_ready=lambda: ready[0])
    assert cam.info() == {'type': 3, 'firmware': '2.1.7'}
    cam.configure(fps=12.5, emissivity=0.98, offset=-0.75, median_filter=True)
    cam.start()
    assert bus.regs[mi48.REG_EMISSIVITY] == 98 and bus.regs[mi48.REG_OFFSET_CORR] == 0xF1
    assert bus.regs[mi48.REG_FILTER_CONTROL] == mi48.FILTER_MEDIAN
    assert bus.regs[mi48.REG_FRAME_RATE] == 2
    assert bus.regs[mi48.REG_FRAME_MODE] == mi48.MODE_CONTINUOUS     # with header
    header, out = cam.read_frame()
    assert sum(spi.chunks) == 2 * mi48.FRAME_WORDS and max(spi.chunks) <= 4000
    ready[0] = False
    assert cam.read_frame() is None


def test_mi48_reports_missing_module():
    bus = Mi48Bus()
    bus.regs[mi48.REG_STATUS] = mi48.STATUS_IF_ERROR
    with pytest.raises(OSError, match='interface'):
        mi48.MI48(bus, None).check_status()


def test_thermal_node_mock_publishes_image(ros):
    from xpi_sensors.thermal_mi48_node import ThermalMI48Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = ThermalMI48Node()
    node.camera.next = 0
    node.timer_callback()
    img = node.out.image_pub.messages[-1]
    assert (img.width, img.height, img.encoding) == (80, 62, '32FC1')
    assert len(img.data) == 80 * 62 * 4
    hot = node.out.hot_pub.messages[-1].point
    assert hot.z == pytest.approx(node.out.max_pub.messages[-1].temperature)
    assert 30 < hot.z < 35 and 0 <= hot.x < 80 and 0 <= hot.y < 62


def test_thermal_node_drops_bad_frame(ros):
    from xpi_sensors.thermal_mi48_node import ThermalMI48Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = ThermalMI48Node()

    class Bad:
        def read_frame(self, check_crc=True):
            raise ValueError('frame CRC mismatch')

        def stop(self):
            pass
    node.camera = Bad()
    node.timer_callback()
    assert node.bad_frames == 1 and not node.out.image_pub.messages


def test_thermal_node_rejects_bad_fps(ros):
    from xpi_sensors.thermal_mi48_node import ThermalMI48Node
    ros.OVERRIDES.update(mock_hardware=True, fps=40.0)
    with pytest.raises(ValueError, match='fps'):
        ThermalMI48Node()
