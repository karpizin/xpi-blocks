"""LTR-390 and VEML7700: conversions from the datasheets, register traffic, node behaviour."""
import pytest

from xpi_sensors import ltr390, veml7700


# --- VEML7700 --------------------------------------------------------------------------------

class VemlBus:
    """Records ALS_CONF writes and returns the counts set by the test."""
    mock_mode = False

    def __init__(self, als=1000, white=1500):
        self.als, self.white, self.conf = als, white, []

    def write_word_data(self, addr, reg, value):
        assert addr == 0x10
        if reg == veml7700.REG_ALS_CONF:
            self.conf.append(value)

    def read_word_data(self, addr, reg):
        return self.als if reg == veml7700.REG_ALS else self.white


def test_veml_resolution_table():
    # datasheet table: 0.0042 lux/count at x2 / 800 ms, 1.8432 at x1/8 / 25 ms
    assert veml7700.resolution(2, 800) == pytest.approx(0.0042)
    assert veml7700.resolution(0.125, 25) == pytest.approx(2.1504)
    assert veml7700.resolution(1, 100) == pytest.approx(0.0672)


def test_veml_config_word():
    # gain x1/4 (0b11 at 12:11), 100 ms (0b0000 at 9:6), powered on
    assert veml7700.config_word(0.25, 100) == 0b11 << 11
    assert veml7700.config_word(2, 800) == (0b01 << 11) | (0b0011 << 6)
    assert veml7700.config_word(1, 25, shutdown=True) & 1 == 1
    with pytest.raises(ValueError):
        veml7700.config_word(4, 100)


def test_veml_nonlinear_correction_only_above_1000_lux():
    assert veml7700.correct_nonlinear(500.0) == 500.0
    assert veml7700.correct_nonlinear(10000.0) > 10000.0 * 1.0023


def test_veml_fixed_range_reading():
    bus = VemlBus(als=1000)
    s = veml7700.VEML7700(bus, gain=1, it_ms=100, auto_range=False)
    assert s.read() is None                                  # first result belongs to the old setup
    lux, white, counts = s.read()
    assert counts == 1000 and lux == pytest.approx(67.2)


def test_veml_auto_range_steps_and_settles():
    bus = VemlBus(als=20000)                                 # too bright for the middle range
    s = veml7700.VEML7700(bus, auto_range=True)
    start = s.range_index
    assert s.read() is None                                  # settling
    assert s.read() is None and s.range_index == start - 1   # stepped down, dropped
    bus.als = 5000
    assert s.read() is None                                  # settling after the change
    lux, _, _ = s.read()
    gain, it = s.ranges[s.range_index]
    assert lux == pytest.approx(veml7700.correct_nonlinear(5000 * veml7700.resolution(gain, it)))


def test_veml_auto_range_respects_read_period():
    s = veml7700.VEML7700(VemlBus(), auto_range=True, max_it_ms=250)
    assert max(it for _, it in s.ranges) == 200


# --- LTR-390 ---------------------------------------------------------------------------------

class LtrBus:
    mock_mode = False

    def __init__(self, als=0, uvs=0, part=0xB2):
        self.regs = {ltr390.REG_PART_ID: part}
        self.data = {ltr390.REG_ALS_DATA: als, ltr390.REG_UVS_DATA: uvs}
        self.ready = True

    def write_byte_data(self, addr, reg, value):
        assert addr == 0x53
        self.regs[reg] = value

    def read_byte_data(self, addr, reg):
        if reg == ltr390.REG_MAIN_STATUS:
            return ltr390.STATUS_DATA if self.ready else 0
        return self.regs.get(reg, 0)

    def read_i2c_block_data(self, addr, reg, length):
        v = self.data[reg]
        return [v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF]


def test_ltr_conversions_match_datasheet():
    # 2300 counts = UVI 1 at gain x18, 20 bit; lux = 0.6 * counts / (gain * int_factor)
    assert ltr390.uvi_from_counts(2300, 18, 20) == pytest.approx(1.0)
    assert ltr390.uvi_from_counts(2300 * 3 / 18 / 4, 3, 18) == pytest.approx(1.0)
    assert ltr390.lux_from_counts(1000, 3, 18) == pytest.approx(200.0)
    assert ltr390.lux_from_counts(1000, 3, 18, window_factor=1.5) == pytest.approx(300.0)


def test_ltr_setup_registers():
    bus = LtrBus()
    ltr390.LTR390(bus, gain=18, resolution_bits=20, rate_ms=500)
    assert bus.regs[ltr390.REG_GAIN] == 4
    assert bus.regs[ltr390.REG_MEAS_RATE] == (0 << 4) | 4
    assert bus.regs[ltr390.REG_MAIN_CTRL] == ltr390.CTRL_ENABLE          # ALS mode, enabled


def test_ltr_rate_shorter_than_conversion_refused():
    with pytest.raises(ValueError, match='400'):
        ltr390.meas_rate_code(20, 100)


def test_ltr_wrong_part_id():
    with pytest.raises(OSError, match='part ID'):
        ltr390.LTR390(LtrBus(part=0x00))


def test_ltr_reads_20_bit_little_endian():
    bus = LtrBus(als=0x0ABCDE)
    s = ltr390.LTR390(bus, gain=1, resolution_bits=18)
    assert s.read()[2] == 0x0ABCDE


def test_ltr_uv_mode_and_not_ready():
    bus = LtrBus(uvs=383)                       # 383 counts at x3 / 18 bit = UVI ~4.0
    s = ltr390.LTR390(bus, gain=3, resolution_bits=18)
    s.set_mode('uvs')
    assert bus.regs[ltr390.REG_MAIN_CTRL] == ltr390.CTRL_ENABLE | ltr390.CTRL_UVS_MODE
    kind, uvi, counts = s.read()
    assert kind == 'uvs' and uvi == pytest.approx(4.0, rel=0.01)
    bus.ready = False
    assert s.read() is None


# --- nodes -----------------------------------------------------------------------------------

def test_ltr_node_alternates(ros, monkeypatch):
    import xpi_sensors.ltr390_node as mod
    bus = LtrBus(als=1000, uvs=383)
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id: bus)
    node = mod.LTR390Node()
    node.timer_callback()                       # ALS result, switch to UV
    node.timer_callback()                       # UV result, switch back
    assert node.lux_pub.messages[-1].illuminance == pytest.approx(200.0)
    assert node.uvi_pub.messages[-1].data == pytest.approx(4.0, rel=0.01)
    assert bus.regs[ltr390.REG_MAIN_CTRL] == ltr390.CTRL_ENABLE


def test_ltr_node_rate_too_high_for_resolution(ros):
    from xpi_sensors.ltr390_node import LTR390Node
    ros.OVERRIDES.update(resolution=20, publish_rate=4.0, mock_hardware=True)
    with pytest.raises(ValueError, match='publish_rate'):
        LTR390Node()


def test_ltr_node_mock(ros):
    from xpi_sensors.ltr390_node import LTR390Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = LTR390Node()
    node.timer_callback()
    node.timer_callback()
    assert 1000 < node.lux_pub.messages[-1].illuminance < 3000
    assert 1.5 < node.uvi_pub.messages[-1].data < 4.5


def test_veml_node_publishes_lux(ros, monkeypatch):
    import xpi_sensors.veml7700_node as mod
    bus = VemlBus(als=1000)
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id: bus)
    ros.OVERRIDES.update(auto_range=False, gain=1.0, integration_time_ms=100)
    node = mod.VEML7700Node()
    node.timer_callback()                       # settling
    node.timer_callback()
    assert node.lux_pub.messages[-1].illuminance == pytest.approx(67.2)
    assert node.raw_pub.messages[-1].data == 1000


def test_veml_node_mock(ros):
    from xpi_sensors.veml7700_node import VEML7700Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = VEML7700Node()
    for _ in range(4):
        node.timer_callback()
    assert 100 < node.lux_pub.messages[-1].illuminance < 500


def test_veml_node_integration_longer_than_period(ros):
    from xpi_sensors.veml7700_node import VEML7700Node
    ros.OVERRIDES.update(auto_range=False, integration_time_ms=800, publish_rate=2.0, mock_hardware=True)
    with pytest.raises(ValueError, match='publish period'):
        VEML7700Node()
