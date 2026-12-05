"""HDC1080 and IP5306: their read protocols, their conversions, and no made-up data without them."""
import pytest

from xpi_commons.hardware import HardwareUnavailableError
from xpi_sensors import hdc1080_node as mod


class Chip:
    """An HDC1080 on the bus, as the datasheet describes it.

    Writing the pointer 0x00 starts a conversion; a read that writes the pointer again
    (read_i2c_block_data) starts another one and is not acknowledged while converting;
    a plain read returns temperature then humidity."""
    mock_mode = False

    def __init__(self, temp_raw=0x6666, hum_raw=0x8000, ids=(0x5449, 0x1050)):
        self.temp_raw, self.hum_raw, self.ids = temp_raw, hum_raw, ids
        self.ops, self.converting, self.closed = [], False, False

    def read_i2c_block_data(self, addr, reg, n):
        self.ops.append(('read_reg', reg, n))
        if reg == mod.REG_TEMPERATURE:
            self.converting = True                     # the pointer write restarts the conversion
            raise OSError(121, 'Remote I/O error')     # and the read is NACKed
        word = {mod.REG_MANUFACTURER_ID: self.ids[0], mod.REG_DEVICE_ID: self.ids[1]}.get(reg, 0)
        return [word >> 8, word & 0xFF][:n]

    def write_i2c_block_data(self, addr, reg, data):
        self.ops.append(('write_reg', reg, list(data)))

    def write_byte(self, addr, value):
        self.ops.append(('pointer', value))
        self.converting = value == mod.REG_TEMPERATURE

    def i2c_rdwr(self, *msgs):
        for m in msgs:
            assert m.flags & 1, 'only plain reads here'
            if not self.converting:
                raise OSError(121, 'no conversion started')
            data = [self.temp_raw >> 8, self.temp_raw & 0xFF, self.hum_raw >> 8, self.hum_raw & 0xFF]
            for i in range(m.len):
                m.buf[i] = bytes([data[i]])
            self.ops.append(('plain_read', m.len))
            self.converting = False

    def close(self):
        self.closed = True


@pytest.fixture
def chip(monkeypatch):
    c = Chip()
    monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: c)
    monkeypatch.setattr(mod.time, 'sleep', lambda s: None)
    return c


def test_conversions_from_the_datasheet():
    assert mod.temperature_c(0x0000) == -40.0
    assert mod.temperature_c(0x6666) == pytest.approx(26.0, abs=0.01)
    assert mod.temperature_c(0xFFFF) == pytest.approx(125.0, abs=0.01)
    assert mod.humidity_percent(0x8000) == 50.0
    assert mod.humidity_percent(0xFFFF) == pytest.approx(100.0, abs=0.01)


def test_init_checks_the_ids_and_writes_the_16_bit_config(ros, chip):
    mod.HDC1080Node()
    assert chip.ops[:3] == [('read_reg', 0xFE, 2), ('read_reg', 0xFF, 2),
                            ('write_reg', 0x02, [0x10, 0x00])]


def test_measurement_reads_without_rewriting_the_pointer(ros, chip):
    node = mod.HDC1080Node()
    chip.ops.clear()
    node.read_data()
    assert chip.ops == [('pointer', 0x00), ('plain_read', 4)]
    assert node.temp_pub.messages[-1].temperature == pytest.approx(26.0, abs=0.01)
    assert node.hum_pub.messages[-1].relative_humidity == pytest.approx(0.5)


def test_the_old_read_would_fail_on_this_chip(chip):
    """The fake chip NACKs a read that rewrites the pointer, as the datasheet says."""
    chip.write_byte(0x40, 0x00)
    with pytest.raises(OSError):
        chip.read_i2c_block_data(0x40, 0x00, 4)


def test_another_chip_at_0x40_stops_the_node(ros, monkeypatch):
    other = Chip(ids=(0x0000, 0x0000))                 # an HTU21D or INA219 answering at 0x40
    monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: other)
    with pytest.raises(HardwareUnavailableError, match='not an HDC1080'):
        mod.HDC1080Node()
    assert other.closed


def test_no_bus_stops_the_node(ros, monkeypatch):
    def no_bus(*a, **k):
        raise HardwareUnavailableError('Cannot open /dev/i2c-1')
    monkeypatch.setattr(mod, 'get_smbus', no_bus)
    with pytest.raises(HardwareUnavailableError):
        mod.HDC1080Node()


def test_a_read_error_publishes_nothing(ros, chip):
    node = mod.HDC1080Node()
    chip.converting = False

    def broken(*msgs):
        raise OSError(5, 'I/O error')
    chip.i2c_rdwr = broken
    node.read_data()
    assert node.temp_pub.messages == [] and node.hum_pub.messages == []
    assert any(r['level'] == 'error' and 'read error' in r['msg'] for r in ros.LOG)


def test_mock_mode_only_when_asked(ros, monkeypatch):
    class MockBus:
        mock_mode = True

        def close(self):
            pass
    monkeypatch.setattr(mod, 'get_smbus', lambda bus, mock=False: MockBus() if mock else pytest.fail('real bus'))
    ros.OVERRIDES['mock_hardware'] = True
    node = mod.HDC1080Node()
    node.read_data()
    assert node.temp_pub.messages and any('MOCK' in r['msg'] for r in ros.LOG)


# ---------- IP5306 (the other node that made data up without its hardware) ----------

from xpi_sensors import ip5306_node as ip  # noqa: E402


@pytest.mark.parametrize('reg, fraction', [(0x00, 1.0), (0x80, 0.75), (0xC0, 0.5), (0xE0, 0.25),
                                           (0xF0, 0.0), (0x8F, 0.75), (0xE5, 0.25)])
def test_ip5306_level_leds(reg, fraction):
    assert ip.battery_fraction(reg) == fraction


class Ip5306Bus:
    mock_mode = False

    def __init__(self, level=0xC0, status=0x08, fail=False):
        self.regs = {ip.REG_READ_LEVEL: level, ip.REG_READ0: status}
        self.fail, self.closed = fail, False

    def read_byte_data(self, addr, reg):
        if self.fail:
            raise OSError(121, 'Remote I/O error')
        return self.regs[reg]

    def close(self):
        self.closed = True


def test_ip5306_publishes_level_and_charging_without_a_made_up_voltage(ros, monkeypatch):
    import math
    bus = Ip5306Bus(level=0xC0, status=0x08)
    monkeypatch.setattr(ip, 'get_smbus', lambda *a, **k: bus)
    node = ip.IP5306Node()
    node.timer_callback()
    msg = node.battery_pub.messages[-1]
    assert msg.percentage == 0.5                     # used to be 192 / 100 = 1.92
    assert msg.power_supply_status == msg.POWER_SUPPLY_STATUS_CHARGING
    assert math.isnan(msg.voltage)                   # used to be a fixed 3.7


def test_ip5306_without_its_chip_stops(ros, monkeypatch):
    bus = Ip5306Bus(fail=True)
    monkeypatch.setattr(ip, 'get_smbus', lambda *a, **k: bus)
    with pytest.raises(HardwareUnavailableError):
        ip.IP5306Node()
    assert bus.closed


def test_ip5306_read_error_publishes_nothing(ros, monkeypatch):
    bus = Ip5306Bus()
    monkeypatch.setattr(ip, 'get_smbus', lambda *a, **k: bus)
    node = ip.IP5306Node()
    bus.fail = True
    node.timer_callback()
    assert node.battery_pub.messages == []          # used to publish 0 % ("battery empty")
