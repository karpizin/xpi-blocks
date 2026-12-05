"""Light and battery-HAT nodes stop when the bus or the chip is missing; BH1750 reads right.

BH1750, MAX44009, SW6106, OPT3001, TCS34725 and TSL2561 used to log an error and keep
running with no timer (or with a timer that did nothing), so a launch looked healthy while
nothing was published. Now a missing bus or chip raises HardwareUnavailableError, which
run_node turns into a non-zero exit.
"""
import importlib

import pytest

from xpi_commons.hardware import MOCK_HINT, HardwareUnavailableError

NODES = {
    'bh1750': 'BH1750Node',
    'max44009': 'MAX44009Node',
    'sw6106': 'SW6106Node',
    'opt3001': 'OPT3001Node',
    'tcs34725': 'TCS34725Node',
    'tsl2561': 'TSL2561Node',
}


class DeadBus:
    """The bus opens, but nothing answers at the address (no chip, wrong address)."""
    mock_mode = False

    def __init__(self):
        self.closed = False

    def __getattr__(self, name):
        def nack(*a, **k):
            raise OSError(121, 'Remote I/O error')
        return nack

    def close(self):
        self.closed = True


def _module(name):
    return importlib.import_module(f'xpi_sensors.{name}_node')


@pytest.mark.parametrize('name', sorted(NODES))
def test_no_bus_stops_the_node(ros, monkeypatch, name):
    from xpi_commons import i2c_helper

    def no_bus(bus_id):
        raise FileNotFoundError(f"[Errno 2] No such file or directory: '/dev/i2c-{bus_id}'")
    monkeypatch.delenv('XPI_MOCK_I2C', raising=False)
    monkeypatch.setattr(i2c_helper, 'SMBus', no_bus)
    mod = _module(name)
    with pytest.raises(HardwareUnavailableError, match='/dev/i2c-1') as err:
        getattr(mod, NODES[name])()
    assert str(err.value).count(MOCK_HINT) == 1                     # the hint is not repeated
    assert any(r['level'] == 'fatal' for r in ros.LOG)


@pytest.mark.parametrize('name', sorted(NODES))
def test_no_chip_stops_the_node(ros, monkeypatch, name):
    mod = _module(name)
    bus = DeadBus()
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: bus)
    with pytest.raises(HardwareUnavailableError, match='Remote I/O error'):
        getattr(mod, NODES[name])()
    assert bus.closed


# ---------------------------------------------------------------- BH1750

class BH1750Bus:
    """Commands are single bytes; a plain 2-byte read returns the last result."""
    mock_mode = False

    def __init__(self, counts=0x1234):
        self.counts = counts
        self.commands = []
        self.reads = 0

    def write_byte(self, addr, value):
        self.commands.append(value)

    def i2c_rdwr(self, *msgs):
        for m in msgs:
            m.buf[0] = bytes([self.counts >> 8])
            m.buf[1] = bytes([self.counts & 0xFF])
        self.reads += 1

    def read_i2c_block_data(self, *a):
        raise AssertionError('a block read sends the mode byte as a command first')

    def close(self):
        pass


@pytest.fixture
def bh1750(ros, monkeypatch):
    mod = _module('bh1750')

    def make(bus=None, **params):
        bus = bus or BH1750Bus()
        monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: bus)
        ros.OVERRIDES.update(params)
        return mod.BH1750Node(), bus
    return make


def test_bh1750_conversion():
    mod = _module('bh1750')
    assert mod.counts_to_lux(1200, 'CONTINUOUS_HIGH_RES_MODE') == pytest.approx(1000.0)
    assert mod.counts_to_lux(1200, 'CONTINUOUS_LOW_RES_MODE') == pytest.approx(1000.0)
    assert mod.counts_to_lux(1200, 'CONTINUOUS_HIGH_RES_MODE_2') == pytest.approx(500.0)   # 0.5 lx steps
    assert mod.counts_to_lux(1200, 'ONE_TIME_HIGH_RES_MODE_2') == pytest.approx(500.0)
    assert mod.counts_to_lux(0xFFFF, 'CONTINUOUS_HIGH_RES_MODE') == pytest.approx(54612.5)


def test_bh1750_continuous_mode_set_once(bh1750):
    node, bus = bh1750(mode='CONTINUOUS_HIGH_RES_MODE_2')
    assert bus.commands == [0x01, 0x07, 0x11]
    node.timer_callback()
    node.timer_callback()
    assert bus.commands == [0x01, 0x07, 0x11]                       # not restarted by reads
    assert bus.reads == 2
    assert node.pub.messages[-1].illuminance == pytest.approx(0x1234 / 2.4)


def test_bh1750_one_time_mode_triggered_each_read(bh1750):
    node, bus = bh1750(mode='ONE_TIME_LOW_RES_MODE', i2c_address=0x5C)
    assert bus.commands == [0x01, 0x07]
    node.timer_callback()
    node.timer_callback()
    assert bus.commands == [0x01, 0x07, 0x23, 0x23]
    assert node.pub.messages[-1].illuminance == pytest.approx(0x1234 / 1.2)


@pytest.mark.parametrize('params,match', [(dict(mode='POWER_DOWN'), 'mode'),
                                          (dict(mode='__init__'), 'mode'),
                                          (dict(publish_rate=0.0), 'publish_rate')])
def test_bh1750_bad_params(bh1750, params, match):
    with pytest.raises(ValueError, match=match):
        bh1750(**params)


def test_bh1750_read_error_publishes_nothing(bh1750):
    node, bus = bh1750()

    def fail(*msgs):
        raise OSError(121, 'Remote I/O error')
    bus.i2c_rdwr = fail
    node.timer_callback()
    assert node.pub.messages == []


def test_bh1750_mock(ros):
    mod = _module('bh1750')
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.BH1750Node()
    node.timer_callback()
    assert 250.0 <= node.pub.messages[-1].illuminance <= 350.0
