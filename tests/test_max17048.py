"""MAX17048: registers, charge rate and time left, the chip's low-battery alert."""
import math

import pytest

from xpi_sensors import max17048 as m
from xpi_sensors import max17048_node as mod


class Bus:
    def __init__(self, regs=None):
        self.regs = {m.REG_VERSION: 0x0012, m.REG_CONFIG: 0x971C, m.REG_STATUS: 0x0000,
                     m.REG_VALRT: 0x00FF, m.REG_SOC: 50 << 8, m.REG_VCELL: int(3.8 / 78.125e-6),
                     m.REG_CRATE: int(-10 / 0.208) & 0xFFFF, **(regs or {})}
        self.writes = []
        self.mock_mode = False

    def read_i2c_block_data(self, addr, reg, n):
        v = self.regs[reg]
        return [v >> 8, v & 0xFF]

    def write_i2c_block_data(self, addr, reg, data):
        self.writes.append((reg, (data[0] << 8) | data[1]))
        self.regs[reg] = (data[0] << 8) | data[1]

    def close(self):
        pass


def test_registers():
    g = m.MAX17048(Bus({m.REG_SOC: (87 << 8) | 128}))
    assert g.version() == 0x0012
    assert g.soc() == pytest.approx(87.5)
    assert g.voltage() == pytest.approx(3.8, abs=1e-4)
    assert g.charge_rate() == pytest.approx(-10.0, abs=0.21)
    with pytest.raises(OSError):
        m.MAX17048(Bus({m.REG_VERSION: 0x0000})).version()


def test_alert_configuration():
    bus = Bus()
    g = m.MAX17048(bus)
    g.set_soc_alert(15)
    assert bus.regs[m.REG_CONFIG] == 0x9700 | (32 - 15)              # RCOMP kept
    g.set_voltage_alerts(3.4, 5.1)
    assert bus.regs[m.REG_VALRT] == (170 << 8) | 255
    with pytest.raises(ValueError):
        g.set_soc_alert(40)


def test_alert_flags_and_clear():
    bus = Bus({m.REG_CONFIG: 0x973C, m.REG_STATUS: 0x4400})          # ALRT, VL + EnVR
    g = m.MAX17048(bus)
    assert g.alert_flags() == (True, {'voltage low'})
    g.clear_alerts()
    assert bus.regs[m.REG_STATUS] == 0x4000 and not bus.regs[m.REG_CONFIG] & 0x20


def test_time_left():
    assert mod.time_left(50.0, -10.0) == (pytest.approx(18000.0), pytest.approx(math.nan, nan_ok=True))
    to_empty, to_full = mod.time_left(80.0, 20.0)
    assert math.isnan(to_empty) and to_full == pytest.approx(3600.0)
    assert all(math.isnan(v) for v in mod.time_left(50.0, 0.2))


@pytest.fixture
def make(ros, monkeypatch):
    def factory(bus=None, **params):
        bus = bus or Bus()
        monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: bus)
        ros.OVERRIDES.update(params)
        return mod.MAX17048Node(), bus
    return factory


def test_node_outputs(make):
    from sensor_msgs.msg import BatteryState
    node, bus = make(low_soc_alert=12, voltage_alert_min=3.3)
    assert bus.regs[m.REG_CONFIG] & 0x1F == 20 and bus.regs[m.REG_VALRT] >> 8 == 165
    node.timer_callback()
    b = node.battery_pub.messages[-1]
    assert b.percentage == pytest.approx(0.5) and b.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
    assert math.isnan(b.current) and b.cell_voltage[0] == pytest.approx(3.8, abs=1e-4)
    assert node.rate_pub.messages[-1].data == pytest.approx(-10.0, abs=0.21)
    assert node.empty_pub.messages[-1].data == pytest.approx(18000, rel=0.03)
    assert math.isnan(node.full_pub.messages[-1].data)
    assert [x.data for x in node.alert_pub.messages] == [False]


def test_node_low_battery_alert(make, ros):
    node, bus = make(low_soc_alert=10)
    bus.regs.update({m.REG_SOC: 8 << 8, m.REG_CONFIG: bus.regs[m.REG_CONFIG] | 0x20, m.REG_STATUS: 0x1000})
    node.timer_callback()
    node.timer_callback()
    assert [x.data for x in node.alert_pub.messages] == [True]          # latched, published once
    assert any('battery low (SOC low): 8 %' in r['msg'] for r in ros.LOG)
    bus.regs.update({m.REG_SOC: 11 << 8})
    node.timer_callback()
    assert [x.data for x in node.alert_pub.messages] == [True]          # within the 2 % margin
    bus.regs.update({m.REG_SOC: 13 << 8})
    node.timer_callback()
    assert [x.data for x in node.alert_pub.messages] == [True, False]
    assert not bus.regs[m.REG_CONFIG] & 0x20


def test_node_status_full_and_charging(make):
    from sensor_msgs.msg import BatteryState
    node, bus = make(**{'rate_smoothing': 1.0})
    bus.regs.update({m.REG_CRATE: int(15 / 0.208)})
    node.timer_callback()
    assert node.battery_pub.messages[-1].power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING
    bus.regs.update({m.REG_CRATE: 0, m.REG_SOC: 100 << 8})
    node.timer_callback()
    assert node.battery_pub.messages[-1].power_supply_status == BatteryState.POWER_SUPPLY_STATUS_FULL


@pytest.mark.parametrize('params,match', [(dict(low_soc_alert=50), 'low_soc_alert'),
                                          (dict(rate_smoothing=0.0), 'rate_smoothing')])
def test_bad_params(make, params, match):
    with pytest.raises(ValueError, match=match):
        make(**params)


def test_wrong_chip(make):
    from xpi_commons.hardware import HardwareUnavailableError
    with pytest.raises(HardwareUnavailableError):
        make(bus=Bus({m.REG_VERSION: 0xFFFF}))


def test_mock(ros):
    ros.OVERRIDES.update(mock_hardware=True, low_soc_alert=32)
    node = mod.MAX17048Node()
    node.timer_callback()
    assert node.battery_pub.messages[-1].percentage == pytest.approx(0.6, abs=0.01)
    assert node.empty_pub.messages[-1].data == pytest.approx(0.6 * 3600 / 0.12, rel=0.05)
