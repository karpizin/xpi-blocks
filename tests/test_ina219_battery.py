"""INA219 battery monitor: coulomb counting, energy, state of charge, BatteryState."""
import math

import pytest

from xpi_sensors import battery as bat


def test_soc_from_voltage():
    assert bat.soc_from_voltage(4.20, 'lipo') == 1.0
    assert bat.soc_from_voltage(3.84, 'lipo') == pytest.approx(0.5)
    assert bat.soc_from_voltage(3.0, 'lipo') == 0.0
    assert bat.soc_from_voltage(3.27, 'lifepo4') == pytest.approx(0.5)
    assert bat.soc_from_voltage(12.10 / 6, 'lead_acid') == pytest.approx(0.5, abs=0.01)


@pytest.mark.parametrize('v,chem,n', [(12.4, 'lipo', 3), (16.8, 'lipo', 4), (8.0, 'lipo', 2),
                                      (13.2, 'lifepo4', 4), (7.2, 'nimh', 5), (12.6, 'lead_acid', 6)])
def test_count_cells(v, chem, n):
    assert bat.count_cells(v, chem) == n


def test_coulomb_counting_and_energy():
    b = bat.BatteryEstimator('lipo', cells=3, capacity_ah=2.0, initial_soc=1.0)
    for k in range(3601):                    # one hour at -1 A, 11.1 V, 1 Hz
        b.update(float(k), 11.1, -1.0)
    assert b.charge_ah == pytest.approx(1.0, rel=1e-6)
    assert b.energy_wh == pytest.approx(11.1, rel=1e-6)
    assert b.soc == pytest.approx(0.5, rel=1e-6)
    assert b.remaining_ah() == pytest.approx(1.0, rel=1e-6)


def test_gaps_are_not_integrated():
    b = bat.BatteryEstimator('lipo', cells=1, capacity_ah=1.0, initial_soc=1.0)
    b.update(0.0, 3.8, -1.0)
    b.update(100.0, 3.8, -1.0)               # the node stalled for 100 s
    assert b.charge_ah == 0.0


def test_initial_soc_from_voltage_and_auto_cells():
    b = bat.BatteryEstimator('lipo', capacity_ah=5.0)
    b.update(0.0, 3 * 3.84, 0.0)
    assert b.cells == 3 and b.soc == pytest.approx(0.5)


def test_full_after_charge_taper():
    b = bat.BatteryEstimator('lipo', cells=2, capacity_ah=2.0, initial_soc=0.8)
    b.update(0.0, 8.30, 1.0)                 # charging
    assert b.soc < 1.0
    b.update(1.0, 8.40, 0.05)                # CV phase, current below C/20
    assert b.soc == 1.0


def test_voltage_only_is_smoothed():
    b = bat.BatteryEstimator('lipo', cells=1)
    b.update(0.0, 3.84, 0.0)
    b.update(0.1, 3.69, -3.0)                # sag under a load step
    assert 0.45 < b.soc < 0.5 and math.isnan(b.remaining_ah())


def test_bad_params():
    with pytest.raises(ValueError):
        bat.BatteryEstimator('alkaline')
    with pytest.raises(ValueError):
        bat.BatteryEstimator('lipo', capacity_ah=-1.0)


@pytest.fixture
def node(ros):
    from xpi_sensors.ina219_node import INA219Node

    def make(**params):
        ros.OVERRIDES.update(mock_hardware=True, **params)
        return INA219Node()
    return make


def test_node_battery_state(node):
    from sensor_msgs.msg import BatteryState
    n = node(capacity_ah=2.2, cell_count=3)
    n.timer_callback()
    n.timer_callback()
    m = n.battery_pub.messages[-1]
    assert m.current < 0 and m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
    assert m.power_supply_technology == BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
    assert 0.0 < m.percentage < 1.0 and m.capacity == pytest.approx(2.2)
    assert m.charge == pytest.approx(m.percentage * 2.2)
    assert len(m.cell_voltage) == 3 and m.location == 'main_battery'
    assert n.power_pub.messages[-1].data == pytest.approx(m.voltage * -m.current, rel=1e-3)
    assert n.energy_pub.messages[-1].data > 0 and n.charge_pub.messages[-1].data > 0


def test_node_services(node):
    from std_srvs.srv import Trigger
    n = node(capacity_ah=2.0, cell_count=3)
    n.timer_callback()
    n.timer_callback()
    srv = {s.srv_name: s for s in n.services_}
    assert srv['~/set_full'].callback(Trigger.Request(), Trigger.Response()).success
    assert n.battery.soc == 1.0
    srv['~/reset_energy'].callback(Trigger.Request(), Trigger.Response())
    assert n.battery.energy_wh == 0.0 and n.battery.charge_ah == 0.0
    n2 = node(capacity_ah=0.0)
    srv2 = {s.srv_name: s for s in n2.services_}
    assert not srv2['~/set_full'].callback(Trigger.Request(), Trigger.Response()).success


def test_node_invert_and_chemistry(node):
    from sensor_msgs.msg import BatteryState
    n = node(invert_current=True, chemistry='lifepo4')
    n.timer_callback()
    m = n.battery_pub.messages[-1]
    assert m.current > 0 and m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING
    assert m.power_supply_technology == BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
    assert math.isnan(m.capacity)
    with pytest.raises(ValueError, match='chemistry'):
        node(chemistry='alkaline')


def test_node_no_hardware(ros):
    from xpi_commons.hardware import HardwareUnavailableError
    from xpi_sensors.ina219_node import INA219Node
    with pytest.raises(HardwareUnavailableError):
        INA219Node()
