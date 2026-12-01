"""VL53L1X: distance modes, timing budget, region of interest, range status."""
import math
import sys
import types

import pytest

from xpi_sensors import vl53l1x_node as mod


def test_roi_corners():
    assert mod.roi_corners(16, 16, 8, 8) == (0, 15, 15, 0)
    assert mod.roi_corners(4, 4, 8, 8) == (6, 9, 9, 6)          # Pimoroni's "center" example
    assert mod.roi_corners(4, 4, 8, 14) == (6, 15, 9, 12)       # "top"
    assert mod.roi_corners(8, 8, 0, 0) == (0, 7, 7, 0)          # shifted onto the array
    with pytest.raises(ValueError, match='4..16'):
        mod.roi_corners(2, 16, 8, 8)


def test_field_of_view():
    assert math.degrees(mod.field_of_view(16, 16)) == pytest.approx(27.0)
    assert math.degrees(mod.field_of_view(4, 4)) == pytest.approx(15.0)
    assert math.degrees(mod.field_of_view(8, 8)) == pytest.approx(20.0)


class FakeTof:
    instances = []

    def __init__(self, i2c_bus, i2c_address):
        self.calls, self.mm, self.status = [('init', i2c_bus, i2c_address)], 1234, 0
        FakeTof.instances.append(self)

    def __getattr__(self, name):
        if name.startswith(('open', 'set_', 'start_', 'stop_', 'close')):
            return lambda *a: self.calls.append((name,) + a)
        raise AttributeError(name)

    def get_distance(self):
        return self.mm

    def get_range_status(self):
        return self.status


class Roi:
    def __init__(self, *a):
        self.corners = a


@pytest.fixture
def make(ros, monkeypatch):
    lib = types.SimpleNamespace(VL53L1X=FakeTof, VL53L1xUserRoi=Roi)
    monkeypatch.setitem(sys.modules, 'VL53L1X', lib)
    FakeTof.instances.clear()

    def factory(**params):
        ros.OVERRIDES.update(params)
        node = mod.VL53L1XNode()
        return node, FakeTof.instances[-1] if FakeTof.instances else None
    return factory


def test_configuration_sequence(make):
    node, tof = make(distance_mode='short', timing_budget_ms=20, publish_rate=20.0,
                     roi_width=4, roi_height=4)
    names = [c[0] for c in tof.calls]
    assert names == ['init', 'open', 'set_distance_mode', 'set_timing', 'set_user_roi', 'start_ranging']
    calls = {c[0]: c[1:] for c in tof.calls}
    assert calls['set_distance_mode'] == (1,)
    assert calls['set_timing'] == (20000, 50)                  # budget us, period ms
    assert calls['set_user_roi'][0].corners == (6, 9, 9, 6)
    assert calls['start_ranging'] == (0,)                      # keep the settings
    node.timer_callback()
    m = node.range_pub.messages[-1]
    assert m.range == pytest.approx(1.234) and m.max_range == 1.3
    assert math.degrees(m.field_of_view) == pytest.approx(15.0)


def test_period_covers_the_budget(make, ros):
    node, tof = make(timing_budget_ms=200, publish_rate=10.0)
    assert dict((c[0], c[1:]) for c in tof.calls)['set_timing'] == (200000, 204)
    assert any('at most 4.9 Hz' in r['msg'] for r in ros.LOG)


def test_range_status(make):
    node, tof = make()
    tof.status, tof.mm = 2, -1                                 # signal fail: no target
    node.timer_callback()
    assert node.range_pub.messages[-1].range == math.inf
    tof.status, tof.mm = 7, 300                                # wrap-around: dropped
    node.timer_callback()
    assert len(node.range_pub.messages) == 1
    tof.status, tof.mm = 3, 35                                 # min range clipped: valid
    node.timer_callback()
    assert node.range_pub.messages[-1].range == pytest.approx(0.035)


@pytest.mark.parametrize('params,match', [(dict(distance_mode='far'), 'distance_mode'),
                                          (dict(distance_mode='long', timing_budget_ms=20), '33..1000'),
                                          (dict(roi_width=3), '4..16')])
def test_bad_params(make, params, match):
    with pytest.raises(ValueError, match=match):
        make(**params)


def test_no_library(ros, monkeypatch):
    from xpi_commons.hardware import HardwareUnavailableError
    monkeypatch.setitem(sys.modules, 'VL53L1X', None)
    with pytest.raises(HardwareUnavailableError):
        mod.VL53L1XNode()


def test_mock(ros):
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.VL53L1XNode()
    node.timer_callback()
    assert 0.5 <= node.range_pub.messages[-1].range <= 1.5
