"""clamp_finite and the nodes that feed it to hardware: NaN / inf never reach an output."""
import math
import importlib
import sys
import types

import pytest
from std_msgs.msg import Float32

from xpi_commons.numeric import clamp_finite, finite_or_none
from xpi_commons.actuator import started  # noqa: E402

NAN, INF = float('nan'), float('inf')


def sub(node, topic):
    return next(s for s in node.subscriptions_ if s.topic == topic)


# --- helper -----------------------------------------------------------------------------------

@pytest.mark.parametrize('value,expected', [
    (0.5, 0.5), (-3, 0.0), (7, 1.0), (0, 0.0), (1, 1.0), ('0.25', 0.25), (True, 1.0),
])
def test_clamp_finite_clamps(value, expected):
    assert clamp_finite(value, 0.0, 1.0) == expected


@pytest.mark.parametrize('value', [NAN, INF, -INF, None, 'abc', [1], 10 ** 400])
def test_clamp_finite_bad_values_give_default(value):
    assert clamp_finite(value, 0.0, 1.0) is None
    assert clamp_finite(value, -1.0, 1.0, default=-1.0) == -1.0


def test_naive_clamp_is_unsafe_and_helper_is_not():
    # the pattern this helper replaces: NaN came out as full scale
    assert max(0.0, min(1.0, NAN)) == 1.0
    assert math.isnan(max(min(NAN, 1.0), -1.0))
    assert clamp_finite(NAN, 0.0, 1.0, default=0.0) == 0.0


def test_clamp_finite_rejects_inverted_range():
    with pytest.raises(ValueError):
        clamp_finite(0.5, 1.0, 0.0)


def test_finite_or_none():
    assert finite_or_none(2) == 2.0 and finite_or_none(NAN) is None and finite_or_none('x') is None


# --- MCP4725 ----------------------------------------------------------------------------------

@pytest.fixture
def dac(ros):
    from xpi_actuators.mcp4725_node import MCP4725Node
    ros.OVERRIDES.update(mock_hardware=True, vcc=5.0)
    return MCP4725Node()


@pytest.mark.parametrize('topic', ['~/cmd_normalized', '~/cmd_voltage'])
def test_mcp4725_non_finite_keeps_last_output(ros, dac, topic):
    good = 0.5 if topic == '~/cmd_normalized' else 2.5
    sub(dac, topic).callback(Float32(data=good))
    assert dac.dac.raw_value == 2047
    for bad in (NAN, INF, -INF):
        sub(dac, topic).callback(Float32(data=bad))
        assert dac.dac.raw_value == 2047
    assert any('non-finite' in r['msg'] for r in ros.LOG if r['level'] == 'warn')


def test_mcp4725_clamps(dac):
    sub(dac, '~/cmd_normalized').callback(Float32(data=3.0))
    assert dac.dac.raw_value == 4095
    sub(dac, '~/cmd_voltage').callback(Float32(data=-1.0))
    assert dac.dac.raw_value == 0


# --- HT16K33 bargraph -------------------------------------------------------------------------

def test_ht16k33_level_non_finite_ignored(ros):
    from xpi_actuators.ht16k33_node import HT16K33Node
    ros.OVERRIDES.update(mock_hardware=True, device='bargraph24')
    node = HT16K33Node()
    sub(node, '~/set_level').callback(Float32(data=0.5))
    before = list(node.device.bars)
    sub(node, '~/set_level').callback(Float32(data=NAN))
    assert list(node.device.bars) == before
    assert any('non-finite' in r['msg'] for r in ros.LOG if r['level'] == 'warn')


# --- ESC --------------------------------------------------------------------------------------

class _FakeServo:
    def __init__(self, pin, initial_value=0.0, **_kw):
        self.value = initial_value
        self.closed = False

    def close(self):
        self.closed = True


@pytest.fixture
def esc(ros, monkeypatch):
    monkeypatch.setitem(sys.modules, 'gpiozero', types.SimpleNamespace(Servo=_FakeServo))
    monkeypatch.delitem(sys.modules, 'xpi_actuators.esc_driver_node', raising=False)
    # import_module, not 'from xpi_actuators import ...': that returns the module another test
    # left as an attribute of the package, bound to the real gpiozero
    mod = importlib.import_module('xpi_actuators.esc_driver_node')

    def make(**params):
        ros.OVERRIDES.update(**params)
        return mod, started(mod.ESCDriverNode())
    return make


def test_esc_non_finite_stops(esc):
    _, node = esc(stop_value=0.0)
    cb = sub(node, '~/cmd').callback
    cb(Float32(data=0.6))
    assert node.esc.value == pytest.approx(0.6)
    cb(Float32(data=NAN))
    assert node.esc.value == 0.0
    cb(Float32(data=0.4))
    cb(Float32(data=INF))
    assert node.esc.value == 0.0


def test_esc_clamps(esc):
    _, node = esc()
    sub(node, '~/cmd').callback(Float32(data=5.0))
    assert node.esc.value == 1.0


def test_esc_watchdog_uses_monotonic_clock(esc, monkeypatch):
    mod, node = esc(stop_value=-1.0, timeout=0.5)
    clock = {'mono': 100.0}
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock['mono'])
    # a wall-clock jump back by an hour must not matter
    monkeypatch.setattr(mod.time, 'time', lambda: -3600.0)
    sub(node, '~/cmd').callback(Float32(data=0.7))
    clock['mono'] += 0.3
    node.safety_loop()
    assert node.esc.value == pytest.approx(0.7)
    clock['mono'] += 0.3
    node.safety_loop()
    assert node.esc.value == -1.0


def test_esc_nan_does_not_feed_watchdog(esc, monkeypatch):
    mod, node = esc(stop_value=-1.0, timeout=0.5)
    clock = {'mono': 10.0}
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock['mono'])
    sub(node, '~/cmd').callback(Float32(data=0.5))
    assert node.last_cmd_time == 10.0
    clock['mono'] = 10.4
    sub(node, '~/cmd').callback(Float32(data=NAN))
    assert node.last_cmd_time == 10.0


@pytest.mark.parametrize('params,match', [
    (dict(stop_value=2.0), 'stop_value'), (dict(stop_value=NAN), 'stop_value'),
    (dict(timeout=0.0), 'timeout'), (dict(timeout=-1.0), 'timeout'),
])
def test_esc_bad_parameters(esc, params, match):
    with pytest.raises(ValueError, match=match):
        esc(**params)
