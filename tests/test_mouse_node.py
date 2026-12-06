"""mouse_node: evdev mouse events to sensor_msgs/Joy (velocity and position modes)."""
import threading
import types

import pytest

pytest.importorskip('evdev')
from evdev import ecodes  # noqa: E402

from xpi_commons.hardware import HardwareUnavailableError  # noqa: E402


def ev(type_, code, value):
    return types.SimpleNamespace(type=type_, code=code, value=value)


class FakeMouse:
    def __init__(self, name='Logitech USB Optical Mouse', path='/dev/input/event3', events=(), error=None):
        self.name, self.path, self.events, self.error = name, path, list(events), error
        self.done = threading.Event()

    def read_loop(self):
        try:
            yield from self.events
            if self.error:
                raise self.error
        finally:
            self.done.set()


@pytest.fixture
def mouse(ros, monkeypatch):
    from xpi_inputs import mouse_node as mod

    def make(devices=None, **params):
        devices = devices if devices is not None else [FakeMouse()]
        by_path = {d.path: d for d in devices}

        def input_device(path):
            if path not in by_path:
                raise FileNotFoundError(path)
            return by_path[path]
        monkeypatch.setattr(mod, 'InputDevice', input_device)
        monkeypatch.setattr(mod, 'list_devices', lambda: list(by_path))
        ros.OVERRIDES.update(params)
        node = mod.MouseNode()
        for d in devices:
            if d is node.device:
                assert d.done.wait(2)
        return node
    return make


def joy(node):
    node.update_and_publish()
    return node.pub_joy.messages[-1]


def test_finds_the_mouse_by_name(mouse):
    kb = FakeMouse(name='AT Translated Keyboard', path='/dev/input/event0')
    m = FakeMouse(path='/dev/input/event5')
    node = mouse([kb, m])
    assert node.device is m


def test_device_path_wins(mouse):
    a, b = FakeMouse(path='/dev/input/event1'), FakeMouse(path='/dev/input/event2')
    node = mouse([a, b], device_path='/dev/input/event2')
    assert node.device is b


@pytest.mark.parametrize('params', [dict(device_name='Trackball'), dict(device_path='/dev/input/event9')])
def test_no_device_stops_the_node(mouse, ros, params):
    with pytest.raises(HardwareUnavailableError, match='no input device'):
        mouse(**params)
    assert any(r['level'] == 'fatal' for r in ros.LOG)


@pytest.mark.parametrize('params,match', [(dict(mode='absolute'), 'mode'), (dict(poll_rate=0.0), 'poll_rate'),
                                          (dict(decay=1.5), 'decay')])
def test_bad_params(mouse, params, match):
    with pytest.raises(ValueError, match=match):
        mouse(**params)


def test_velocity_mode_decays_to_zero(mouse):
    m = FakeMouse(events=[ev(ecodes.EV_REL, ecodes.REL_X, 100), ev(ecodes.EV_REL, ecodes.REL_Y, 40),
                          ev(ecodes.EV_REL, ecodes.REL_WHEEL, -1)])
    node = mouse([m], sensitivity=0.01, decay=0.5)
    first = joy(node)
    assert list(first.axes) == pytest.approx([1.0, -0.4, -1.0, 0.0])    # Y up = positive
    second = joy(node)
    assert list(second.axes) == pytest.approx([0.5, -0.2, 0.0, 0.0])   # wheel is momentary
    for _ in range(20):
        last = joy(node)
    assert list(last.axes) == [0.0, 0.0, 0.0, 0.0]
    assert node.rel_x == 0 and node.rel_y == 0


def test_position_mode_accumulates_and_clamps(mouse):
    m = FakeMouse(events=[ev(ecodes.EV_REL, ecodes.REL_X, 50), ev(ecodes.EV_REL, ecodes.REL_Y, -500)])
    node = mouse([m], mode='position', sensitivity=0.01)
    assert list(joy(node).axes)[:2] == pytest.approx([0.5, 1.0])         # Y clamped at 1
    assert list(joy(node).axes)[:2] == pytest.approx([0.5, 1.0])         # deltas consumed once
    node.rel_x = -400
    assert list(joy(node).axes)[0] == pytest.approx(-1.0)


def test_buttons(mouse):
    keys = [ecodes.BTN_LEFT, ecodes.BTN_RIGHT, ecodes.BTN_MIDDLE, ecodes.BTN_SIDE, ecodes.BTN_EXTRA]
    events = [ev(ecodes.EV_KEY, k, 1) for k in keys] + [ev(ecodes.EV_KEY, ecodes.BTN_RIGHT, 0),
                                                       ev(ecodes.EV_KEY, ecodes.BTN_SIDE, 2)]  # 2 = repeat
    node = mouse([FakeMouse(events=events)])
    assert list(joy(node).buttons) == [1, 0, 1, 1, 1]


def test_read_error_is_logged(mouse, ros):
    node = mouse([FakeMouse(error=OSError(19, 'No such device'))])
    assert node.device.done.is_set()
    assert any('Device read error' in r['msg'] and r['level'] == 'error' for r in ros.LOG)
