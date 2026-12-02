"""MLX90640 thermal camera: emissivity per frame, orientation, outputs, errors."""
import sys
import threading
import time
import types

import pytest

from xpi_sensors import thermal_mlx90640_node as mod


def test_orient():
    px = list(range(32 * 24))
    assert mod.orient(px, False, False) == px
    h = mod.orient(px, True, False)
    assert h[0] == 31 and h[32] == 63
    v = mod.orient(px, False, True)
    assert v[0] == 23 * 32 and v[-1] == 31
    assert mod.orient(mod.orient(px, True, True), True, True) == px


class FakeLib:
    """The bits of adafruit_mlx90640 the node uses."""

    def __init__(self):
        self.calls = []
        self.fail = 0
        lib = self

        class MLX90640:
            def __init__(self, i2c, address):
                lib.calls.append(('init', address))
                self._refresh = None

            @property
            def refresh_rate(self):
                return self._refresh

            @refresh_rate.setter
            def refresh_rate(self, v):
                lib.calls.append(('refresh', v))

            def _GetFrameData(self, frame):         # noqa: N802
                if lib.fail:
                    lib.fail -= 1
                    raise RuntimeError('Too many retries')
                frame[833] = len(lib.calls) % 2

            def _GetTa(self, frame):                # noqa: N802
                return 30.0

            def _CalculateTo(self, frame, emissivity, tr, out):  # noqa: N802
                lib.calls.append(('calc', emissivity, tr))
                for i in range(len(out)):
                    out[i] = 20.0 + (i == 100) * 15.0
        self.MLX90640 = MLX90640


@pytest.fixture
def make(ros, monkeypatch):
    lib = FakeLib()
    monkeypatch.setitem(sys.modules, 'adafruit_mlx90640', lib)
    monkeypatch.setitem(sys.modules, 'xpi_commons.i2c_helper',
                        types.SimpleNamespace(blinka_i2c=lambda bus: object()))
    nodes = []

    def factory(fail=0, **params):
        lib.fail = fail
        ros.OVERRIDES.update(params)
        n = mod.ThermalMLX90640Node()
        nodes.append(n)
        return n, lib
    yield factory
    for n in nodes:
        n.destroy_node()


def wait_frame(node, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        node.timer_callback()
        if node.out.image_pub.messages:
            return node.out.image_pub.messages[-1]
        time.sleep(0.01)
    raise AssertionError('no frame')


def test_frame_with_emissivity(make):
    node, lib = make(emissivity=0.98, refresh_rate=2.0)
    assert ('init', 0x33) in lib.calls and ('refresh', 2) in lib.calls
    img = wait_frame(node)
    assert (img.width, img.height, img.encoding, img.step) == (32, 24, '32FC1', 128)
    calc = [c for c in lib.calls if c[0] == 'calc']
    assert calc[0] == ('calc', 0.98, 22.0)               # Ta - 8 degC open-air shift
    hot = node.out.hot_pub.messages[-1].point
    assert (hot.x, hot.y, hot.z) == (100 % 32, 100 // 32, 35.0)
    assert node.out.min_pub.messages[-1].temperature == 20.0


def test_flip_moves_hotspot(make):
    node, _ = make(flip_horizontal=True)
    wait_frame(node)
    assert node.out.hot_pub.messages[-1].point.x == 31 - 100 % 32


def test_read_errors_are_reported(make, ros):
    node, lib = make(fail=1)
    wait_frame(node, timeout=3.0)
    assert any('read failed' in r['msg'] for r in ros.LOG)


@pytest.mark.parametrize('params,match', [(dict(refresh_rate=3.0), 'refresh_rate'),
                                          (dict(emissivity=1.5), 'emissivity')])
def test_bad_params(make, params, match):
    with pytest.raises(ValueError, match=match):
        make(**params)


def test_no_library(ros, monkeypatch):
    from xpi_commons.hardware import HardwareUnavailableError
    monkeypatch.setitem(sys.modules, 'adafruit_mlx90640', None)
    with pytest.raises(HardwareUnavailableError):
        mod.ThermalMLX90640Node()


def test_mock(ros):
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.ThermalMLX90640Node()
    try:
        img = wait_frame(node)
        assert img.width == 32 and 30 < node.out.max_pub.messages[-1].temperature < 35
    finally:
        node.destroy_node()
    assert not any(t.name != 'MainThread' and t.is_alive() and t is node.reader
                   for t in threading.enumerate())
