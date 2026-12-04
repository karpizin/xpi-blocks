"""LED effects and the WS2812 driver with bad input: one message must not kill the strip.

Before: NaN on ~/set_speed made 78 of the 118 effects raise on every frame (the driver's timer
died with them), NaN on ~/set_color raised in the callback, a negative speed crashed fire and
blue_fire (random.randint with a negative range), and a huge speed froze meteor_rain.
"""
import math
import time

import pytest
from std_msgs.msg import ColorRGBA, Float32

from xpi_actuators.lib.led_effects import MAX_SPEED, LedEffects

EFFECTS = LedEffects.effect_names()
BAD_SPEEDS = [math.nan, math.inf, -math.inf, -5.0, -0.5, 0.0, 1e9, -1e9]


def _valid(pixels, n):
    assert len(pixels) == n
    for p in pixels:
        assert len(p) == 3 and all(isinstance(c, int) and 0 <= c <= 255 for c in p), p


@pytest.mark.parametrize('n', [1, 30])
@pytest.mark.parametrize('name', EFFECTS)
def test_every_effect_survives_bad_speeds(name, n):
    for speed in BAD_SPEEDS:
        fx = LedEffects(n)
        t = time.perf_counter()
        for _ in range(5):
            pixels = fx.update(name, (255, 128, 0), speed)
        _valid(pixels, n)
        assert time.perf_counter() - t < 0.5, f'{name} at speed {speed}: too slow'


@pytest.mark.parametrize('name', EFFECTS)
def test_every_effect_survives_bad_colours(name):
    for color in [(math.nan, 0, 0), (math.inf, -math.inf, 3), (-40, 300, 255.7), ('x', None, 1)]:
        fx = LedEffects(12)
        for _ in range(3):
            pixels = fx.update(name, color, 1.0)
        _valid(pixels, 12)


def test_nan_speed_means_still_not_crash():
    fx = LedEffects(20)
    fx.update('comet', (255, 255, 255), math.nan)
    assert fx.step == 0


def test_speed_is_clamped():
    fx = LedEffects(10)
    fx.update('breathe', (255, 0, 0), 1e12, now=0.0)
    fx.update('breathe', (255, 0, 0), 1e12, now=0.1)
    assert fx.t == pytest.approx(0.1 * MAX_SPEED)


def test_fire_runs_backwards_speed_as_its_magnitude():
    import random
    random.seed(1)
    fx = LedEffects(30)
    for k in range(30):
        fx.update('fire', (0, 0, 0), -2.0, now=k / 30)
    assert any(p != (0, 0, 0) for p in fx.pixels)


# ----------------------------------------------------------------------------- driver node
def _make(ros, **params):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update({'led_count': 8, 'mock_hardware': True, **params})
    return WS2812DriverNode()


def test_bad_speed_message_is_ignored(ros):
    node = _make(ros, initial_effect='comet', initial_speed=2.0)
    for bad in (math.nan, math.inf, -math.inf):
        node.cb_set_speed(Float32(data=bad))
        assert node.effect_speed == 2.0
        node.update_loop()                       # the timer keeps running
    assert any('ignored' in r['msg'] for r in ros.LOG)
    node.cb_set_speed(Float32(data=-3.0))        # negative: allowed (some effects run backwards)
    assert node.effect_speed == -3.0
    node.cb_set_speed(Float32(data=1e9))
    assert node.effect_speed == MAX_SPEED
    node.update_loop()


def test_bad_colour_message_is_ignored(ros):
    node = _make(ros, initial_effect='solid', initial_color=[0, 0, 255], gamma=1.0)
    node.cb_set_color(ColorRGBA(r=math.nan, g=0.0, b=0.0, a=1.0))
    assert node.current_color == (0, 0, 255)
    node.update_loop()
    assert node.strip.frame[0] == (0, 0, 255)
    node.cb_set_color(ColorRGBA(r=2.0, g=-1.0, b=0.5, a=1.0))   # out of range: clamped
    assert node.current_color == (255, 0, 128)
    node.update_loop()
    assert node.strip.frame[0] == (255, 0, 128)


@pytest.mark.parametrize('params, match', [
    ({'initial_speed': math.nan}, 'initial_speed'),
    ({'initial_color': [255, 0]}, 'initial_color'),
    ({'initial_color': [255, 0, 300]}, 'initial_color'),
])
def test_bad_initial_values_are_config_errors(ros, params, match):
    with pytest.raises(ValueError, match=match):
        _make(ros, **params)
