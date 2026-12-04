"""Effects that drew the wrong thing (LED review): each fix pinned down."""
import random

import pytest
from rclpy.parameter import Parameter

from xpi_actuators.lib.led_effects import LedEffects
from xpi_actuators.lib.led_effects.indication import MORSE_UNIT, morse_timeline


def lit(fx):
    return [i for i, p in enumerate(fx.pixels) if p != (0, 0, 0)]


# ----------------------------------------------------------------------------- rhythmic_alternating
def test_rhythmic_alternating_lights_every_second_led_and_swaps_on_the_beat():
    fx = LedEffects(10)
    fx.t = 0.1                                   # beat 0
    fx.effect_rhythmic_alternating(color=(255, 255, 0))
    assert lit(fx) == [0, 2, 4, 6, 8]
    fx.t = 0.6                                   # beat 1 (120 BPM)
    fx.effect_rhythmic_alternating(color=(255, 255, 0))
    assert lit(fx) == [1, 3, 5, 7, 9]


# ----------------------------------------------------------------------------- Morse
def flashes(effect, seconds):
    """(on, duration in units) runs over `seconds` of animation time."""
    fx = LedEffects(1)
    runs, state, length = [], None, 0
    step = MORSE_UNIT / 10
    for k in range(int(seconds / step)):
        fx.t = k * step + step / 2
        getattr(fx, 'effect_' + effect)(color=(255, 0, 0))
        on = fx.pixels[0] != (0, 0, 0)
        if on == state:
            length += 1
        else:
            if state is not None:
                runs.append((state, round(length / 10)))
            state, length = on, 1
    runs.append((state, round(length / 10)))
    return runs


def test_sos_is_three_short_three_long_three_short():
    runs = flashes('sos', 34 * MORSE_UNIT)       # one full cycle
    on = [u for state, u in runs if state]
    assert on == [1, 1, 1, 3, 3, 3, 1, 1, 1]     # the second S was cut to one dot before
    assert runs[-1] == (False, 7)                # word gap before it repeats


def test_morse_code_dashes_are_longer_than_dots():
    on = [u for state, u in flashes('morse_code', sum(u for _, u in morse_timeline('XPI')) * MORSE_UNIT) if state]
    assert on == [3, 1, 1, 3, 1, 3, 3, 1, 1, 1]  # X -..-  P .--.  I ..


def test_morse_timeline_gaps():
    tl = morse_timeline('SOS')
    assert sum(u for _, u in tl) == 34
    assert tl[5] == (False, 3)                   # between S and O


# ----------------------------------------------------------------------------- heartbeat
def test_heartbeat_keeps_its_shape_in_any_colour():
    fx = LedEffects(30)
    fx.effect_heartbeat(color=(0, 0, 200), speed=1.0)
    colours = sorted(set(fx.pixels) - {(0, 0, 0)})
    assert colours == [(0, 0, 40), (0, 0, 100), (0, 0, 200)]   # P / T, the dip, the peak
    assert sum(1 for p in fx.pixels if p != (0, 0, 0)) == 4


# ----------------------------------------------------------------------------- fade_to_black
def test_fade_to_black_keeps_dim_colours_and_still_reaches_black():
    fx = LedEffects(3)
    fx.pixels = [(8, 8, 8), (200, 0, 3), (1, 0, 0)]
    fx.fade_to_black(10)
    assert fx.pixels[0] == (7, 7, 7)             # was cut to black at once
    assert fx.pixels[1] == (192, 0, 2)
    assert fx.pixels[2] == (0, 0, 0)
    for _ in range(300):
        fx.fade_to_black(1)
    assert fx.pixels == [(0, 0, 0)] * 3          # at least 1 per call: always ends black
    fx.pixels = [(100, 100, 100)] * 3
    fx.fade_to_black(0)
    assert fx.pixels[0] == (100, 100, 100)
    fx.fade_to_black(999)
    assert fx.pixels[0] == (0, 0, 0)


# ----------------------------------------------------------------------------- matrix rain
def test_matrix_drops_run_along_the_strip():
    random.seed(4)
    fx = LedEffects(60)
    heads = []
    for k in range(120):
        fx.update('matrix', (0, 0, 0), 1.0, now=k / 30)
        heads.append([i for i, p in enumerate(fx.pixels) if p == (170, 255, 170)])
    assert max(max(h, default=0) for h in heads) > 30          # drops get far down the strip
    # a head one tick later is one LED further (or the same, for the slow drops)
    moved = sum(1 for a, b in zip(heads, heads[1:]) for i in a if i + 1 in b)
    assert moved > 20
    tail = [p for p in fx.pixels if p not in ((0, 0, 0), (170, 255, 170))]
    assert tail and all(g >= r and g >= b for r, g, b in tail)  # green tail behind the heads


def test_matrix_drops_are_cleared_with_the_effect():
    fx = LedEffects(20)
    random.seed(1)
    for k in range(30):
        fx.update('matrix', (0, 0, 0), 1.0, now=k / 30)
    fx.reset_state()
    assert not getattr(fx, '_drops', [])


# ----------------------------------------------------------------------------- fire_2012
def _fire_light(cooling, sparking, frames=200):
    random.seed(7)
    fx = LedEffects(40)
    fx.fire_cooling, fx.fire_sparking = cooling, sparking
    total = 0
    for k in range(frames):
        fx.update('fire_2012', (0, 0, 0), 1.0, now=k / 30)
        total += sum(sum(p) for p in fx.pixels)
    return total


def test_fire_2012_cooling_and_sparking_change_the_flames():
    normal = _fire_light(55, 120)
    assert _fire_light(150, 120) < normal        # cools faster: shorter flames
    assert _fire_light(55, 30) < normal          # fewer sparks
    assert _fire_light(55, 0) == 0               # no sparks, no fire


def test_fire_variants_keep_their_own_settings():
    fx = LedEffects(30)
    fx.fire_cooling = 255
    random.seed(2)
    for k in range(60):
        fx.update('fireplace', (0, 0, 0), 1.0, now=k / 30)
    assert any(p != (0, 0, 0) for p in fx.pixels)


def _make(ros, **params):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update({'led_count': 8, 'mock_hardware': True, 'beat_topic': '', **params})
    return WS2812DriverNode()


def test_driver_fire_parameters(ros):
    node = _make(ros, fire_cooling=80, fire_sparking=60)
    assert (node.effects_lib.fire_cooling, node.effects_lib.fire_sparking) == (80, 60)
    r = node.set_parameters([Parameter('fire_cooling', Parameter.Type.INTEGER, 100)])
    assert r[0].successful and node.effects_lib.fire_cooling == 100
    r = node.set_parameters([Parameter('fire_sparking', Parameter.Type.INTEGER, 300)])
    assert not r[0].successful and node.effects_lib.fire_sparking == 60


@pytest.mark.parametrize('params', [{'fire_cooling': -1}, {'fire_sparking': 256}])
def test_driver_fire_parameters_checked_at_start(ros, params):
    with pytest.raises(ValueError, match='fire_'):
        _make(ros, **params)
