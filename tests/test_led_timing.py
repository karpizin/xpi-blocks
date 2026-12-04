"""LED effects on an animation clock: pace independent of the frame rate, speed as a multiplier,
and the driver's output stage (brightness, gamma, cross-fade, level)."""
import math
import random
import time

import pytest
from std_msgs.msg import Float32, String

from xpi_actuators.lib.led_effects import (MAX_TICKS_PER_FRAME, TICK_HZ, TIME_EFFECTS,
                                           LedEffects)

COLOR = (200, 100, 50)


def run(name, seconds, fps, speed=1.0, n=60, fx=None):
    fx = fx or LedEffects(n)
    frames = int(round(seconds * fps))
    for k in range(frames + 1):
        fx.update(name, COLOR, speed, now=k / fps)
    return fx


def head(fx):
    return max(range(fx.num_pixels), key=lambda i: sum(fx.pixels[i]))


# ----------------------------------------------------------------------------- pace
@pytest.mark.parametrize('fps', [15, 30, 60, 100])
def test_moving_effect_pace_does_not_depend_on_the_frame_rate(fps):
    """comet: one pixel per tick at speed 1 -> 30 pixels per second, whatever update_rate."""
    fx = run('comet', 1.0, fps, n=100)
    assert head(fx) in (29, 30, 31)


@pytest.mark.parametrize('fps', [20, 60])
def test_time_effect_follows_the_clock(fps):
    a = run('breathe', 2.5, fps)
    b = run('breathe', 2.5, 30)
    assert a.t == pytest.approx(2.5)
    assert a.pixels == b.pixels


def test_speed_is_a_multiplier():
    assert head(run('comet', 1.0, 30, speed=2.0, n=100)) == head(run('comet', 2.0, 30, speed=1.0, n=100))
    assert run('breathe', 1.0, 30, speed=0.5).t == pytest.approx(0.5)


def test_speed_zero_freezes_but_draws_the_first_frame():
    fx = run('comet', 1.0, 30, speed=0.0)
    assert any(p != (0, 0, 0) for p in fx.pixels)
    assert fx.step == 0
    assert run('solid', 1.0, 30, speed=0.0).pixels[0] == COLOR


def test_negative_speed_runs_backwards():
    fx = LedEffects(100)
    run('comet', 1.0, 30, speed=1.0, fx=fx)
    forward = head(fx)
    for k in range(31, 46):                      # half a second backwards
        fx.update('comet', COLOR, -1.0, now=k / 30)
    assert head(fx) < forward
    assert run('breathe', 1.0, 30, speed=-1.0).t == pytest.approx(-1.0)


def test_a_stalled_frame_does_not_burst():
    fx = LedEffects(100)
    fx.update('comet', COLOR, 1.0, now=0.0)
    fx.update('comet', COLOR, 1.0, now=10.0)     # the process was paused for 10 s
    assert fx.step <= 1 + MAX_TICKS_PER_FRAME


def test_tick_rate_matches_the_old_default_rate():
    """TICK_HZ = the old default update_rate: speed 1.0 looks as it did at 30 fps."""
    assert TICK_HZ == 30.0


# ----------------------------------------------------------------------------- classification
@pytest.mark.parametrize('name', sorted(TIME_EFFECTS))
def test_time_effects_really_are_functions_of_time(name):
    """A TIME effect is drawn once per frame: its picture may depend only on the animation time,
    not on earlier frames or on random numbers."""
    outs = []
    for seed, history in ((1, 0), (2, 0), (3, 9)):
        random.seed(seed)
        fx = LedEffects(40)
        fx.wall_clock = lambda: time.struct_time((2026, 1, 1, 12, 34, 0, 3, 1, 0))   # clock
        for k in range(history):
            fx.update(name, COLOR, 1.0, now=k * 0.07)
        fx.t = 1.234
        fx._last_now = None
        fx.update(name, COLOR, 1.0, now=99.0)
        outs.append(list(fx.pixels))
    assert outs[0] == outs[1] == outs[2]


# ----------------------------------------------------------------------------- effects
def test_color_wipe_has_no_gaps_at_high_speed():
    fx = run('color_wipe', 0.5, 30, speed=4.0, n=200)
    lit = [i for i, p in enumerate(fx.pixels) if p != (0, 0, 0)]
    assert len(lit) > 40
    assert lit == list(range(lit[0], lit[-1] + 1))


def test_rhythmic_effects_are_120_bpm_at_speed_one():
    fx = LedEffects(10)
    fx.t = 0.49
    assert fx._get_bpm_data()[1] == 0
    fx.t = 0.51
    assert fx._get_bpm_data()[1] == 1           # a beat every 0.5 s
    slow = run('rhythmic_chase', 1.0, 30, speed=0.5)
    assert slow.t == pytest.approx(0.5)          # 60 BPM: one beat in that second


def test_fade_in_takes_one_second_at_speed_one():
    def level(seconds, speed):
        return run('fade_in', seconds, 30, speed=speed).pixels[0][0]
    assert 80 < level(0.5, 1.0) < 120
    assert level(1.0, 1.0) == 200
    assert level(0.5, 2.0) == 200


def test_battery_charge_uses_the_level():
    fx = LedEffects(10)
    fx.level = 0.3
    fx.update('battery_charge', COLOR, 1.0, now=0.0)
    assert sum(p != (0, 0, 0) for p in fx.pixels) == 3


def test_effect_names_has_no_helper():
    assert 'names' not in LedEffects.effect_names()


# ----------------------------------------------------------------------------- driver output
class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


@pytest.fixture
def clock(monkeypatch):
    import xpi_actuators.ws2812_driver_node as mod
    c = Clock()
    monkeypatch.setattr(mod.time, 'monotonic', c)
    return c


def _make(ros, **params):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update({'led_count': 4, 'mock_hardware': True, 'beat_topic': '', **params})
    return WS2812DriverNode()


def test_gamma_table():
    from xpi_actuators.ws2812_driver_node import gamma_table
    t = gamma_table(1.0, 2.2)
    assert t[0] == 0 and t[255] == 255
    assert t[128] == 56                          # half the value: 22 % of the light, looks half as bright
    assert t[1] == 1                             # a lit pixel stays lit
    assert gamma_table(1.0, 1.0) == list(range(256))
    assert gamma_table(0.5, 2.2)[255] == 55      # brightness before gamma: perceived half
    assert gamma_table(0.0, 2.2) == [0] * 256


def test_gamma_is_applied_to_the_output(ros, clock):
    node = _make(ros, initial_effect='solid', initial_color=[255, 128, 0])
    node.update_loop()
    assert node.strip.frame[0] == (255, 56, 0)


def test_set_brightness_ramps(ros, clock):
    node = _make(ros, initial_effect='solid', initial_color=[255, 255, 255], gamma=1.0, transition_time=0.4)
    node.update_loop()
    assert node.strip.frame[0] == (255, 255, 255)
    node.cb_set_brightness(Float32(data=0.0))
    clock.now += 0.2
    node.update_loop()
    assert 100 < node.strip.frame[0][0] < 160    # half-way, smoothstep
    clock.now += 0.3
    node.update_loop()
    assert node.strip.frame[0] == (0, 0, 0)
    node.cb_set_brightness(Float32(data=math.nan))
    node.cb_set_brightness(Float32(data=7.0))   # clamped to 1
    assert node.brightness_target == 1.0


def test_effects_cross_fade(ros, clock):
    node = _make(ros, initial_effect='solid', initial_color=[255, 0, 0], gamma=1.0, transition_time=0.5)
    node.update_loop()
    node.cb_set_effect(String(data='static_rainbow'))
    node.update_loop()                           # t = 0: still the old picture
    assert node.strip.frame[0] == (255, 0, 0)
    clock.now += 0.25
    node.update_loop()
    mid = node.strip.frame
    clock.now += 0.3
    node.update_loop()
    end = node.strip.frame
    assert mid != end and mid[0] != (255, 0, 0)
    fx = LedEffects(4)
    fx.update('static_rainbow', (0, 0, 0), 1.0, now=0)
    assert end == fx.pixels


def test_no_transition_switches_at_once(ros, clock):
    node = _make(ros, initial_effect='solid', initial_color=[255, 0, 0], gamma=1.0, transition_time=0.0)
    node.update_loop()
    node.cb_set_effect(String(data='off'))
    node.update_loop()
    assert node.strip.frame[0] == (0, 0, 0)


def test_set_level_drives_battery_charge(ros, clock):
    node = _make(ros, initial_effect='battery_charge', led_count=10, gamma=1.0)
    node.cb_set_level(Float32(data=0.5))
    node.update_loop()
    assert sum(p != (0, 0, 0) for p in node.strip.frame) == 5
    node.cb_set_level(Float32(data=math.nan))   # ignored
    assert node.effects_lib.level == 0.5


@pytest.mark.parametrize('params, match', [
    ({'gamma': 0.0}, 'gamma'), ({'gamma': math.nan}, 'gamma'),
    ({'transition_time': -1.0}, 'transition_time'),
    ({'brightness': 1.5}, 'brightness'),
])
def test_bad_output_parameters(ros, params, match):
    with pytest.raises(ValueError, match=match):
        _make(ros, **params)
