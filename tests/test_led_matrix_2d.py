"""2D effects for LED matrices, their fonts, the driver's text / spectrum inputs, and the
spectrum of beat_detector_node."""
import importlib
import math
import random
import sys
import time
import types

import numpy as np
import pytest
from std_msgs.msg import Float32MultiArray, String

from xpi_actuators.lib.led_effects import LedEffects
from xpi_actuators.lib.led_effects.font import FONT_5X7, render


def grid(fx, threshold=1):
    return [''.join('#' if sum(fx.pixels[y * fx.width + x]) >= threshold else '.'
                    for x in range(fx.width)) for y in range(fx.height)]


def cols_lit(fx):
    return [x for x in range(fx.width) if any(fx.pixels[y * fx.width + x] != (0, 0, 0) for y in range(fx.height))]


def frames(name, w, h, seconds, fps=30, speed=1.0, color=(0, 0, 0), setup=None):
    fx = LedEffects(w * h, w, h)
    if setup:
        setup(fx)
    for k in range(int(seconds * fps) + 1):
        fx.update(name, color, speed, now=k / fps)
    return fx


def fixed_clock(h, m):
    return lambda: time.struct_time((2026, 12, 4, h, m, 0, 4, 338, 0))


# ----------------------------------------------------------------------------- font
def test_font_glyphs_and_text():
    assert render('1') and len(render('1')) < len(render('W'))          # proportional
    assert render('\u0436') == render('\u0416')                           # lower case = upper
    assert render('\u0410') == render('A')                                # Cyrillic A = Latin A
    assert render('\u263a') == render('?')                                # unknown
    assert render('A B') == render('A') + [0] + [0, 0, 0] + [0] + render('B')
    assert all(max(c).bit_length() <= 7 for c in FONT_5X7.values() if c)
    assert render('12:34', '3x5')[3] == 0                                 # gap between glyphs


# ----------------------------------------------------------------------------- text
def test_short_text_is_centred_and_still():
    def setup(fx):
        fx.text = 'HI'
    a = frames('text_scroll', 16, 8, 0.0, setup=setup)
    b = frames('text_scroll', 16, 8, 2.0, setup=setup)
    assert a.pixels == b.pixels
    lit = cols_lit(a)
    assert lit and lit[0] - 0 == 16 - 1 - lit[-1] or abs(lit[0] - (15 - lit[-1])) <= 1
    assert a.pixels[0] == (0, 0, 0) and (255, 255, 255) in a.pixels       # black colour -> white


def test_long_text_scrolls_at_15_px_per_second():
    def setup(fx):
        fx.text = 'HELLO WORLD'
    one = frames('text_scroll', 16, 8, 1.0, setup=setup)
    assert cols_lit(one)[0] == 1                                          # entered 15 px
    fast = frames('text_scroll', 16, 8, 0.5, speed=2.0, setup=setup)
    assert fast.pixels == one.pixels
    red = frames('text_scroll', 16, 8, 1.0, color=(255, 0, 0), setup=setup)
    assert set(red.pixels) == {(0, 0, 0), (255, 0, 0)}


def test_cyrillic_text_and_empty_text():
    def setup(fx):
        fx.text = '\u041f\u0440\u0438\u0432\u0435\u0442'
    assert cols_lit(frames('text_scroll', 64, 8, 0.0, setup=setup))
    assert not cols_lit(frames('text_scroll', 16, 8, 0.0))


# ----------------------------------------------------------------------------- clock
def test_clock_one_line_on_a_wide_panel():
    fx = LedEffects(32 * 8, 32, 8)
    fx.wall_clock = fixed_clock(12, 34)
    fx.update('clock', (0, 0, 0), 1.0, now=0.0)
    g = grid(fx)
    expected = render('12:34', '3x5')
    x0 = (32 - len(expected)) // 2
    for i, bits in enumerate(expected):
        for y in range(5):
            assert (g[1 + y][x0 + i] == '#') == bool(bits >> y & 1)


def test_clock_colon_blinks():
    fx = LedEffects(32 * 8, 32, 8)
    fx.wall_clock = fixed_clock(9, 5)
    fx.t = 0.25
    fx.effect_clock()
    on = list(fx.pixels)
    fx.t = 0.75
    fx.effect_clock()
    diff = [i for i, (a, b) in enumerate(zip(on, fx.pixels)) if a != b]
    assert len(diff) == 2                                                  # just the two dots


def test_clock_two_lines_on_a_square_panel_and_scroll_on_a_small_one():
    fx = LedEffects(16 * 16, 16, 16)
    fx.wall_clock = fixed_clock(7, 45)
    fx.update('clock', (0, 255, 0), 1.0, now=0.0)
    rows = [y for y in range(16) if any(fx.pixels[y * 16 + x] != (0, 0, 0) for x in range(16))]
    assert len(rows) == 10 and rows[0] + 6 == rows[5]                      # HH, gap, MM
    small = LedEffects(8 * 8, 8, 8)
    small.wall_clock = fixed_clock(7, 45)
    small.update('clock', (0, 0, 0), 1.0, now=0.0)
    small.update('clock', (0, 0, 0), 1.0, now=0.5)
    assert cols_lit(small)


# ----------------------------------------------------------------------------- plasma
def test_plasma_moves_and_is_colourful():
    a = frames('plasma_2d', 16, 16, 0.0)
    b = frames('plasma_2d', 16, 16, 0.5)
    assert a.pixels != b.pixels
    assert len(set(a.pixels)) > 30


# ----------------------------------------------------------------------------- fire
def row_light(fx, y):
    return sum(sum(fx.pixels[y * fx.width + x]) for x in range(fx.width))


def test_fire_2d_burns_at_the_bottom_and_fades_upwards():
    random.seed(5)
    fx = LedEffects(16 * 16, 16, 16)
    top = bottom = 0
    for k in range(200):
        fx.update('fire_2d', (0, 0, 0), 1.0, now=k / 30)
        if k > 60:
            top += row_light(fx, 0) + row_light(fx, 1)
            bottom += row_light(fx, 14) + row_light(fx, 15)
    assert bottom > 10 * max(top, 1)


def test_fire_2d_without_sparks_goes_dark():
    def setup(fx):
        fx.fire_sparking = 0
    assert not cols_lit(frames('fire_2d', 8, 8, 2.0, setup=setup))


# ----------------------------------------------------------------------------- rain
def test_rain_2d_falls_down_the_columns():
    random.seed(2)
    fx = LedEffects(12 * 16, 12, 16)
    heads = []
    for k in range(150):
        fx.update('rain_2d', (0, 0, 0), 1.0, now=k / 30)
        heads.append({(i % 12, i // 12) for i, p in enumerate(fx.pixels) if p == (170, 255, 170)})
    assert any(y > 10 for h in heads for _, y in h)                        # reached far down
    went_down = sum(1 for a, b in zip(heads, heads[1:]) for x, y in a if (x, y + 1) in b)
    assert went_down > 10
    tail = [p for p in fx.pixels if p not in ((0, 0, 0), (170, 255, 170))]
    assert tail and all(g >= r for r, g, b in tail)


# ----------------------------------------------------------------------------- equalizer
def bar_heights(fx):
    return [sum(1 for y in range(fx.height) if fx.pixels[y * fx.width + x] not in ((0, 0, 0), (255, 255, 255)))
            for x in range(fx.width)]


def test_equalizer_bars_follow_the_spectrum_and_fall_slowly():
    fx = LedEffects(8 * 10, 8, 10)
    fx.spectrum = [0.0, 0.2, 0.5, 1.0]                                     # 4 bands over 8 columns
    fx.update('equalizer', (0, 0, 0), 1.0, now=0.0)
    assert bar_heights(fx) == [0, 0, 2, 2, 5, 5, 10, 10]
    top = fx.pixels[6]                                                     # column 6, row 0
    assert top == (255, 0, 0)
    assert fx.pixels[9 * 8 + 6] == (0, 255, 0)                             # bottom of the bar green
    fx.spectrum = None                                                     # silence
    fx.update('equalizer', (0, 0, 0), 1.0, now=1 / 30)
    assert 0 < bar_heights(fx)[6] < 10
    for k in range(2, 60):
        fx.update('equalizer', (0, 0, 0), 1.0, now=k / 30)
    assert bar_heights(fx) == [0] * 8


def test_equalizer_peak_dot_and_bad_values():
    fx = LedEffects(4 * 10, 4, 10)
    fx.spectrum = [1.0, 1.0, math.nan, -3.0]
    fx.update('equalizer', (0, 0, 0), 1.0, now=0.0)
    fx.spectrum = [0.0] * 4
    for k in range(1, 8):
        fx.update('equalizer', (0, 0, 0), 1.0, now=k / 30)
    peaks = [y for y in range(10) if fx.pixels[y * 4] == (255, 255, 255)]
    assert peaks and peaks[0] < 10 - bar_heights(fx)[0] - 0               # above the falling bar
    assert bar_heights(fx)[2:] == [0, 0]


# ----------------------------------------------------------------------------- library
def test_matrix_size_must_match():
    with pytest.raises(ValueError):
        LedEffects(10, 4, 3)
    fx = LedEffects(10)
    assert (fx.width, fx.height) == (10, 1)


# ----------------------------------------------------------------------------- driver
def _make(ros, **params):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update({'mock_hardware': True, 'beat_topic': '', **params})
    return WS2812DriverNode()


def test_driver_matrix_text_and_spectrum(ros, monkeypatch):
    import xpi_actuators.ws2812_driver_node as mod
    node = _make(ros, matrix_width=16, matrix_height=8, initial_effect='text_scroll', text='OK', gamma=1.0)
    assert (node.effects_lib.width, node.effects_lib.height) == (16, 8)
    assert node.effects_lib.text == 'OK'
    node.cb_set_text(String(data='x' * 2000))
    assert len(node.effects_lib.text) == mod.MAX_TEXT
    node.update_loop()
    sub = next(s for s in node.subscriptions_ if s.topic == '/audio/spectrum')
    sub.callback(Float32MultiArray(data=[0.5] * 8))
    assert node.effects_lib.spectrum == [0.5] * 8
    clock = [time.monotonic() + 5]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    node.update_loop()                                                     # 5 s later: silence
    assert node.effects_lib.spectrum is None


def test_driver_without_spectrum_topic(ros):
    node = _make(ros, led_count=8, spectrum_topic='')
    assert not [s for s in node.subscriptions_ if 'spectrum' in s.topic]


# ----------------------------------------------------------------------------- beat detector
def test_spectrum_bands_find_the_tone():
    from xpi_audio.spectrum import spectrum_bands
    rate, n = 44100, 2048
    t = np.arange(n) / rate
    levels = spectrum_bands(np.sin(2 * np.pi * 1000 * t), rate, 16)
    edges = np.geomspace(60.0, 16000.0, 17)
    band = int(np.argmax(levels))
    assert edges[band] <= 1000 < edges[band + 1]
    low = spectrum_bands(np.sin(2 * np.pi * 100 * t), rate, 16)
    assert int(np.argmax(low)) < band


def test_auto_gain():
    from xpi_audio.spectrum import AutoGain
    g = AutoGain(range_db=40, decay_db_per_s=10)
    out = g(np.array([-10.0, -30.0, -50.0, -60.0]), 0.03)
    assert list(np.round(out, 2)) == [1.0, 0.5, 0.0, 0.0]
    quiet = g(np.array([-30.0, -50.0, -70.0, -80.0]), 1.0)                # 10 dB decay per second
    assert quiet[0] == pytest.approx(0.75)
    silent = AutoGain()(np.array([-110.0, -120.0]), 0.03)
    assert list(silent) == [0.0, 0.0]


def test_beat_detector_publishes_the_spectrum(ros, monkeypatch):
    mod = types.ModuleType('pyaudio')
    mod.paFloat32 = 1
    phase = [0]

    class Stream:
        def read(self, n, exception_on_overflow=False):
            time.sleep(0.003)
            t = (np.arange(n) + phase[0]) / 44100
            phase[0] += n
            return (0.3 * np.sin(2 * np.pi * 440 * t)).astype(np.float32).tobytes()

        def stop_stream(self):
            pass

        def close(self):
            pass

    class PyAudio:
        def open(self, **_kw):
            return Stream()

        def terminate(self):
            pass

    mod.PyAudio = PyAudio
    monkeypatch.setitem(sys.modules, 'pyaudio', mod)
    monkeypatch.setitem(sys.modules, 'aubio', None)
    ros.OVERRIDES.update({'spectrum_bands': 8, 'spectrum_rate': 50.0})
    bd = importlib.reload(importlib.import_module('xpi_audio.beat_detector_node'))
    node = bd.BeatDetectorNode()
    try:
        pub = next(p for p in node.publishers_ if p.topic == '/audio/spectrum')
        end = time.monotonic() + 3.0
        while time.monotonic() < end and len(pub.messages) < 3:
            time.sleep(0.01)
        msg = pub.messages[-1]
        assert len(msg.data) == 8 and max(msg.data) == pytest.approx(1.0)
        assert 0.0 <= min(msg.data)
    finally:
        node.destroy_node()
