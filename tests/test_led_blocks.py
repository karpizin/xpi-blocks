"""LED blocks: every effect on any strip length, the WS2812 driver's effect handling, the status
indicator's topics, the MAX7219 matrix (text, scrolling, bitmap, brightness)."""
import json

import pytest
from std_msgs.msg import Int8MultiArray, String

import xpi_actuators.lib.led_effects as fxmod
from xpi_actuators.lib.led_effects import LedEffects

NAMES = LedEffects.effect_names()


@pytest.mark.parametrize('name', NAMES)
@pytest.mark.parametrize('n', [1, 2, 7, 60])
def test_every_effect_runs_on_any_length(name, n, monkeypatch):
    """No crash (one LED included: a single spot light) and raw values already valid."""
    def strict(p):
        assert len(p) == 3 and all(isinstance(c, int) and 0 <= c <= 255 for c in p), (name, p)
        return tuple(p)
    monkeypatch.setattr(fxmod, '_pixel', strict)
    fx = LedEffects(n)
    for frame in range(120):
        if frame % 37 == 0:
            fx.trigger_beat(0.8)
        px = fx.update(name, (255, 120, 10), 1.0 if frame < 60 else 5.0)
        assert len(px) == n


def test_output_is_sanitized():
    fx = LedEffects(3)
    fx.effect_solid = lambda color: setattr(fx, 'pixels', [(-5, 300.7, float('nan'))] * 3)
    assert fx.update('solid', (1, 2, 3), 1.0) == [(0, 255, 0)] * 3


def test_effect_names():
    assert len(NAMES) > 100 and 'rainbow_cycle' in NAMES and 'sos' in NAMES
    assert LedEffects.has_effect('fire') and not LedEffects.has_effect('nope')


# --- WS2812 driver ----------------------------------------------------------------------------

def pub(node, topic):
    return next(p for p in node.publishers_ if p.topic == topic)


def sub(node, topic):
    return next(s for s in node.subscriptions_ if s.topic == topic)


def test_ws2812_unknown_effect_is_refused_and_names_published(ros):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update(mock_hardware=True, initial_effect='fire')
    node = WS2812DriverNode()
    assert json.loads(pub(node, '~/available_effects').messages[-1].data) == NAMES
    sub(node, '~/set_effect').callback(String(data='disco_lights'))
    assert node.current_effect == 'fire'
    assert any('Unknown effect' in str(line) for line in ros.LOG)
    sub(node, '~/set_effect').callback(String(data='police'))
    assert node.current_effect == 'police'


def test_ws2812_bad_initial_effect(ros):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update(mock_hardware=True, initial_effect='rainbow')
    with pytest.raises(ValueError, match='initial_effect'):
        WS2812DriverNode()


def test_ws2812_beat_topic_can_be_off(ros):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update(mock_hardware=True, beat_topic='')
    node = WS2812DriverNode()
    assert not [s for s in node.subscriptions_ if 'beat' in s.topic]


def test_status_indicator_drives_the_strip_topics(ros):
    from xpi_actuators.status_indicator_node import StatusIndicatorNode
    node = StatusIndicatorNode()
    assert {p.topic for p in node.publishers_} >= {'/ws2812_strip_driver/set_effect',
                                                   '/ws2812_strip_driver/set_color',
                                                   '/ws2812_strip_driver/set_speed'}
    sub(node, '/status/set').callback(String(data='low_battery'))
    for _ in range(3):
        node.update_logic()
    assert pub(node, '/ws2812_strip_driver/set_effect').messages[-1].data in NAMES


# --- MAX7219 ----------------------------------------------------------------------------------

@pytest.fixture
def matrix(ros):
    from xpi_actuators.led_matrix_node import LEDMatrixNode
    made = []

    def make(**params):
        ros.OVERRIDES.update(mock_hardware=True, **params)
        node = LEDMatrixNode()
        made.append(node)
        return node
    yield make
    for n in made:
        n.destroy_node()


def lit(img):
    return sum(1 for v in img.getdata() if v)


def test_matrix_brightness_applied(matrix):
    assert matrix(brightness=200).device.level == 200


def test_matrix_short_text_is_static(matrix):
    node = matrix(cascaded_devices=4)
    sub(node, '~/display_text').callback(String(data='Hi'))
    assert node.scroll_timer is None and node.last_frame.size == (32, 8) and lit(node.last_frame) > 5


def test_matrix_long_text_scrolls(matrix):
    node = matrix(cascaded_devices=1, scroll_speed=40.0)
    sub(node, '~/display_text').callback(String(data='Hello robot'))
    assert node.scroll_timer is not None
    first = list(node.last_frame.getdata())
    for _ in range(3):
        node._scroll_step()
    assert list(node.last_frame.getdata()) != first          # moved
    sub(node, '~/display_text').callback(String(data='1'))    # short text: scrolling stops
    assert node.scroll_timer is None


def test_matrix_bitmap(matrix):
    node = matrix(cascaded_devices=1)
    cross = [1 if (x == 3 or y == 3) else 0 for y in range(8) for x in range(8)]
    sub(node, '~/display_bitmap').callback(Int8MultiArray(data=cross))
    assert lit(node.last_frame) == 15 and node.last_frame.getpixel((3, 0)) and not node.last_frame.getpixel((0, 0))
    sub(node, '~/display_bitmap').callback(Int8MultiArray(data=[1] * 10))   # wrong size: ignored
    assert lit(node.last_frame) == 15


@pytest.mark.parametrize('params', [dict(block_orientation=45), dict(rotate=5), dict(cascaded_devices=0)])
def test_matrix_bad_settings(matrix, params):
    with pytest.raises(ValueError):
        matrix(**params)
