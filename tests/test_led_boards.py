"""Segment and LED boards: text formatting, TM1637 (points, colon, numbers, clock, scrolling,
raw, digit map) and HT16K33 (7/14-segment, matrices, bargraph)."""
import datetime

import numpy as np
import pytest
from std_msgs.msg import Float32, Float64, Int8MultiArray, String, UInt8, UInt8MultiArray

from xpi_actuators.lib import segment_text as st


# --- text formatting --------------------------------------------------------------------------

def test_cells_points_and_colon():
    cs = st.cells('98.7')
    assert [c.char for c in cs] == ['9', '8', '7'] and [c.dp for c in cs] == [False, True, False]
    cs = st.cells('12:34')
    assert len(cs) == 4 and cs[1].colon
    assert [c.dp for c in st.cells('..')] == [True, True]


@pytest.mark.parametrize('value,digits,decimals,dp,expected', [
    (3.14159, 4, None, True, '3.142'), (98.7, 4, None, True, '98.7'), (-12.5, 4, None, True, '-12.5'),
    (1.5, 4, 2, True, '1.50'), (12345, 4, None, True, None), (9999.4, 4, None, True, '9999'),
    (22.66, 4, None, False, '23'), (-0.0004, 4, None, True, '0'), (float('nan'), 4, None, True, None),
    (123456.7, 6, None, True, '123457'),
])
def test_format_number(value, digits, decimals, dp, expected):
    assert st.format_number(value, digits, decimals, dp) == expected


def test_format_clock():
    t = datetime.datetime(2026, 11, 30, 21, 5, 9)
    assert st.format_clock(t, 4) == '21:05'
    assert st.format_clock(t, 4, h24=False) == ' 9:05'
    assert st.format_clock(t, 6, colon=False, decimal_point=True) == '21.05.09'
    assert st.format_clock(t, 4, colon=False) == '2105'


def test_scroller_loops_with_gap():
    s = st.Scroller(st.cells('ABCDEF'), 4, gap=2)
    assert ''.join(c.char for c in s.window()) == 'ABCD'
    frames = [''.join(c.char for c in s.step()) for _ in range(8)]
    assert frames[:3] == ['BCDE', 'CDEF', 'DEF '] and frames[7] == 'ABCD'


# --- TM1637 -----------------------------------------------------------------------------------

def sub(node, topic):
    return next(s for s in node.subscriptions_ if s.topic == topic)


@pytest.fixture
def tm(ros):
    from xpi_actuators.tm1637_node import TM1637Node
    made = []

    def make(**params):
        ros.OVERRIDES.update(mock_hardware=True, **params)
        node = TM1637Node()
        made.append(node)
        return node
    yield make
    for n in made:
        n.destroy_node()


def test_tm1637_decimal_point(tm):
    node = tm(display_type='decimal')
    sub(node, '~/display_text').callback(String(data='98.7'))       # crashed the old node
    assert node.display.segments == [0x6F, 0x7F | 0x80, 0x07, 0x00]


def test_tm1637_number_right_aligned(tm):
    node = tm(display_type='decimal')
    sub(node, '~/display_number').callback(Float64(data=-3.5))
    assert node.display.segments == [0x00, 0x40, 0x4F | 0x80, 0x6D]
    sub(node, '~/display_number').callback(Float64(data=123456.0))
    assert node.display.segments == [0x40] * 4                      # does not fit: dashes


def test_tm1637_clock_type_colon_and_no_points(tm):
    node = tm(display_type='clock')
    sub(node, '~/display_text').callback(String(data='12:34'))
    assert node.display.segments == [0x06, 0x5B | 0x80, 0x4F, 0x66]
    sub(node, '~/display_number').callback(Float64(data=22.66))     # no points: rounded
    assert node.display.segments == [0, 0, 0x5B, 0x4F]                # '23'


def test_tm1637_clock_blinks_colon(tm):
    node = tm(display_type='clock', clock_at_start=True)
    first = list(node.display.segments)
    node._clock_step()
    second = list(node.display.segments)
    assert (first[1] ^ second[1]) == 0x80 and node.timer is not None
    sub(node, '~/display_text').callback(String(data='hi'))         # text stops the clock
    assert node.timer is None


def test_tm1637_scrolls_long_text(tm):
    node = tm()
    sub(node, '~/display_text').callback(String(data='HELLO 42'))
    assert node.timer is not None
    first = list(node.display.segments)
    node.show_cells(node.scroller.step())
    assert node.display.segments != first and node.display.segments[0] == st.seg7('E')


def test_tm1637_unknown_chars_blank_and_warn(tm, ros):
    node = tm()
    sub(node, '~/display_text').callback(String(data='a@b'))
    assert node.display.segments[1] == 0 and any('cannot show' in str(m) for m in ros.LOG)


def test_tm1637_raw_and_brightness(tm):
    node = tm()
    sub(node, '~/display_raw').callback(UInt8MultiArray(data=[0xFF, 1]))
    assert node.display.segments == [0xFF, 1, 0, 0]
    sub(node, '~/set_brightness').callback(UInt8(data=12))
    assert node.display.brightness() == 7


def test_tm1637_six_digit_map(tm):
    node = tm(display_digits=6, display_type='decimal', digit_map=[2, 1, 0, 5, 4, 3])
    sub(node, '~/display_text').callback(String(data='123456'))
    assert node.display.segments == [st.seg7(c) for c in '321654']


@pytest.mark.parametrize('params,match', [(dict(display_type='x'), 'display_type'),
                                          (dict(digit_map=[0, 1, 2, 2]), 'digit_map'),
                                          (dict(brightness=9), 'brightness'),
                                          (dict(display_digits=5), 'display_digits')])
def test_tm1637_bad_settings(tm, params, match):
    with pytest.raises(ValueError, match=match):
        tm(**params)


# --- HT16K33 ----------------------------------------------------------------------------------

@pytest.fixture
def ht(ros):
    from xpi_actuators.ht16k33_node import HT16K33Node
    made = []

    def make(**params):
        ros.OVERRIDES.update(mock_hardware=True, **params)
        node = HT16K33Node()
        made.append(node)
        return node
    yield make
    for n in made:
        n.destroy_node()


def test_ht16k33_seg7_text_colon_point(ht):
    node = ht(device='seg7x4')
    sub(node, '~/display_text').callback(String(data='12:3.4'))
    d = node.device
    assert d.raw == [0x06, 0x5B, 0x4F | 0x80, 0x66] and d.colon is True


def test_ht16k33_bigseg_colon(ht):
    node = ht(device='bigseg7x4')
    sub(node, '~/display_text').callback(String(data='12:34'))
    assert node.device.colons[0] is True


def test_ht16k33_chained_seg14_scrolls(ht):
    node = ht(device='seg14x4', addresses=[0x70, 0x71])
    assert node.chars == 8
    sub(node, '~/display_text').callback(String(data='HELLO WORLD 3.5'))
    assert node.timer is not None and ''.join(node.device.text) == 'HELLO WO'
    sub(node, '~/display_number').callback(Float64(data=3.25))
    assert node.timer is None and ''.join(node.device.text) == '     325' and node.device.dots[5]


def test_ht16k33_seg14_point(ht):
    node = ht(device='seg14x4')
    sub(node, '~/display_text').callback(String(data='A.B'))
    assert node.device.text[:2] == ['A', 'B'] and node.device.dots[:2] == [True, False]


def test_ht16k33_brightness_and_blink(ht):
    node = ht(device='seg7x4', brightness=6)
    assert node.device.brightness == pytest.approx(0.4)
    sub(node, '~/set_blink').callback(UInt8(data=9))
    assert node.device.blink_rate == 3


def test_ht16k33_matrix_bitmap_and_image(ht):
    from sensor_msgs.msg import Image
    node = ht(device='matrix8x8')
    sub(node, '~/display_bitmap').callback(Int8MultiArray(data=[1 if x == y else 0 for y in range(8) for x in range(8)]))
    assert node.device.pixels[(3, 3)] is True and node.device.pixels[(3, 4)] is False
    img = np.zeros((16, 16), np.uint8)
    img[:, 8:] = 255                                               # right half bright
    sub(node, '~/display_image').callback(Image(height=16, width=16, encoding='mono8', step=16,
                                                data=img.tobytes()))
    assert node.device.pixels[(7, 0)] is True and node.device.pixels[(0, 0)] is False


def test_ht16k33_bicolor_matrix_color(ht):
    node = ht(device='matrix8x8x2', on_color=1)
    sub(node, '~/display_bitmap').callback(Int8MultiArray(data=[3] + [0] * 63))
    assert node.device.pixels[(0, 0)] == 3


def test_ht16k33_bargraph_level(ht):
    node = ht(device='bargraph24')
    sub(node, '~/set_level').callback(Float32(data=0.9))
    bars = node.device.bars
    assert bars[0] == 2 and bars[16] == 3 and bars[21] == 1 and bars[22:] == [0, 0]


@pytest.mark.parametrize('params,match', [(dict(device='lcd'), 'device'),
                                          (dict(addresses=[0x20]), 'addresses'),
                                          (dict(device='matrix8x8', addresses=[0x70, 0x71]), 'chained'),
                                          (dict(on_color=7), 'on_color')])
def test_ht16k33_bad_settings(ht, params, match):
    with pytest.raises(ValueError, match=match):
        ht(**params)


def test_ht16k33_open_device_classes(monkeypatch):
    """open_device picks the adafruit class and passes a list for chained displays."""
    pytest.importorskip('adafruit_ht16k33')
    from xpi_actuators import ht16k33_node as mod
    from adafruit_ht16k33 import segments
    made = []
    monkeypatch.setattr(segments, 'Seg14x4', lambda i2c, address, auto_write: made.append((address, auto_write)))
    mod.open_device('seg14x4', object(), [0x70, 0x71])
    assert made == [([0x70, 0x71], False)]
