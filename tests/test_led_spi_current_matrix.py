"""WS2812/SK6812 over SPI, the supply current limit and matrix mode of ws2812_driver_node."""
import types

import pytest
from sensor_msgs.msg import Image

from xpi_actuators.lib import led_strips as ls


class FakeSpi:
    def __init__(self):
        self.writes, self.closed, self.opened, self.max_speed_hz, self.mode = [], False, None, None, None

    def open(self, bus, dev):
        self.opened = (bus, dev)

    def writebytes2(self, data):
        self.writes.append(bytes(data))

    def close(self):
        self.closed = True


def decode(data, lead=1):
    """SPI bytes back to data bytes (3 SPI bits per data bit), checking every bit pattern."""
    bits = ''.join(f'{b:08b}' for b in data[lead:])
    out = []
    for i in range(0, len(bits) - len(bits) % 24, 24):
        chunk = bits[i:i + 24]
        if chunk == '0' * 24:
            break                                         # reset
        byte = 0
        for j in range(0, 24, 3):
            sym = chunk[j:j + 3]
            assert sym in ('100', '110'), sym
            byte = byte << 1 | (sym == '110')
        out.append(byte)
    return out


# --- SPI encoding ----------------------------------------------------------------------------

def test_spi_encoding_table():
    assert ls.SPI_ENCODE[0] == bytes.fromhex('924924')       # 100 x 8
    assert ls.SPI_ENCODE[0xFF] == bytes.fromhex('db6db6')    # 110 x 8
    assert all(decode(b'\0' + ls.SPI_ENCODE[v]) == [v] for v in range(256))


def test_ws2812_spi_frame():
    spi = FakeSpi()
    strip = ls.Ws2812SpiStrip(2, 0, 0, 2400000, 'GRB', spi=spi)
    strip.show([(255, 0, 0), (1, 2, 3)])
    data = spi.writes[-1]
    assert data[0] == 0                                      # lead byte, MOSI low
    assert decode(data) == [0, 255, 0, 2, 1, 3]              # G R B per LED
    reset = data[1 + 2 * 9:]
    assert set(reset) == {0} and len(reset) * 8 / 2.4e6 >= 280e-6
    assert len(data) == ls.Ws2812SpiStrip.frame_size(2, False, 2400000)


def test_ws2812_spi_rgbw_and_brightness():
    spi = FakeSpi()
    strip = ls.Ws2812SpiStrip(1, 0, 0, 2400000, 'GRB', rgbw=True, brightness=128, spi=spi)
    strip.show([(200, 150, 100)])
    # extract: (100, 50, 0, 100) -> G R B W, scaled by 128/255
    assert decode(spi.writes[-1]) == [int(c * 128 / 255) for c in (50, 100, 0, 100)]
    strip.close()
    assert spi.closed and decode(spi.writes[-1]) == [0, 0, 0, 0]


def test_ws2812_spi_refuses_frame_larger_than_buffer():
    with pytest.raises(ValueError, match='spidev.bufsiz=8192'):
        ls.Ws2812SpiStrip(500, 0, 0, 2400000, 'GRB', spi=FakeSpi(), bufsiz=4096)
    ls.Ws2812SpiStrip(445, 0, 0, 2400000, 'GRB', spi=FakeSpi(), bufsiz=4096)   # exactly 4096 bytes
    with pytest.raises(ValueError):
        ls.Ws2812SpiStrip(446, 0, 0, 2400000, 'GRB', spi=FakeSpi(), bufsiz=4096)


# --- current limit ---------------------------------------------------------------------------

def test_current_estimate():
    assert ls.estimate_current_ma([(255, 255, 255)] * 10) == pytest.approx(610)   # 60 + 1 per LED
    assert ls.estimate_current_ma([(255, 0, 0)], brightness=128) == pytest.approx(20 * 128 / 255 + 1)


def test_current_limit_dims_to_limit():
    white = [(255, 255, 255)] * 100                          # 6100 mA
    out, ma = ls.limit_current(white, 2000)
    assert ma <= 2000 and ma > 1900
    assert out[0][0] == out[0][1] == out[0][2] < 255
    same, ma = ls.limit_current([(10, 0, 0)] * 5, 2000)
    assert same == [(10, 0, 0)] * 5                          # below the limit: untouched
    assert ls.limit_current(white, 0)[0] is white            # 0 = no limit


# --- matrix layout ---------------------------------------------------------------------------

@pytest.mark.parametrize('start', ls.MATRIX_STARTS)
@pytest.mark.parametrize('serpentine', [True, False])
@pytest.mark.parametrize('vertical', [True, False])
def test_matrix_layout_is_a_permutation(start, serpentine, vertical):
    m = ls.MatrixLayout(5, 3, start, serpentine, vertical)
    assert sorted(m.map) == list(range(15))
    image = [[(x, y, 0) for x in range(5)] for y in range(3)]
    assert m.from_strip(m.to_strip(image)) == image


def test_matrix_layout_known_positions():
    m = ls.MatrixLayout(16, 16)                              # top left, rows, zigzag
    assert m.index(0, 0) == 0 and m.index(15, 0) == 15
    assert m.index(15, 1) == 16 and m.index(0, 1) == 31      # second row runs back
    m = ls.MatrixLayout(8, 4, 'bottom_left', serpentine=False, vertical=True)
    assert m.index(0, 3) == 0 and m.index(0, 0) == 3 and m.index(1, 3) == 4
    with pytest.raises(ValueError, match='matrix_start'):
        ls.MatrixLayout(4, 4, 'middle')


# --- through the node ------------------------------------------------------------------------

def make(ros, **params):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update({'led_count': 4, 'beat_topic': '', 'gamma': 1.0, **params})   # exact values: no gamma
    return WS2812DriverNode()


def image(w, h, encoding, pixel_fn):
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'mono8': 1}[encoding]
    data = bytearray()
    for y in range(h):
        for x in range(w):
            data += bytes(pixel_fn(x, y))
        data += b'\xEE' * 2                                  # row padding
    return Image(width=w, height=h, encoding=encoding, step=w * ch + 2, data=bytes(data))


def test_node_ws2812_over_spi(ros, monkeypatch):
    import xpi_actuators.ws2812_driver_node as mod
    spi = FakeSpi()
    monkeypatch.setattr(mod, 'spidev', types.SimpleNamespace(SpiDev=lambda: spi))
    monkeypatch.setattr(ls, 'spidev_bufsiz', lambda: 4096)
    node = make(ros, strip_type='ws2812_spi', initial_color=[10, 20, 30])
    assert spi.opened == (0, 0) and spi.max_speed_hz == 2400000      # type default
    node.update_loop()
    assert decode(spi.writes[-1])[:3] == [20, 10, 30]                  # GRB
    node.destroy_node()
    assert spi.closed


def test_node_ws2812_spi_buffer_too_small(ros, monkeypatch):
    import xpi_actuators.ws2812_driver_node as mod
    monkeypatch.setattr(mod, 'spidev', types.SimpleNamespace(SpiDev=FakeSpi))
    monkeypatch.setattr(ls, 'spidev_bufsiz', lambda: 4096)
    with pytest.raises(ValueError, match='cmdline.txt'):
        make(ros, strip_type='sk6812_rgbw_spi', led_count=400)


def test_node_current_limit(ros):
    node = make(ros, mock_hardware=True, led_count=50, initial_color=[255, 255, 255],
                max_current_ma=1000.0, update_rate=1.0)
    node.update_loop()
    ma = node.current_pub.messages[-1].data
    assert 950 < ma <= 1000
    assert node.strip.frame[0][0] < 255


def test_node_current_limit_below_idle_rejected(ros):
    with pytest.raises(ValueError, match='idle'):
        make(ros, mock_hardware=True, led_count=100, max_current_ma=50.0)


def test_node_matrix_effect_in_reading_order(ros):
    node = make(ros, mock_hardware=True, matrix_width=4, matrix_height=2, led_count=99)
    assert node.led_count == 8
    node.effects_lib.update = lambda *a: [(i, 0, 0) for i in range(8)]
    node.update_loop()
    # row 1 runs back on the strip: LED 4..7 = pixels 7, 6, 5, 4
    assert [p[0] for p in node.strip.frame] == [0, 1, 2, 3, 7, 6, 5, 4]


def test_node_matrix_frame_scaled_and_timeout(ros, monkeypatch):
    import xpi_actuators.ws2812_driver_node as mod
    node = make(ros, mock_hardware=True, matrix_width=2, matrix_height=2,
                matrix_serpentine=False, frame_timeout=2.0, initial_color=[0, 0, 9])
    # 4x4 image: left half red, right half green; bottom right block blue
    def px(x, y):
        if x >= 2 and y >= 2:
            return (0, 0, 200)
        return (200, 0, 0) if x < 2 else (0, 200, 0)
    sub = next(s for s in node.subscriptions_ if s.topic.endswith('set_frame'))
    clock = [100.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    sub.callback(image(4, 4, 'rgb8', px))
    node.update_loop()
    assert node.strip.frame == [(200, 0, 0), (0, 200, 0), (200, 0, 0), (0, 0, 200)]
    sub.callback(image(4, 4, 'bgr8', lambda x, y: (10, 20, 30)))
    node.update_loop()
    assert node.strip.frame[0] == (30, 20, 10)
    sub.callback(image(1, 1, 'mono8', lambda x, y: (77,)))        # up-scaled
    node.update_loop()
    assert node.strip.frame == [(77, 77, 77)] * 4
    clock[0] += 3.0                                                 # no frame for 3 s
    node.update_loop()
    assert node.strip.frame[0] == (0, 0, 9)                         # the effect is back


def test_node_matrix_bad_frame_ignored(ros):
    node = make(ros, mock_hardware=True, matrix_width=2, matrix_height=2)
    sub = next(s for s in node.subscriptions_ if s.topic.endswith('set_frame'))
    sub.callback(Image(width=2, height=2, encoding='16UC1', step=4, data=bytes(8)))
    sub.callback(Image(width=2, height=2, encoding='rgb8', step=6, data=bytes(5)))
    assert node.frame is None
    assert sum('frame ignored' in r['msg'] for r in ros.LOG) >= 1


def test_node_frame_topic_parameter(ros):
    node = make(ros, mock_hardware=True, matrix_width=16, matrix_height=16,
                frame_topic='/robot_face/eyes_image')
    assert any(s.topic == '/robot_face/eyes_image' for s in node.subscriptions_)
    assert node.led_count == 256
