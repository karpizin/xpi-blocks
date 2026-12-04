"""LED strip types: APA102/SK9822 SPI frames, SK6812 RGBW, color order, through the driver node."""
import types

import pytest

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


def test_apa102_frame_layout():
    spi = FakeSpi()
    strip = ls.Apa102Strip(3, 0, 0, 0, 'BGR', brightness=255, spi=spi)
    strip.show([(255, 0, 0), (0, 128, 0), (1, 2, 3)])
    data = spi.writes[-1]
    assert data[:4] == b'\0\0\0\0'                                   # start frame
    assert data[4:8] == bytes([0xFF, 0, 0, 255])                     # 111 + brightness 31, B G R
    assert data[8:12] == bytes([0xFF, 0, 128, 0])
    assert data[12:16] == bytes([0xFF, 3, 2, 1])
    assert data[16:] == bytes(4 + 1)                                  # SK9822 reset + n/2 bits, zeros


def test_apa102_end_frame_grows_with_length():
    for n, tail in [(1, 5), (16, 5), (17, 6), (64, 8), (300, 23)]:
        strip = ls.Apa102Strip(n, 0, 0, 0, 'BGR', spi=FakeSpi())
        assert len(strip.tail) == tail and set(strip.tail) == {0}     # >= n/2 bits, never 0xFF


def test_apa102_global_brightness_and_order():
    spi = FakeSpi()
    strip = ls.Apa102Strip(1, 0, 0, 0, 'RGB', brightness=128, spi=spi)
    strip.show([(10, 20, 30)])
    assert spi.writes[-1][4:8] == bytes([0xE0 | 16, 10, 20, 30])
    strip.set_brightness(0)
    strip.show([(10, 20, 30)])
    assert spi.writes[-1][4] == 0xE0                                   # all LEDs off
    strip.close()
    assert spi.closed and spi.writes[-1][5:8] == b'\0\0\0'


def test_rgbw_extraction():
    assert ls.to_rgbw((200, 150, 100)) == (100, 50, 0, 100)
    assert ls.to_rgbw((200, 150, 100), 'off') == (200, 150, 100, 0)
    assert ls.to_rgbw((255, 255, 255)) == (0, 0, 0, 255)


@pytest.mark.parametrize('order,ok', [('grb', 'GRB'), ('BGR', 'BGR'), ('RGB', 'RGB')])
def test_color_order_ok(order, ok):
    assert ls.check_color_order(order) == ok


@pytest.mark.parametrize('order', ['RGGB', 'RG', 'RGX', 'GRBW'])
def test_color_order_bad(order):
    with pytest.raises(ValueError, match='permutation'):
        ls.check_color_order(order)


class FakeWs281x:
    """rpi_ws281x stand-in: records the strip type and the colors."""
    WS2811_STRIP_GRB, WS2811_STRIP_RGB, WS2811_STRIP_BGR = 'ws-grb', 'ws-rgb', 'ws-bgr'
    SK6812_STRIP_GRBW, SK6812_STRIP_RGBW = 'sk-grbw', 'sk-rgbw'
    last = None

    class PixelStrip:
        def __init__(self, count, pin, freq, dma, invert, brightness, channel, strip_type):
            FakeWs281x.last = self
            self.strip_type, self.px, self.shown, self.brightness = strip_type, [None] * count, 0, brightness

        def begin(self):
            pass

        def setPixelColor(self, i, c):
            self.px[i] = c

        def show(self):
            self.shown += 1

        def setBrightness(self, b):
            self.brightness = b

    @staticmethod
    def Color(r, g, b, w=0):
        return (r, g, b, w)


@pytest.mark.parametrize('rgbw,order,expected', [(False, 'GRB', 'ws-grb'), (False, 'RGB', 'ws-rgb'),
                                                 (True, 'GRB', 'sk-grbw'), (True, 'RGB', 'sk-rgbw')])
def test_ws281x_strip_type(rgbw, order, expected):
    strip = ls.Ws281xStrip(2, 18, 800000, 10, False, 255, 0, order, rgbw, lib=FakeWs281x)
    assert FakeWs281x.last.strip_type == expected
    strip.show([(255, 255, 255), (255, 0, 0)])
    assert FakeWs281x.last.px == ([(0, 0, 0, 255), (255, 0, 0, 0)] if rgbw else [(255, 255, 255, 0), (255, 0, 0, 0)])


# --- through the node -------------------------------------------------------------------------

def make(ros, **params):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode
    ros.OVERRIDES.update({'led_count': 4, 'gamma': 1.0, **params})   # exact bytes: no gamma
    return WS2812DriverNode()


def test_node_apa102_over_spi(ros, monkeypatch):
    import xpi_actuators.ws2812_driver_node as mod
    spi = FakeSpi()
    monkeypatch.setattr(mod, 'spidev', types.SimpleNamespace(SpiDev=lambda: spi))
    node = make(ros, strip_type='sk9822', spi_bus=1, spi_device=2, spi_speed_hz=2000000,
                initial_color=[10, 20, 30])
    assert spi.opened == (1, 2) and spi.max_speed_hz == 2000000 and spi.mode == 0
    node.update_loop()
    assert spi.writes[-1][4:8] == bytes([0xFF, 30, 20, 10])            # BGR by default
    node.destroy_node()
    assert spi.closed


def test_node_rgbw_mock_frame(ros):
    node = make(ros, mock_hardware=True, strip_type='sk6812_rgbw', initial_color=[255, 255, 255])
    node.update_loop()
    assert node.strip.frame[0] == (0, 0, 0, 255)


def test_node_apa102_missing_spidev(ros, monkeypatch):
    import xpi_actuators.ws2812_driver_node as mod
    from xpi_commons.hardware import HardwareUnavailableError
    monkeypatch.setattr(mod, 'spidev', None)
    with pytest.raises(HardwareUnavailableError, match='spidev'):
        make(ros, strip_type='apa102')


@pytest.mark.parametrize('params,match', [(dict(strip_type='ws2801'), 'strip_type'),
                                          (dict(color_order='RRB'), 'color_order'),
                                          (dict(white_mode='warm'), 'white_mode')])
def test_node_bad_settings(ros, params, match):
    with pytest.raises(ValueError, match=match):
        make(ros, mock_hardware=True, **params)
