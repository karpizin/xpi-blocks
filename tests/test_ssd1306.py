"""ssd1306_node: text and 1-bit bitmaps on an I2C OLED (luma.oled), mock mode, missing display."""
import importlib
import sys

import pytest
from std_msgs.msg import Int8MultiArray, String

from xpi_commons.hardware import HardwareUnavailableError


class FakeOLED:
    """Stands in for a luma device class; records what the node does with it."""
    made = []

    def __init__(self, serial, width, height, rotate=0):
        self.serial, self.width, self.height, self.rotate = serial, width, height, rotate
        self.clears, self.images = 0, []
        FakeOLED.made.append(self)

    def clear(self):
        self.clears += 1

    def display(self, image):
        self.images.append(image)


class FakeDraw:
    def __init__(self, texts):
        self.texts = texts

    def text(self, xy, text, fill=None, font=None):
        self.texts.append((xy, text, fill))


@pytest.fixture
def oled(ros, monkeypatch):
    mod = importlib.import_module('xpi_actuators.ssd1306_node')
    FakeOLED.made = []
    texts = []

    class FakeCanvas:
        def __init__(self, device):
            self.device = device

        def __enter__(self):
            return FakeDraw(texts)

        def __exit__(self, *exc):
            self.device.images.append(('canvas', texts[-1][1] if texts else None))

    monkeypatch.setattr(mod, 'canvas', FakeCanvas)
    monkeypatch.setattr(mod, 'ssd1306', FakeOLED)
    monkeypatch.setattr(mod, 'i2c', lambda **kw: kw)
    monkeypatch.setattr(mod, 'OLED_RESOLUTIONS', {'128x64': FakeOLED, '128x32': FakeOLED})

    def make(**params):
        ros.OVERRIDES.update(params)
        node = mod.SSD1306Node()
        return node, node.oled_device, texts
    return make


def test_default_text_on_start(oled):
    node, dev, texts = oled(default_text='Hello', i2c_address=0x3D, rotation=2, height=32)
    assert texts == [((0, 0), 'Hello', 'white')]
    assert (dev.width, dev.height, dev.rotate) == (128, 32, 2)
    assert dev.serial['address'] == 0x3D and dev.serial['port'] == 1
    assert dev.clears == 2                                    # once at init, once before the text


def test_text_topic(oled):
    node, dev, texts = oled()
    node.display_text_callback(String(data='IP 10.0.0.7'))
    assert texts[-1][1] == 'IP 10.0.0.7'
    assert dev.images[-1] == ('canvas', 'IP 10.0.0.7')


def test_bitmap(oled):
    pytest.importorskip('PIL')
    node, dev, _ = oled(width=8, height=4)
    data = [0] * 32
    data[0] = data[9] = data[31] = 1                          # (0,0) (1,1) (7,3)
    node.display_bitmap_callback(Int8MultiArray(data=data))
    image = dev.images[-1]
    assert image.size == (8, 4) and image.mode == '1'
    lit = {(x, y) for y in range(4) for x in range(8) if image.getpixel((x, y))}
    assert lit == {(0, 0), (1, 1), (7, 3)}


def test_bitmap_of_the_wrong_size_is_ignored(oled, ros):
    node, dev, _ = oled(width=8, height=4)
    n = len(dev.images)
    node.display_bitmap_callback(Int8MultiArray(data=[1] * 31))
    assert len(dev.images) == n
    assert any('expected 32' in r['msg'] for r in ros.LOG)


def test_cleared_on_shutdown(oled):
    node, dev, _ = oled()
    before = dev.clears
    node.destroy_node()
    assert dev.clears == before + 1


def test_missing_display_stops_the_node(oled, monkeypatch):
    mod = sys.modules['xpi_actuators.ssd1306_node']

    def nack(**kw):
        raise OSError(121, 'Remote I/O error')
    monkeypatch.setattr(mod, 'OLED_RESOLUTIONS', {'128x64': lambda *a, **k: nack()})
    with pytest.raises(HardwareUnavailableError, match='SSD1306 OLED: .*Remote I/O error'):
        oled()


def test_mock_mode(oled):
    node, dev, texts = oled(mock_hardware=True, default_text='sim')
    assert isinstance(dev, FakeOLED) and texts[-1][1] == 'sim'


def test_mock_mode_with_real_luma(ros):
    """The real luma driver on the mock bus: the whole render path runs."""
    pytest.importorskip('luma.oled')
    mod = importlib.import_module('xpi_actuators.ssd1306_node')
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.SSD1306Node()
    node.display_text_callback(String(data='real luma'))
    node.display_bitmap_callback(Int8MultiArray(data=[1] * (128 * 64)))
    node.destroy_node()


def test_without_luma(ros, monkeypatch):
    """luma.oled not installed: the module still imports; mock mode works without it."""
    for name in ('luma', 'luma.core', 'luma.core.interface', 'luma.core.interface.serial',
                 'luma.core.render', 'luma.oled', 'luma.oled.device'):
        monkeypatch.setitem(sys.modules, name, None)
    sys.modules.pop('xpi_actuators.ssd1306_node', None)
    try:
        mod = importlib.import_module('xpi_actuators.ssd1306_node')
        ros.OVERRIDES.update(mock_hardware=True, width=4, height=2)
        node = mod.SSD1306Node()
        node.display_text_callback(String(data='x'))
        node.display_bitmap_callback(Int8MultiArray(data=[1, 0, 1, 0, 0, 1, 0, 1]))
        node.destroy_node()
    finally:
        sys.modules.pop('xpi_actuators.ssd1306_node', None)
