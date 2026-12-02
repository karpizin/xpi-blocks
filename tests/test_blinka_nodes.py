"""Blinka-based nodes: missing hardware, bus selection, and the specific fixes."""
import sys
import types

import pytest

from xpi_commons.hardware import HardwareUnavailableError


@pytest.fixture
def blinka(monkeypatch):
    """xpi_commons.i2c_helper.blinka_i2c records the bus it was asked for."""
    import xpi_commons.i2c_helper as helper
    buses = []
    monkeypatch.setattr(helper, 'blinka_i2c', lambda bus=1: buses.append(bus) or f'i2c-{bus}')
    return buses


def fake_module(monkeypatch, name, **attrs):
    mod = types.SimpleNamespace(**attrs)
    monkeypatch.setitem(sys.modules, name, mod)
    return mod


def test_ccs811_gives_up_instead_of_waiting_forever(ros, monkeypatch, blinka):
    import xpi_sensors.ccs811_node as mod

    class NeverReady:
        data_ready = False

        def __init__(self, i2c, address):
            self.args = (i2c, address)
    fake_module(monkeypatch, 'adafruit_ccs811', CCS811=NeverReady)
    monkeypatch.setattr(mod, 'READY_TIMEOUT', 0.2)
    monkeypatch.setattr(mod, 'blinka_i2c', lambda bus: f'i2c-{bus}')
    ros.OVERRIDES.update(i2c_bus=3, i2c_address=0x5B)
    with pytest.raises(HardwareUnavailableError):
        mod.CCS811Node()
    assert any('0x5B on I2C bus 3' in r['msg'] and 'no data within' in r['msg'] for r in ros.LOG)


def test_eeprom_passes_max_size(ros, monkeypatch):
    import xpi_commons.eeprom_node as mod
    seen = {}

    def eeprom_i2c(i2c, address, max_size):
        seen.update(i2c=i2c, address=address, max_size=max_size)
        return bytearray(max_size)
    fake_module(monkeypatch, 'adafruit_24lc32', EEPROM_I2C=eeprom_i2c)
    monkeypatch.setattr(mod, 'blinka_i2c', lambda bus: f'i2c-{bus}')
    ros.OVERRIDES.update(size=4096, i2c_bus=4)
    node = mod.EEPROMNode()
    assert seen == {'i2c': 'i2c-4', 'address': 0x50, 'max_size': 4096}
    assert node.read_block(0, 2) == bytearray(2)


def test_eeprom_mock_write_read(ros):
    from std_msgs.msg import UInt8MultiArray

    import xpi_commons.eeprom_node as mod
    ros.OVERRIDES.update(mock_hardware=True, size=1024)
    node = mod.EEPROMNode()
    assert node.read_block(0x10, 2) == b'\xff\xff'
    node._write_callback(UInt8MultiArray(data=[0x00, 0x10, 7, 8]))
    assert node.read_block(0x10, 2) == b'\x07\x08'


def test_htu21d_honours_the_bus(ros, monkeypatch):
    import xpi_sensors.htu21d_node as mod
    fake_module(monkeypatch, 'adafruit_htu21d', HTU21D=lambda i2c: types.SimpleNamespace(i2c=i2c))
    monkeypatch.setattr(mod, 'blinka_i2c', lambda bus: f'i2c-{bus}')
    ros.OVERRIDES.update(i2c_bus=3)
    assert mod.HTU21DNode().sensor.i2c == 'i2c-3'


def test_tsl2591_saturated_is_not_darkness(ros):
    import xpi_sensors.tsl2591_node as mod
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.TSL2591Node()
    node.sensor = types.SimpleNamespace(lux=None, infrared=37000, visible=60000)
    node.timer_callback()
    assert not node.lux_pub.messages
    assert any('saturated' in r['msg'] for r in ros.LOG)


@pytest.mark.parametrize('module, cls, params, match', [
    ('xpi_sensors.tsl2591_node', 'TSL2591Node', {'gain': 'HUGE'}, 'gain'),
    ('xpi_sensors.tsl2591_node', 'TSL2591Node', {'integration_time': '50MS'}, 'integration_time'),
    ('xpi_actuators.tft_display_node', 'TFTDisplayNode', {'display_type': 'ILI9341'}, 'display_type'),
    ('xpi_actuators.mcp4725_node', 'MCP4725Node', {'vcc': 0.0}, 'vcc'),
])
def test_invalid_parameters_are_errors(ros, module, cls, params, match):
    import importlib
    ros.OVERRIDES.update(mock_hardware=True, **params)
    with pytest.raises(ValueError, match=match):
        getattr(importlib.import_module(module), cls)()


def test_tft_mock_draws(ros):
    from std_msgs.msg import String

    from xpi_actuators.tft_display_node import TFTDisplayNode
    ros.OVERRIDES.update(mock_hardware=True)
    node = TFTDisplayNode()
    node._text_callback(String(data='hello\nworld'))
    assert node.display.last_image.size == (240, 240)


def test_nfc_mock_tag(ros):
    from xpi_sensors.nfc_reader_node import NFCReaderNode
    ros.OVERRIDES.update(mock_hardware=True)
    node = NFCReaderNode()
    node.pn532.t0 = 0.0
    node.pn532.read_passive_target = lambda timeout=1.0: node.pn532.UID
    node.timer_callback()
    assert node.uid_pub.messages[-1].data == '4A 3C 1D 92'
