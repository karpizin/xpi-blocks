"""modbus_rtu_node: polls holding/input registers from a JSON map and publishes them as JSON."""
import json

import pytest

from xpi_commons.hardware import HardwareUnavailableError

pytest.importorskip('minimalmodbus')

MAP = [{'name': 'moisture', 'register': 0, 'scale': 0.1},
       {'name': 'temperature', 'register': 1, 'decimals': 1, 'signed': True, 'function_code': 4},
       {'name': 'relay', 'register': 7}]


class FakeInstrument:
    def __init__(self, port, slave):
        self.port, self.slave = port, slave
        self.serial = type('S', (), {})()
        self.regs = {(0, 3): 254, (1, 4): -3.5, (7, 3): 1}
        self.calls = []

    def read_register(self, addr, decimals, functioncode=3, signed=False):
        self.calls.append((addr, decimals, functioncode, signed))
        if (addr, functioncode) not in self.regs:
            raise IOError('No communication with the instrument (no answer)')
        return self.regs[(addr, functioncode)]


@pytest.fixture
def modbus(ros, monkeypatch):
    from xpi_comms import modbus_rtu_node as mod

    def make(reg_map=MAP, instrument=FakeInstrument, **params):
        monkeypatch.setattr(mod.minimalmodbus, 'Instrument', instrument)
        ros.OVERRIDES.update(register_map=json.dumps(reg_map) if not isinstance(reg_map, str) else reg_map,
                             **params)
        return mod.ModbusRTUNode()
    return make


def test_serial_settings(modbus):
    import minimalmodbus
    node = modbus(port='/dev/ttyAMA0', baudrate=19200, slave_address=5)
    inst = node.instrument
    assert (inst.port, inst.slave) == ('/dev/ttyAMA0', 5)
    assert inst.serial.baudrate == 19200 and inst.serial.timeout == 0.5
    assert inst.mode == minimalmodbus.MODE_RTU and inst.clear_buffers_before_each_transaction


def test_poll_publishes_scaled_values(modbus):
    node = modbus()
    node.timer_callback()
    data = json.loads(node.data_pub.messages[-1].data)
    assert data == {'moisture': pytest.approx(25.4), 'temperature': -3.5, 'relay': 1.0}
    assert node.instrument.calls == [(0, 0, 3, False), (1, 1, 4, True), (7, 0, 3, False)]


def test_a_register_that_does_not_answer_is_null(modbus, ros):
    node = modbus()
    del node.instrument.regs[(7, 3)]
    node.timer_callback()
    assert json.loads(node.data_pub.messages[-1].data)['relay'] is None
    assert any('Modbus Read Error (relay)' in r['msg'] for r in ros.LOG)


@pytest.mark.parametrize('reg_map,match', [('[{"name": "x", "register": 0', 'not valid JSON'),
                                           ('{"register": 0}', 'JSON list'),
                                           ('[{"name": "x"}]', 'JSON list')])
def test_bad_register_map_stops_the_node(modbus, reg_map, match):
    with pytest.raises(ValueError, match=match):
        modbus(reg_map)


def test_empty_map_warns(modbus, ros):
    modbus([])
    assert any('register_map is empty' in r['msg'] for r in ros.LOG)


def test_bad_rate(modbus):
    with pytest.raises(ValueError, match='polling_rate'):
        modbus(polling_rate=0.0)


def test_missing_port_stops_the_node(modbus):
    import serial

    def missing(port, slave):
        raise serial.SerialException(f'could not open port {port}: No such file or directory')
    with pytest.raises(HardwareUnavailableError, match='Modbus RTU on /dev/ttyUSB0'):
        modbus(instrument=missing)
