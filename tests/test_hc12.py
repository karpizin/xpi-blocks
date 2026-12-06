"""hc12_node: transparent radio link over a serial port, AT commands with the SET pin."""
import pytest
from std_msgs.msg import String

from xpi_commons.hardware import HardwareUnavailableError

pytest.importorskip('gpiozero')


class FakePort:
    def __init__(self, node_ref):
        self.node_ref = node_ref
        self.rx = bytearray()
        self.written = []           # (bytes, SET pin active?)
        self.answer = b''
        self.fail_write = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n=1):
        out, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return out

    def write(self, data):
        if self.fail_write:
            raise OSError(5, 'Input/output error')
        node = self.node_ref.get('node')
        self.written.append((bytes(data), bool(node and node.set_pin.value)))
        if data.startswith(b'AT'):
            self.rx += self.answer
        return len(data)

    def close(self):
        pass


@pytest.fixture
def hc12(ros, monkeypatch):
    import serial
    from gpiozero import Device

    from xpi_comms.hc12_node import HC12Node
    ref = {}
    port = FakePort(ref)
    monkeypatch.setattr(serial, 'Serial', lambda *a, **k: port)
    ros.OVERRIDES.update(use_mock=True, set_pin=27)
    node = HC12Node()
    ref['node'] = node
    yield node, port
    node.set_pin.close()
    Device.pin_factory = None


def test_tx_goes_out_in_data_mode(hc12):
    node, port = hc12
    node.tx_callback(String(data='hello rover'))
    assert port.written == [(b'hello rover', False)]          # SET pin released: data mode


def test_rx_is_published(hc12):
    node, port = hc12
    node.read_serial()
    assert node.rx_pub.messages == []
    port.rx += 'telemetry 42\n'.encode() + b'\xff'              # a broken byte is dropped
    node.read_serial()
    assert [m.data for m in node.rx_pub.messages] == ['telemetry 42\n']


def test_at_command_uses_the_set_pin(hc12):
    node, port = hc12
    port.answer = b'OK+B9600\r\n'
    node.at_callback(String(data=' AT+RB '))
    assert port.written == [(b'AT+RB', True)]                  # sent with SET pulled low
    assert not node.set_pin.value                               # and back in data mode
    assert [m.data for m in node.at_resp_pub.messages] == ['OK+B9600']


def test_not_an_at_command(hc12, ros):
    node, port = hc12
    node.at_callback(String(data='hello'))
    assert port.written == [] and node.at_resp_pub.messages == []
    assert any('Invalid AT command' in r['msg'] for r in ros.LOG)


def test_tx_error_is_logged(hc12, ros):
    node, port = hc12
    port.fail_write = True
    node.tx_callback(String(data='x'))                          # the port is lost: dropped
    assert node.ser.connected is False
    assert any('serial port lost' in r['msg'] for r in ros.LOG)


def test_missing_port_stops_the_node(ros, monkeypatch):
    import serial

    from xpi_comms.hc12_node import HC12Node

    def missing(*a, **k):
        raise serial.SerialException('[Errno 2] could not open port /dev/ttyS0')
    monkeypatch.setattr(serial, 'Serial', missing)
    with pytest.raises(HardwareUnavailableError, match='HC-12 on /dev/ttyS0'):
        HC12Node()
