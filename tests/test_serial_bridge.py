"""serial_bridge_node: text lines / raw bytes between a serial port and ROS topics."""
import threading
import time

import pytest
import serial
from std_msgs.msg import String, UInt8MultiArray

_sleep = time.sleep


def wait_until(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        _sleep(0.005)
    return cond()


class FakePort:
    def __init__(self):
        self.lines = []
        self.raw = bytearray()
        self.written = []
        self.is_open = True
        self.dead = False
        self.fail_write = False
        self.lock = threading.Lock()

    def _check(self):
        if self.dead:
            raise serial.SerialException('device reports readiness to read but returned no data')

    def readline(self):
        self._check()
        with self.lock:
            if self.lines:
                return self.lines.pop(0)
        _sleep(0.002)                                # a read that timed out
        return b''

    @property
    def in_waiting(self):
        self._check()
        return len(self.raw)

    def read(self, n):
        with self.lock:
            out, self.raw = bytes(self.raw[:n]), self.raw[n:]
        return out

    def write(self, data):
        if self.fail_write:
            raise serial.SerialException('write failed')
        self.written.append(bytes(data))
        return len(data)

    def close(self):
        self.is_open = False


class Device:
    def __init__(self, present=True):
        self.present = present
        self.ports = []

    def open(self, port=None, baudrate=None, timeout=None):
        if not self.present:
            raise serial.SerialException(f'[Errno 2] could not open port {port}')
        p = FakePort()
        self.ports.append(p)
        return p


@pytest.fixture
def bridge(ros, monkeypatch):
    from xpi_comms.serial_bridge_node import SerialBridgeNode
    nodes = []
    monkeypatch.setitem(ros._context, 'ok', True)       # the read loop runs while rclpy.ok()

    def make(device=None, **params):
        device = device or Device()
        monkeypatch.setattr(serial, 'Serial', device.open)
        ros.OVERRIDES.update(params)
        node = SerialBridgeNode()
        nodes.append(node)
        return node, device
    yield make
    for n in nodes:
        n.running = False
        n.read_thread.join(2)


def test_text_lines(bridge):
    node, dev = bridge()
    dev.ports[0].lines += [b'hello\r\n', b'\r\n', 'temp=21\n'.encode()]
    assert wait_until(lambda: len(node.pub_rx.messages) == 2)
    assert [m.data for m in node.pub_rx.messages] == ['hello', 'temp=21']   # empty line skipped


def test_text_non_utf8_is_logged(bridge, ros):
    node, dev = bridge()
    dev.ports[0].lines.append(b'\xff\xfe\n')
    assert wait_until(lambda: any('non-UTF-8' in r['msg'] for r in ros.LOG))
    assert node.pub_rx.messages == []


def test_text_tx_adds_a_newline(bridge):
    node, dev = bridge()
    node._tx_text_callback(String(data='G1 X10'))
    node._tx_text_callback(String(data='M114\n'))
    assert dev.ports[0].written == [b'G1 X10\n', b'M114\n']


def test_binary_mode(bridge):
    node, dev = bridge(mode='BINARY')
    dev.ports[0].raw += bytes([0xA5, 0x00, 0xFF])
    assert wait_until(lambda: node.pub_rx.messages)
    assert list(node.pub_rx.messages[0].data) == [0xA5, 0x00, 0xFF]
    node._tx_binary_callback(UInt8MultiArray(data=[1, 2, 255]))
    assert dev.ports[0].written == [bytes([1, 2, 255])]


def test_write_errors_are_logged(bridge, ros):
    node, dev = bridge()
    dev.ports[0].fail_write = True
    node._tx_text_callback(String(data='x'))
    assert any('Failed to write text' in r['msg'] for r in ros.LOG)


def test_bad_mode(bridge):
    with pytest.raises(ValueError, match='mode'):
        bridge(mode='hex')


def test_port_appears_after_start(bridge, ros):
    dev = Device(present=False)
    node, _ = bridge(dev)
    assert node.serial_conn is None
    node._tx_text_callback(String(data='dropped'))              # no port: nothing, no crash
    dev.present = True
    assert wait_until(lambda: node.serial_conn is not None)
    assert any('Reconnected to /dev/ttyUSB0' in r['msg'] for r in ros.LOG)


def test_unplugged_port_is_reopened(bridge, ros):
    node, dev = bridge()
    first = dev.ports[0]
    first.dead = True                                            # USB unplugged
    assert wait_until(lambda: len(dev.ports) == 2)
    assert not first.is_open
    dev.ports[1].lines.append(b'back\n')
    assert wait_until(lambda: [m.data for m in node.pub_rx.messages] == ['back'])


def test_closed_on_shutdown(bridge):
    node, dev = bridge()
    node.destroy_node()
    assert not node.running and not dev.ports[0].is_open
