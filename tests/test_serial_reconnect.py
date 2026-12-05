"""ReconnectingSerial: a USB-serial adapter unplugged and plugged in again comes back."""
import pytest

from xpi_commons.serial_port import ReconnectingSerial


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakePort:
    def __init__(self, data=b''):
        self.data = bytearray(data)
        self.written = []
        self.closed = False
        self.dead = False
        self.is_open = True

    def _check(self):
        if self.dead:
            raise OSError(5, 'Input/output error')

    @property
    def in_waiting(self):
        self._check()
        return len(self.data)

    def read(self, n=1):
        self._check()
        out, self.data = bytes(self.data[:n]), self.data[n:]
        return out

    def readline(self):
        self._check()
        i = self.data.find(b'\n')
        return self.read(i + 1 if i >= 0 else len(self.data))

    def write(self, data):
        self._check()
        self.written.append(bytes(data))
        return len(data)

    def reset_input_buffer(self):
        self._check()
        self.data.clear()

    def close(self):
        self.closed = True
        self.is_open = False


class Device:
    """The /dev/ttyUSB0 node: present or not; each open gives a new FakePort."""

    def __init__(self):
        self.present = True
        self.ports = []
        self.opens = []

    def open(self, port, baudrate, **kwargs):
        self.opens.append((port, baudrate, kwargs))
        if not self.present:
            raise OSError(2, f'could not open port {port}: No such file or directory')
        p = FakePort()
        self.ports.append(p)
        return p


class Log:
    def __init__(self):
        self.records = []

    def warning(self, m):
        self.records.append(('warning', m))

    def info(self, m):
        self.records.append(('info', m))


@pytest.fixture
def dev():
    return Device()


def make(dev, **kw):
    clock, sleeps, log = Clock(), [], Log()
    s = ReconnectingSerial('/dev/ttyUSB0', 115200, opener=dev.open, clock=clock, sleep=sleeps.append,
                           logger=log, **kw)
    return s, clock, sleeps, log


def test_missing_at_start_raises(dev):
    dev.present = False
    with pytest.raises(OSError):
        make(dev)


def test_passes_data_through(dev):
    s, *_ = make(dev, timeout=0)
    dev.ports[0].data += b'$GPGGA\n'
    assert s.in_waiting == 7 and s.readline() == b'$GPGGA\n'
    assert s.write(b'AT\r') == 3 and dev.ports[0].written == [b'AT\r']
    assert dev.opens[0] == ('/dev/ttyUSB0', 115200, {'timeout': 0})


def test_unplug_and_replug(dev):
    s, clock, sleeps, log = make(dev, timeout=0.1)
    first = dev.ports[0]
    first.dead = True
    dev.present = False
    assert s.read(10) == b''                      # the error is the unplug
    assert first.closed and not s.connected and not s.is_open
    assert [lvl for lvl, _ in log.records] == ['warning']
    assert 'serial port lost' in log.records[0][1]

    assert s.read(10) == b'' and s.in_waiting == 0 and s.write(b'x') == 0
    assert sleeps == [0.1]                        # a read while away waits like a timeout
    clock.t += 1.0
    assert s.read(10) == b''                      # tried, still away
    assert len(dev.opens) == 2
    assert s.read(10) == b''                      # not again before retry_period
    assert len(dev.opens) == 2

    dev.present = True
    clock.t += 1.0
    dev_next = []
    s.on_reconnect = lambda port: dev_next.append(port)
    assert s.in_waiting == 0                      # reopened
    assert s.connected and s.reconnects == 1 and dev_next == [s]
    dev.ports[-1].data += b'ok'
    assert s.read(2) == b'ok'
    assert log.records[-1] == ('info', '/dev/ttyUSB0: serial port reconnected')
    assert len([r for r in log.records if r[0] == 'warning']) == 1     # one warning per loss


def test_failed_setup_after_reconnect_is_a_loss(dev):
    calls = []

    def setup(port):
        calls.append(port)
        if len(calls) == 1:
            raise OSError('no answer to the configuration')
    s, clock, _, log = make(dev, timeout=0, on_reconnect=setup)
    dev.ports[0].dead = True
    s.read()
    clock.t += 1.0
    assert s.read() == b'' and not s.connected and len(calls) == 1
    clock.t += 1.0
    s.read()
    assert s.connected and len(calls) == 2


def test_close_stops_reconnecting(dev):
    s, clock, _, _ = make(dev, timeout=0)
    s.close()
    assert dev.ports[0].closed
    clock.t += 10
    assert s.read() == b'' and len(dev.opens) == 1


def test_other_attributes_go_to_the_port(dev):
    s, *_ = make(dev)
    dev.ports[0].baud_extra = 7
    assert s.baud_extra == 7
    dev.ports[0].dead = True
    s.read()
    with pytest.raises(AttributeError, match='not connected'):
        s.baud_extra


# ---- nodes ----------------------------------------------------------------------------------

def test_gps_node_survives_unplug(ros, monkeypatch, dev):
    import serial
    from xpi_sensors import gps_node as mod
    monkeypatch.setattr(serial, 'Serial', dev.open)
    node = mod.GPSNode()
    clock = Clock()
    node.ser._clock = clock
    dev.ports[0].dead = True
    node.timer_callback()
    assert not node.ser.connected
    clock.t += 2.0
    node.timer_callback()                              # reopened
    assert node.ser.connected and len(dev.ports) == 2
    dev.ports[1].data += (b'$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n')
    node.timer_callback()
    assert node.fix_pub.messages


def test_pms5003_resting_sensor_put_back_to_sleep(ros, monkeypatch, dev):
    import serial
    from xpi_sensors import pms5003_node as mod
    monkeypatch.setattr(serial, 'Serial', dev.open)
    ros.OVERRIDES.update(measure_interval=600.0)
    node = mod.PMS5003Node()
    node.state = 'sleep'
    clock = Clock()
    node.serial._clock = clock
    dev.ports[0].dead = True
    node.serial.read(1)
    clock.t += 2.0
    node.serial.in_waiting
    assert dev.ports[1].written == [mod.command(mod.CMD_SLEEP, 0)]     # a replugged sensor wakes up
