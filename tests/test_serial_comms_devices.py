"""Devices behind a serial port or a socket, on scripted fakes: the SIM7600 LTE modem
(AT commands), the u-blox RTK GPS (real UBX frames through pyubx2) and the NTRIP client
(a local TCP caster)."""
import socket
import threading
import time

import pytest
import serial
from std_msgs.msg import String


def pub(node, suffix):
    return next(p for p in node.publishers_ if p.topic.endswith(suffix))


def sub(node, suffix):
    return next(s for s in node.subscriptions_ if s.topic.endswith(suffix))


# --- LTE modem --------------------------------------------------------------------------------

class FakeModem:
    """A SIM7600 AT port: answers each command line from a script."""

    def __init__(self, answers):
        self.answers = answers          # command -> response text
        self.written = []
        self._pending = ''

    def write(self, data):
        text = data.decode(errors='replace')
        self.written.append(text)
        cmd = text.strip()
        self._pending += self.answers.get(cmd, '\r\nOK\r\n' if cmd.startswith('AT') else '')

    def read_all(self):
        out, self._pending = self._pending, ''
        return out.encode()


GPS_FIX = '\r\n+CGPSINFO: 3113.343286,N,12121.234064,W,170824,070900.0,44.5,0.0,0.0\r\n\r\nOK\r\n'


@pytest.fixture
def modem(ros, monkeypatch):
    from xpi_comms import lte_modem_node as mod
    state = {}

    def open_port(port, baud, timeout=None):
        state['port'] = FakeModem(state['answers'])
        return state['port']
    monkeypatch.setattr(serial, 'Serial', open_port)

    def make(answers=None, **params):
        state['answers'] = answers or {}
        ros.OVERRIDES.update(params)
        node = mod.LTEModemNode()
        return node, state['port']
    return make


def test_modem_init_and_poll(modem):
    node, port = modem({
        'AT+CSQ': '\r\n+CSQ: 23,99\r\n\r\nOK\r\n',
        'AT+CNSMOD?': '\r\n+CNSMOD: 0,8\r\n\r\nOK\r\n',
        'AT+CGPSINFO': GPS_FIX,
        'AT+CMGL="REC UNREAD"': '\r\n+CMGL: 1,"REC UNREAD","+15551234567","","24/12/04"\r\nHi\r\n\r\nOK\r\n',
    })
    assert [w.strip() for w in port.written] == ['AT', 'ATE0', 'AT+CMGF=1', 'AT+CGPS=1']
    node.timer_callback()
    assert pub(node, '/rssi').messages[-1].data == 23
    # +CNSMOD: <n>,<stat> is a number: 8 = LTE (the node looked for the text "4G": never published)
    assert pub(node, '/network_type').messages[-1].data == '4G/LTE'
    fix = pub(node, '/gps').messages[-1]
    assert fix.latitude == pytest.approx(31 + 13.343286 / 60)
    assert fix.longitude == pytest.approx(-(121 + 21.234064 / 60))
    assert fix.altitude == pytest.approx(44.5)
    assert '+15551234567' in pub(node, '/sms_received').messages[-1].data
    assert port.written[-1].strip() == 'AT+CMGD=1,1'          # read messages deleted


@pytest.mark.parametrize('stat,name', [(0, 'no service'), (1, '2G/GSM'), (3, '2G/EDGE'),
                                       (7, '3G/HSPA'), (8, '4G/LTE'), (42, 'unknown (42)')])
def test_modem_network_modes(modem, stat, name):
    node, _ = modem({'AT+CNSMOD?': f'\r\n+CNSMOD: 0,{stat}\r\n\r\nOK\r\n'}, enable_gps=False)
    node.timer_callback()
    assert pub(node, '/network_type').messages[-1].data == name


def test_modem_without_gps_fix(modem):
    node, _ = modem({'AT+CGPSINFO': '\r\n+CGPSINFO: ,,,,,,,,\r\n\r\nOK\r\n'})
    node.timer_callback()
    assert pub(node, '/gps').messages == []


def test_modem_sends_sms(modem):
    node, port = modem()
    n = len(port.written)
    sub(node, '/send_sms').callback(String(data='+15551234567:Battery low'))
    # it was 'AT+CMGS virtual "<number>"', which the modem rejects: no SMS was ever sent
    assert port.written[n:] == ['AT+CMGS="+15551234567"\r', 'Battery low\x1a']


@pytest.mark.parametrize('text', [
    '+1555"\rATD+15550000;\r:hi',      # a "number" that ends the command and dials
    'police:hi', ':hi', 'no colon',
])
def test_modem_refuses_bad_numbers(modem, text):
    node, port = modem()
    n = len(port.written)
    sub(node, '/send_sms').callback(String(data=text))
    assert port.written[n:] == []


def test_modem_strips_control_characters(modem):
    node, port = modem()
    sub(node, '/send_sms').callback(String(data='5551234:a\x1ab\x1bc' + 'x' * 300))
    body = port.written[-1]
    assert body.endswith('\x1a') and '\x1b' not in body[:-1] and '\x1a' not in body[:-1]
    assert len(body) == 160 + 1                          # one SMS + Ctrl+Z


def test_modem_missing_port(ros, monkeypatch):
    from xpi_comms import lte_modem_node as mod

    def missing(*a, **k):
        raise OSError('no /dev/ttyUSB2')
    monkeypatch.setattr(serial, 'Serial', missing)
    from xpi_commons.hardware import HardwareUnavailableError
    with pytest.raises(HardwareUnavailableError, match='LTE modem on /dev/ttyUSB2'):
        mod.LTEModemNode()                               # stops instead of running deaf


def test_modem_unplugged_and_back(modem, ros):
    node, port = modem({'AT+CSQ': '\r\n+CSQ: 20,99\r\n\r\nOK\r\n'}, enable_gps=False)
    node.serial._clock = lambda: 1e6                     # retry at once
    first = port

    def gone(*a):
        raise OSError(5, 'Input/output error')
    port.read_all = gone
    node.timer_callback()                                # the port is lost here
    assert not node.serial.connected
    sub(node, '/send_sms').callback(String(data='5551234:hi'))
    assert any('SMS not sent: the modem is disconnected' in r['msg'] for r in ros.LOG)
    node.serial._clock = lambda: 2e6
    node.timer_callback()                                # reopened: set up again, then polled
    assert node.serial.connected and node.serial._ser is not first
    assert 'ATE0\r\n' in node.serial._ser.written and 'AT+CMGF=1\r\n' in node.serial._ser.written
    assert [m.data for m in pub(node, '/rssi').messages][-1] == 20


# --- RTK GPS (u-blox, UBX through pyubx2) -----------------------------------------------------

pyubx2 = pytest.importorskip('pyubx2')


class FakeGpsPort:
    """Bytes from the receiver, then nothing (read returns b'' like a timeout)."""

    def __init__(self, data=b''):
        self.buf = bytearray(data)
        self.written = []
        self.is_open = True
        self.lock = threading.Lock()

    def feed(self, data):
        with self.lock:
            self.buf += data

    def read(self, n=1):
        with self.lock:
            out = bytes(self.buf[:n])
            del self.buf[:n]
        if not out:
            time.sleep(0.002)
        return out

    def write(self, data):
        self.written.append(bytes(data))

    def close(self):
        self.is_open = False


def nav_pvt(**kw):
    vals = dict(lat=55.7558, lon=37.6173, hMSL=156000, fixType=3, carrSoln=2, hAcc=14, vAcc=21,
                gSpeed=1000, headMot=90.0, velD=-200, sAcc=50)
    vals.update(kw)
    return pyubx2.UBXMessage('NAV', 'NAV-PVT', 0, **vals).serialize()


@pytest.fixture
def gps(ros, monkeypatch):
    from xpi_sensors import gps_rtk_node as mod
    port = FakeGpsPort()
    monkeypatch.setattr(serial, 'Serial', lambda *a, **k: port)
    nodes = []

    def make(**params):
        ros.OVERRIDES.update(params)
        node = mod.GpsRtkNode()
        nodes.append(node)
        return node, port
    yield make
    for n in nodes:
        if not n.destroyed:
            n.destroy_node()


def _wait(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.01)
    return cond()


def test_gps_rtk_fix_in_degrees(gps):
    node, port = gps(frequency=10)
    rate = pyubx2.UBXReader.parse(port.written[0])           # CFG-RATE sent at start
    assert rate.identity == 'CFG-RATE' and rate.measRate == 100
    port.feed(nav_pvt())
    assert _wait(lambda: pub(node, '/fix').messages)
    fix = pub(node, '/fix').messages[-1]
    # pyubx2 already gives degrees; the node multiplied by 1e-7 again: 0.0000055 N, 0.0000037 E
    assert fix.latitude == pytest.approx(55.7558, abs=1e-6)
    assert fix.longitude == pytest.approx(37.6173, abs=1e-6)
    assert fix.altitude == pytest.approx(156.0)
    assert fix.position_covariance[0] == pytest.approx(0.014 ** 2)
    assert pub(node, '/rtk_status').messages[-1].data == 3        # RTK fixed
    vel = pub(node, '/vel').messages[-1].twist.twist.linear
    # 1 m/s heading 90 deg (east): x = east, y = north; it was a heading of 0.0009 deg (north)
    assert (vel.x, vel.y, vel.z) == pytest.approx((1.0, 0.0, 0.2), abs=1e-6)


@pytest.mark.parametrize('carr,fix_type,status', [(1, 3, 2), (0, 3, 1), (0, 2, 0), (0, 0, 0)])
def test_gps_rtk_status(gps, carr, fix_type, status):
    node, port = gps()
    port.feed(nav_pvt(carrSoln=carr, fixType=fix_type))
    assert _wait(lambda: pub(node, '/rtk_status').messages)
    assert pub(node, '/rtk_status').messages[-1].data == status


def test_gps_rtk_survives_garbage_and_injects_corrections(gps):
    node, port = gps()
    port.feed(b'\x00\xff garbage $GPGGA,bad*00\r\n' + nav_pvt(lat=-33.8688, lon=151.2093))
    assert _wait(lambda: pub(node, '/fix').messages)
    assert pub(node, '/fix').messages[-1].latitude == pytest.approx(-33.8688, abs=1e-6)
    sub(node, '/rtk/corrections').callback(String(data='d300aa55'))
    assert port.written[-1] == bytes.fromhex('d300aa55')


def test_gps_rtk_stops_its_thread(gps):
    node, _ = gps()
    node.destroy_node()
    assert not node.thread.is_alive()


# --- NTRIP client (a local caster) ------------------------------------------------------------

class Caster:
    """A one-shot NTRIP caster on localhost: answers with `head` and streams `chunks`."""

    def __init__(self, head=b'ICY 200 OK\r\n\r\n', chunks=(b'\xd3\x00\x13RTCM',), hold=True):
        self.srv = socket.socket()
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(4)
        self.port = self.srv.getsockname()[1]
        self.requests = []
        self.head, self.chunks, self.hold = head, chunks, hold
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self):
        self.srv.settimeout(5.0)
        try:
            conn, _ = self.srv.accept()
        except OSError:
            return
        with conn:
            data = b''
            while b'\r\n\r\n' not in data:
                data += conn.recv(1024)
            self.requests.append(data.decode())
            conn.sendall(self.head)
            for c in self.chunks:
                conn.sendall(c)
            if self.hold:
                time.sleep(3.0)          # keep the stream open: the client must not wait for it

    def close(self):
        self.srv.close()


@pytest.fixture
def ntrip(ros):
    from xpi_sensors.ntrip_client_node import NtripClientNode
    nodes = []

    def make(caster, **params):
        ros.OVERRIDES.update(dict(host='127.0.0.1', port=caster.port, mountpoint='MOUNT1',
                                  user='rover', password='s3cret'), **params)
        node = NtripClientNode()
        node.reconnect_delay_s = 0.05
        nodes.append(node)
        return node
    yield make
    for n in nodes:
        if not n.destroyed:
            n.destroy_node()


def test_ntrip_streams_corrections_as_hex(ntrip):
    caster = Caster(head=b'ICY 200 OK\r\n\r\n\xd3\x00', chunks=(b'\x13RTCM',))
    node = ntrip(caster)
    corr = pub(node, '/rtk/corrections')
    assert _wait(lambda: ''.join(m.data for m in corr.messages) == 'd300135254434d')
    req = caster.requests[0]
    assert req.startswith('GET /MOUNT1 HTTP/1.0\r\n')
    assert 'Authorization: Basic cm92ZXI6czNjcmV0' in req          # rover:s3cret
    t = time.monotonic()
    node.destroy_node()                                           # the caster still streams
    assert time.monotonic() - t < 1.5 and not node.thread.is_alive()
    caster.close()


def test_ntrip_refused_mountpoint_retries(ros, ntrip):
    caster = Caster(head=b'HTTP/1.0 401 Unauthorized\r\n\r\n', chunks=(), hold=False)
    node = ntrip(caster)
    assert _wait(lambda: any('401 Unauthorized' in r['msg'] for r in ros.LOG))
    assert pub(node, '/rtk/corrections').messages == []
    node.destroy_node()
    caster.close()


def test_ntrip_without_mountpoint_does_nothing(ros, ntrip):
    caster = Caster(hold=False)
    node = ntrip(caster, mountpoint='')
    assert node.thread is None
    assert any('Mountpoint not set' in r['msg'] for r in ros.LOG)
    node.destroy_node()
    caster.close()


def test_ntrip_caster_down(ros, ntrip):
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()                                                     # nothing listens there
    node = ntrip(type('C', (), {'port': port})())
    assert _wait(lambda: any('NTRIP connection error' in r['msg'] for r in ros.LOG))
    node.destroy_node()
    assert not node.thread.is_alive()
