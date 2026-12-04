"""RC and gamepad inputs: CRSF frames, CRC, failsafe and port loss; RC interpreter and joy
mapper (deadzone, expo, mixing, switches) and the stop when the signal is lost."""
import math

import pytest
from sensor_msgs.msg import Joy

# ---------------------------------------------------------------- CRSF
SYNC = 0xC8


def crc8_dvb_s2(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frame(ftype, payload):
    body = bytes([ftype]) + bytes(payload)
    return bytes([SYNC, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])


def rc_frame(channels):
    """16 x 11-bit channels, little-endian, LSB first (CRSF RC_CHANNELS_PACKED)."""
    bits = 0
    for i, ch in enumerate(channels):
        bits |= (ch & 0x7FF) << (11 * i)
    return frame(0x16, bits.to_bytes(22, 'little'))


def link_stats(lq):
    return frame(0x14, [80, 80, lq, 10, 0, 4, 2, 90, lq, 8])


class Port:
    def __init__(self):
        self.data, self.is_open, self.opens = bytearray(), True, 0

    @property
    def in_waiting(self):
        if not self.is_open:
            import serial
            raise serial.SerialException('device disconnected')
        return len(self.data)

    def read(self, n):
        chunk, self.data[:] = bytes(self.data[:n]), self.data[n:]
        return chunk

    def open(self):
        self.opens += 1
        self.is_open = True

    def close(self):
        self.is_open = False


@pytest.fixture
def crsf(ros):
    from xpi_inputs.crsf_receiver_node import CrsfReceiverNode
    ros.OVERRIDES.update(mock_hardware=True)
    node = CrsfReceiverNode()
    node.mock_mode, node.ser = False, Port()     # the real parsing path on a fake port

    def feed(data):
        node.ser.data += data
        node.timer_callback()
        return node.joy_publisher.messages
    return node, feed


def test_crc_reference_vector(crsf):
    node, _ = crsf
    assert crc8_dvb_s2(b'123456789') == 0xBC            # CRC-8/DVB-S2 check value
    assert node._crc8_poly(b'123456789') == 0xBC


def test_rc_channels_decoded_and_normalized(crsf):
    node, feed = crsf
    raw = [172, 992, 1811, 500, 1500, 0, 2047, 1234, 172, 992, 1811, 600, 700, 800, 900, 1000]
    msgs = feed(rc_frame(raw))
    axes = msgs[-1].axes
    assert len(axes) == 16
    expected = [max(-1.0, min(1.0, (v - 992) / 819)) for v in raw]
    assert axes == pytest.approx(expected)
    assert axes[0] == pytest.approx(-1.0012, abs=1e-3) or axes[0] == -1.0
    assert axes[5] == -1.0 and axes[6] == 1.0                     # out-of-range raw clamped


def test_resync_and_bad_crc(crsf, ros):
    node, feed = crsf
    good = rc_frame([992] * 16)
    bad = bytearray(rc_frame([1811] * 16))
    bad[-1] ^= 0xFF
    msgs = feed(b'\x00\x13\xC8' + bytes(bad) + good[:10])         # noise, a stray sync, bad CRC, half a frame
    assert len(msgs) == 0
    msgs = feed(good[10:])
    assert len(msgs) == 1 and msgs[-1].axes == pytest.approx([0.0] * 16)
    assert any('CRC mismatch' in r['msg'] for r in ros.LOG)


def test_frame_split_over_reads_and_other_types(crsf):
    node, feed = crsf
    data = frame(0x08, [1, 2, 3]) + rc_frame([1811] * 16)          # battery frame first: ignored
    for i in range(0, len(data), 5):
        feed(data[i:i + 5])
    assert len(node.joy_publisher.messages) == 1


def test_failsafe_link_quality_zero_stops_publishing(crsf, ros):
    """A receiver in failsafe may keep sending (held) channels; LQ 0 must stop the Joy stream."""
    node, feed = crsf
    feed(link_stats(100) + rc_frame([1811] * 16))
    assert len(node.joy_publisher.messages) == 1
    feed(link_stats(0) + rc_frame([1811] * 16) + rc_frame([1811] * 16))
    assert len(node.joy_publisher.messages) == 1                   # held sticks not published
    assert any('link lost' in r['msg'] for r in ros.LOG)
    feed(link_stats(87) + rc_frame([992] * 16))
    assert len(node.joy_publisher.messages) == 2
    assert any('link back (LQ 87 %)' in r['msg'] for r in ros.LOG)


def test_signal_lost_logged_once(crsf, ros, monkeypatch):
    import xpi_inputs.crsf_receiver_node as mod
    node, feed = crsf
    now = [1000.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: now[0])
    feed(rc_frame([992] * 16))
    now[0] += 1.0
    node.timer_callback()
    node.timer_callback()
    assert sum('signal lost' in r['msg'] for r in ros.LOG) == 1
    feed(rc_frame([992] * 16))
    assert any('signal back' in r['msg'] for r in ros.LOG)


def test_port_lost_and_reopened(crsf, monkeypatch):
    import xpi_inputs.crsf_receiver_node as mod
    node, feed = crsf
    now = [50.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: now[0])
    node.ser.is_open = False
    node.ser.close = lambda: setattr(node.ser, 'is_open', False)
    node.timer_callback()                                           # reopens
    assert node.ser.opens == 1 and node.ser.is_open
    node.ser.is_open = False
    node.timer_callback()                                           # within 1 s: no second try
    assert node.ser.opens == 1
    now[0] += 1.5
    feed(rc_frame([992] * 16))
    assert node.ser.opens == 2 and node.joy_publisher.messages


# ---------------------------------------------------------------- RC interpreter
def joy(*axes):
    m = Joy()
    m.axes = [float(a) for a in axes]
    return m


@pytest.fixture
def rc(ros):
    from xpi_inputs.rc_interpreter_node import RCInterpreterNode

    def make(**params):
        ros.OVERRIDES.update(params)
        node = RCInterpreterNode()
        cb = node.subscriptions_[0].callback
        return node, cb
    return make


def test_rc_deadzone_rescales(rc):
    node, _ = rc(deadzone=0.1)
    assert node.apply_deadzone(0.05, 0.1) == 0.0
    assert node.apply_deadzone(0.1, 0.1) == pytest.approx(0.0)
    assert node.apply_deadzone(0.55, 0.1) == pytest.approx(0.5)     # continuous after the zone
    assert node.apply_deadzone(-1.0, 0.1) == pytest.approx(-1.0)


def test_rc_expo(rc):
    node, _ = rc()
    assert node.apply_expo(0.5, 0.0) == 0.5
    assert node.apply_expo(0.5, 1.0) == pytest.approx(0.125)        # cubic
    assert node.apply_expo(0.5, 0.2) == pytest.approx(0.5 * (0.2 * 0.25 + 0.8))
    assert node.apply_expo(1.0, 0.7) == pytest.approx(1.0) and node.apply_expo(-1.0, 0.7) == pytest.approx(-1.0)


def test_rc_to_twist(rc):
    node, cb = rc(deadzone=0.0, expo_steering=0.0, max_linear_speed=0.8, max_angular_speed=2.0)
    cb(joy(0.5, 0.0, 1.0))                     # ch0 steering, ch2 throttle
    t = node.cmd_vel_pub.messages[-1]
    assert (t.linear.x, t.angular.z) == pytest.approx((0.8, 1.0))
    assert node.cmd_vel_pub.topic == 'cmd_vel/rc'


def test_rc_nan_and_out_of_range(rc):
    node, cb = rc(deadzone=0.0, expo_steering=0.0)
    cb(joy(math.nan, 0.0, 3.0))
    t = node.cmd_vel_pub.messages[-1]
    assert t.angular.z == 0.0 and t.linear.x == pytest.approx(1.0)


def test_rc_short_message_ignored(rc):
    node, cb = rc()
    cb(joy(0.5))
    assert not node.cmd_vel_pub.messages


def test_rc_signal_loss_stops_once(rc, ros):
    node, cb = rc(deadzone=0.0)
    cb(joy(0.0, 0.0, 0.6))
    t0 = node.last_joy
    node._check_signal(t0 + 0.2)
    assert len(node.cmd_vel_pub.messages) == 1                     # within the timeout
    node._check_signal(t0 + 0.4)
    stop = node.cmd_vel_pub.messages[-1]
    assert len(node.cmd_vel_pub.messages) == 2 and (stop.linear.x, stop.angular.z) == (0.0, 0.0)
    node._check_signal(t0 + 1.0)
    assert len(node.cmd_vel_pub.messages) == 2                     # once, then silence
    assert any('no input' in r['msg'] for r in ros.LOG)


def test_rc_signal_loss_when_already_stopped(rc):
    node, cb = rc()
    cb(joy(0.0, 0.0, 0.0))
    node._check_signal(node.last_joy + 5.0)
    assert len(node.cmd_vel_pub.messages) == 1                     # nothing extra to send


def test_rc_switches(rc):
    node, cb = rc(switch_bindings=['4:/lights:Bool:0.5', '5:/mode:Int32', 'bad'])
    cb(joy(0, 0, 0, 0, 1.0, 0.0))
    cb(joy(0, 0, 0, 0, 1.0, 0.0))                                  # no change: no message
    cb(joy(0, 0, 0, 0, -1.0, 0.9))
    lights = next(p for p in node.publishers_ if p.topic == '/lights').messages
    mode = next(p for p in node.publishers_ if p.topic == '/mode').messages
    assert [m.data for m in lights] == [True, False]
    assert [m.data for m in mode] == [0, 1]


def test_rc_bad_deadzone(rc):
    with pytest.raises(ValueError, match='deadzone'):
        rc(deadzone=1.0)


# ---------------------------------------------------------------- joy mapper
@pytest.fixture
def jm(ros):
    from xpi_inputs.joy_mapper_node import JoyMapperNode

    def make(**params):
        ros.OVERRIDES.update(params)
        node = JoyMapperNode()
        return node, node.subscriptions_[0].callback
    return make


def pad(axes=(), buttons=()):
    m = Joy()
    m.axes, m.buttons = [float(a) for a in axes], [int(b) for b in buttons]
    return m


def test_joy_arcade(jm):
    node, cb = jm(scale_linear=0.5, scale_angular=2.0)
    cb(pad([0, 0.8, 0, -0.5, 0]))
    t = node.pub_cmd_vel.messages[-1]
    assert (t.linear.x, t.angular.z) == pytest.approx((0.4, -1.0))


def test_joy_tank(jm):
    node, cb = jm(drive_type='tank')
    cb(pad([0, 1.0, 0, 0, 1.0]))
    assert (node.pub_cmd_vel.messages[-1].linear.x, node.pub_cmd_vel.messages[-1].angular.z) == (1.0, 0.0)
    cb(pad([0, -0.5, 0, 0, 0.5]))                                  # left back, right forward: turn left
    t = node.pub_cmd_vel.messages[-1]
    assert (t.linear.x, t.angular.z) == pytest.approx((0.0, 0.5))


def test_joy_deadzone_nan_and_range(jm):
    node, cb = jm(deadzone=0.1)
    cb(pad([0, 0.05, 0, math.nan, 0]))
    t = node.pub_cmd_vel.messages[-1]
    assert (t.linear.x, t.angular.z) == (0.0, 0.0)
    cb(pad([0, 4.0, 0, 0, 0]))
    assert node.pub_cmd_vel.messages[-1].linear.x == 1.0


def test_joy_axis_out_of_range(jm, ros):
    node, cb = jm()
    cb(pad([0.3]))
    assert not node.pub_cmd_vel.messages
    assert any('out of range' in r['msg'] for r in ros.LOG)


def test_joy_bindings(jm):
    node, cb = jm(bindings=['toggle_btn:0:/light:Bool', 'momentary_btn:1:/horn:Bool',
                            'axis:2:/gripper:Float32:180.0', 'axis_as_btn:5:/arm:Bool:0.5'])
    for buttons, trigger in (([0, 0], -1.0), ([1, 1], -1.0), ([1, 0], 1.0), ([0, 0], 1.0), ([1, 0], -1.0)):
        cb(pad([0, 0, 0.5, 0, 0, trigger], buttons))
    topic = {p.topic: [m.data for m in p.messages] for p in node.publishers_ if p.topic.startswith('/')}
    assert topic['/light'] == [True, False]                       # rising edges only
    assert topic['/horn'] == [False, True, False, False, False]
    assert topic['/gripper'] == [90.0] * 5
    assert topic['/arm'] == [True, False]                       # on change (starts False)


def test_joy_signal_loss_stops_once(jm):
    node, cb = jm()
    cb(pad([0, 0.7, 0, 0, 0]))
    t0 = node.last_joy
    node._check_signal(t0 + 0.4)
    assert len(node.pub_cmd_vel.messages) == 1
    node._check_signal(t0 + 0.6)
    node._check_signal(t0 + 2.0)
    assert len(node.pub_cmd_vel.messages) == 2
    assert node.pub_cmd_vel.messages[-1].linear.x == 0.0


def test_joy_bad_drive_type(jm):
    with pytest.raises(ValueError, match='drive_type'):
        jm(drive_type='hover')


def _launch_node_name(launch_file):
    """The name= of the receiver Node in one of xpi_inputs' launch files."""
    import re
    from pathlib import Path
    text = (Path(__file__).resolve().parents[1] / 'src' / 'xpi_inputs' / 'launch' / launch_file).read_text()
    return re.search(r"name='(\w+)'", text).group(1)


def test_rc_default_topic_is_what_sbus_launch_publishes(rc):
    """The default input is the SBUS receiver as sbus.launch.py names it (it was the ros2 run name,
    so the two launch files did not connect)."""
    node, _ = rc()
    assert node.subscriptions_[0].topic == f"/{_launch_node_name('sbus.launch.py')}/joy"


def test_rc_launch_picks_the_receiver_topic():
    """rc_interpreter.launch.py: /<receiver>_receiver/joy must be the name each receiver's own
    launch file gives it (checked from the source: launch_ros is not needed)."""
    import ast
    from pathlib import Path
    src = (Path(__file__).resolve().parents[1] / 'src' / 'xpi_inputs' / 'launch' /
           'rc_interpreter.launch.py').read_text()
    tree = ast.parse(src)
    receivers = next(ast.literal_eval(n.value) for n in tree.body
                     if isinstance(n, ast.Assign) and n.targets[0].id == 'RECEIVERS')
    assert "f'/{receiver}_receiver/joy'" in src
    for receiver in receivers:
        assert _launch_node_name(f'{receiver}.launch.py') == f'{receiver}_receiver'
