"""Hi-Link LD2450 / LD6004 radar: protocol parsing, the stop signal, and the mux safety inputs."""
import math
import struct

import pytest

from xpi_sensors import hlk_radar as hr


# --- LD2450 ----------------------------------------------------------------------------------

def ld2450_frame(*targets):
    """targets: (x mm, y mm, speed cm/s, resolution mm) with signed values."""
    def enc(v):
        return (abs(v) | 0x8000) if v >= 0 else abs(v)
    slots = b''
    for t in targets:
        slots += struct.pack('<4H', enc(t[0]), enc(t[1]), enc(t[2]), t[3])
    slots += bytes(8 * (3 - len(targets)))
    return hr.LD2450_HEADER + slots + hr.LD2450_TAIL


def test_ld2450_datasheet_example():
    payload = bytes([0x0E, 0x03, 0xB1, 0x86, 0x10, 0x00, 0x40, 0x01]) + bytes(16)
    (t,) = hr.parse_ld2450_targets(payload)
    assert (t.x, t.y, t.speed) == (-0.782, 1.713, -0.16)
    assert t.distance == pytest.approx(math.hypot(0.782, 1.713))
    assert t.bearing < 0                                   # to the left


def test_ld2450_stream_split_and_noise():
    p = hr.LD2450Parser()
    data = b'\x00\x55garbage' + ld2450_frame((100, 500, 0, 320), (-200, 1500, 12, 320)) + \
        ld2450_frame()
    frames = p.feed(data[:17]) + p.feed(data[17:])
    assert len(frames) == 2
    assert [(t.x, t.y) for t in frames[0]] == [(0.1, 0.5), (-0.2, 1.5)]
    assert frames[1] == []                                 # nobody: all slots zero


def test_ld2450_bad_tail_resyncs():
    p = hr.LD2450Parser()
    bad = bytearray(ld2450_frame((0, 800, 0, 1)))
    bad[-1] = 0x00
    frames = p.feed(bytes(bad) + ld2450_frame((0, 900, 0, 1)))
    assert p.bad_frames == 1 and [t.y for t in frames[0]] == [0.9]


def test_ld2450_commands_and_ack():
    enable, multi, end = hr.ld2450_tracking_commands(True)
    assert enable == bytes.fromhex('FDFCFBFA0400FF00010004030201')
    assert multi == bytes.fromhex('FDFCFBFA0200900004030201')
    assert end == bytes.fromhex('FDFCFBFA0200FE0004030201')
    assert hr.ld2450_tracking_commands(False)[1] == bytes.fromhex('FDFCFBFA0200800004030201')
    p = hr.LD2450Parser()
    ack = bytes.fromhex('FDFCFBFA0400900100000403020 1'.replace(' ', ''))
    frames = p.feed(ack + ld2450_frame((0, 700, 0, 1)))
    assert p.acks == [(0x0090, 0)] and len(frames) == 1


# --- LD6004 ----------------------------------------------------------------------------------

def ld6004_targets(*targets, ident=7):
    data = struct.pack('<i', len(targets))
    for i, (x, y, z) in enumerate(targets):
        data += struct.pack('<fffii', x, y, z, 0, i)
    return hr.tf_frame(hr.TF_TARGETS, data, ident)


def test_tinyframe_checksum_and_frame():
    assert hr.tf_checksum(b'') == 0xFF
    assert hr.tf_checksum(bytes([0x01, 0x02])) == 0xFC
    f = hr.ld6004_install_command('side', ident=1)
    assert f[:7] == bytes([0x01, 0x00, 0x01, 0x00, 0x04, 0x02, 0x01])
    assert f[7] == hr.tf_checksum(f[:7]) and f[8:12] == bytes([0x14, 0, 0, 0])
    with pytest.raises(ValueError):
        hr.ld6004_install_command('floor')


def test_ld6004_parse_stream():
    p = hr.LD6004Parser()
    other = hr.tf_frame(0x0A0A, bytes(16))                 # presence frame: ignored
    data = b'\xAA' + other + ld6004_targets((0.5, 1.2, 0.3), (-1.0, 2.0, 0.0)) + ld6004_targets()
    frames = []
    for i in range(0, len(data), 5):                       # byte trickle
        frames += p.feed(data[i:i + 5])
    assert len(frames) == 2 and frames[1] == []
    t = frames[0][0]
    assert (t.x, t.y, t.z) == pytest.approx((0.5, 1.2, 0.3))
    assert frames[0][1].ident == 1


def test_ld6004_bad_checksum_skipped():
    p = hr.LD6004Parser()
    bad = bytearray(ld6004_targets((0.0, 1.0, 0.0)))
    bad[-1] ^= 0xFF
    frames = p.feed(bytes(bad) + ld6004_targets((0.0, 2.0, 0.0)))
    assert p.bad_frames == 1 and [t.y for t in frames[0]] == pytest.approx([2.0])


# --- node ------------------------------------------------------------------------------------

class FakeSerial:
    def __init__(self):
        self.rx, self.tx, self.closed = b'', [], False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data, self.rx = self.rx[:n], self.rx[n:]
        return data

    def write(self, data):
        self.tx.append(bytes(data))

    def close(self):
        self.closed = True


@pytest.fixture
def radar(ros, monkeypatch, fast_sleep):
    import serial
    port = FakeSerial()
    monkeypatch.setattr(serial, 'Serial', lambda *a, **k: port)

    def make(**params):
        from xpi_sensors.mmwave_radar_node import MmwaveRadarNode
        ros.OVERRIDES.update(params)
        node = MmwaveRadarNode()
        return node, port
    return make


def test_node_ld2450_configures_and_publishes(radar):
    node, port = radar(stop_distance=0.8)
    assert port.tx == hr.ld2450_tracking_commands(True)
    port.rx = ld2450_frame((300, 2000, -5, 320), (-100, 1000, 0, 320))
    node.poll()
    poses = node.targets_pub.messages[-1].poses
    assert [(p.position.x, p.position.y) for p in poses] == [(2.0, -0.3), (1.0, 0.1)]  # x ahead, y left
    assert node.distance_pub.messages[-1].data == pytest.approx(math.hypot(0.1, 1.0))
    assert node.count_pub.messages[-1].data == 2
    assert node.stop_pub.messages[-1].data is False
    node.destroy_node()
    assert port.closed


def test_node_stop_and_release(radar, monkeypatch):
    import xpi_sensors.mmwave_radar_node as mod
    clock = [1000.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    node, port = radar(stop_distance=0.6, stop_angle=45.0, release_time=1.0)
    port.rx = ld2450_frame((0, 500, 0, 1))                  # 0.5 m straight ahead
    node.poll()
    assert node.stop_pub.messages[-1].data is True
    clock[0] += 0.5
    port.rx = ld2450_frame((0, 2000, 0, 1))                 # stepped back
    node.poll()
    assert node.stop_pub.messages[-1].data is True          # release_time not over
    clock[0] += 0.6
    port.rx = ld2450_frame((0, 2000, 0, 1))
    node.poll()
    assert node.stop_pub.messages[-1].data is False
    port.rx = ld2450_frame((500, 300, 0, 1))                # 0.58 m but 59 deg to the side
    node.poll()
    assert node.stop_pub.messages[-1].data is False


def test_node_stops_when_radar_silent(radar, monkeypatch):
    import xpi_sensors.mmwave_radar_node as mod
    clock = [50.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    node, port = radar(data_timeout=1.0)
    port.rx = ld2450_frame()
    node.poll()
    assert node.stop_pub.messages[-1].data is False
    clock[0] += 1.5
    node.watchdog()
    assert node.stop_pub.messages[-1].data is True


def test_node_ld6004_side_mount_and_flip(radar):
    node, port = radar(model='ld6004', flip_lateral=True)
    assert port.tx == [hr.ld6004_install_command('side')]
    port.rx = ld6004_targets((0.5, 1.5, 0.2))
    node.poll()
    p = node.targets_pub.messages[-1].poses[0].position
    assert (p.x, p.y, p.z) == pytest.approx((1.5, 0.5, 0.2))


@pytest.mark.parametrize('params,match', [(dict(model='ld2410'), 'model'),
                                          (dict(stop_angle=0.0), 'stop_angle'),
                                          (dict(mounting='floor'), 'mounting')])
def test_node_bad_params(ros, params, match):
    from xpi_sensors.mmwave_radar_node import MmwaveRadarNode
    ros.OVERRIDES.update(mock_hardware=True, **params)
    with pytest.raises(ValueError, match=match):
        MmwaveRadarNode()


def test_node_mock_walks(ros, monkeypatch):
    import xpi_sensors.mmwave_radar_node as mod
    clock = [0.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.MmwaveRadarNode()
    clock[0] = 10.0                                         # mid-cycle: closest, 0.3 m
    node.poll()
    assert node.distance_pub.messages[-1].data < 0.5
    assert node.stop_pub.messages[-1].data is True


# --- mux safety inputs -----------------------------------------------------------------------

def test_mux_safety_inputs_parse():
    from xpi_actuators.cmd_vel_mux import parse_safety_inputs
    assert parse_safety_inputs(['']) == []
    (s,) = parse_safety_inputs(['radar:/mmwave_radar/stop:0.5'])
    assert (s.name, s.topic, s.timeout) == ('radar', '/mmwave_radar/stop', 0.5)
    for bad in ['radar:/x', 'radar:/x:0', 'radar:/x:abc']:
        with pytest.raises(ValueError):
            parse_safety_inputs([bad])
    with pytest.raises(ValueError):
        parse_safety_inputs(['a:/x:1', 'a:/y:1'])


def test_mux_safety_blocks_and_releases():
    from xpi_actuators.cmd_vel_mux import MuxInput, SafetyInput, TwistMux
    mux = TwistMux([MuxInput('agent', 'cmd_vel/agent', 50, 1.0)],
                   [SafetyInput('radar', '/mmwave_radar/stop', 0.5)])
    mux.update('agent', 0.3, 0.0, 10.0)
    assert mux.select(10.0) == (None, 0.0, 0.0)            # radar never heard: stop
    mux.update_safety('radar', False, 10.0)
    assert mux.select(10.1) == ('agent', 0.3, 0.0)
    mux.update_safety('radar', True, 10.2)
    assert mux.select(10.2)[1:] == (0.0, 0.0) and mux.safety_block(10.2) == 'radar'
    mux.update_safety('radar', False, 10.3)
    mux.update('agent', 0.3, 0.0, 10.3)
    assert mux.select(10.3) == ('agent', 0.3, 0.0)         # no re-arming needed
    assert mux.select(10.9)[1:] == (0.0, 0.0)              # radar silent for 0.6 s: stop


def test_mux_node_safety_input(ros):
    from std_msgs.msg import Bool
    from geometry_msgs.msg import Twist
    from xpi_actuators.cmd_vel_mux_node import CmdVelMuxNode
    ros.OVERRIDES.update(safety_inputs=['radar:/mmwave_radar/stop:0.5'])
    node = CmdVelMuxNode()
    radar_sub = next(s for s in node.subscriptions_ if s.topic == '/mmwave_radar/stop')
    agent_sub = next(s for s in node.subscriptions_ if s.topic == 'cmd_vel/agent')
    t = Twist()
    t.linear.x = 0.2
    radar_sub.callback(Bool(data=True))
    agent_sub.callback(t)
    node._tick()
    assert node.out_pub.messages[-1].linear.x == 0.0
    assert node.active_pub.messages[-1].data == 'safety:radar'
    radar_sub.callback(Bool(data=False))
    agent_sub.callback(t)
    node._tick()
    assert node.out_pub.messages[-1].linear.x == pytest.approx(0.2)
    assert node.active_pub.messages[-1].data == 'agent'
