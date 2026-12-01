"""PMS5003: frame parsing, sleep/wake commands and the duty cycle."""
import pytest

from xpi_sensors import pms5003_node as mod


def test_command_bytes_match_datasheet():
    assert mod.command(0xE4, 0) == bytes.fromhex('424de400000173')    # sleep
    assert mod.command(0xE4, 1) == bytes.fromhex('424de400010174')    # wake up


def test_parser_handles_noise_split_and_bad_checksum():
    p = mod.PmsParser()
    good = mod.frame(3, 9, 14)
    bad = bytearray(mod.frame(1, 1, 1))
    bad[-1] ^= 0xFF
    data = b'\x00\x42junk' + bytes(bad) + good
    out = p.feed(data[:20]) + p.feed(data[20:])
    assert out == [(3.0, 9.0, 14.0)] and p.bad_frames == 1


class FakePort:
    def __init__(self):
        self.rx, self.tx, self.closed = b'', [], False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        d, self.rx = self.rx[:n], self.rx[n:]
        return d

    def write(self, d):
        self.tx.append(bytes(d))

    def close(self):
        self.closed = True


@pytest.fixture
def make(ros, monkeypatch):
    import serial
    port = FakePort()
    monkeypatch.setattr(serial, 'Serial', lambda *a, **k: port)
    clock = [100.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])

    def factory(**params):
        ros.OVERRIDES.update(params)
        return mod.PMS5003Node(), port, clock
    return factory


def test_continuous_publishes_latest_and_wakes(make):
    node, port, _ = make()
    assert port.tx == [mod.command(0xE4, 1)]
    port.rx = mod.frame(1, 2, 3) + mod.frame(4, 5, 6)
    node.timer_callback()
    assert node.pm25_pub.messages[-1].data == 5.0 and len(node.pm25_pub.messages) == 1
    assert list(node.all_pub.messages[-1].data) == [4.0, 5.0, 6.0]


def test_duty_cycle(make):
    node, port, clock = make(measure_interval=300.0, warmup_time=30.0, measure_time=10.0)
    assert port.tx == [mod.command(0xE4, 1)] and node.state == 'warmup'
    port.rx = mod.frame(99, 99, 99)                        # during warm-up: ignored
    clock[0] += 10
    node.duty_tick()
    for t, v in ((31, 10), (35, 20), (39, 30)):           # measuring
        clock[0] = 100 + t
        port.rx = mod.frame(v, v, v)
        node.duty_tick()
    clock[0] = 141
    node.duty_tick()
    assert [m.data for m in node.pm25_pub.messages] == [20.0]                  # one averaged value
    assert port.tx[-1] == mod.command(0xE4, 0) and node.state == 'sleep'
    assert node.sleep_pub.messages[-1].data is True
    clock[0] = 399
    node.duty_tick()
    assert node.state == 'sleep'
    clock[0] = 400                                          # 300 s after the first wake-up
    node.duty_tick()
    assert node.state == 'warmup' and port.tx[-1] == mod.command(0xE4, 1)
    node.destroy_node()
    assert port.tx[-1] == mod.command(0xE4, 0) and port.closed


def test_duty_cycle_without_frames_warns(make, ros):
    node, port, clock = make(measure_interval=120.0)
    clock[0] += 41
    node.duty_tick()
    assert not node.pm25_pub.messages and node.state == 'sleep'
    assert any('no valid frame' in r['msg'] for r in ros.LOG)


def test_interval_too_short_rejected(make):
    with pytest.raises(ValueError, match='measure_interval'):
        make(measure_interval=20.0)


def test_diagnostics_expect_the_interval(make):
    node, _, _ = make(measure_interval=300.0)
    assert node._health.stale_timeout == 360.0
    node2, _, _ = make(measure_interval=300.0, stale_timeout=1000.0)
    assert node2._health.stale_timeout == 1000.0


def test_mock_sleeps_and_wakes(ros, monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    ros.OVERRIDES.update(mock_hardware=True, measure_interval=60.0, warmup_time=5.0, measure_time=5.0)
    node = mod.PMS5003Node()
    for i in range(100):                                    # 0 .. 49.5 s
        clock[0] = i * 0.5
        node.duty_tick()
    assert len(node.pm25_pub.messages) == 1 and node.state == 'sleep' and not node.serial.awake
    for i in range(100, 130):                               # 50 .. 64.5 s: woken again at 60 s
        clock[0] = i * 0.5
        node.duty_tick()
    assert node.state == 'warmup' and node.serial.awake
