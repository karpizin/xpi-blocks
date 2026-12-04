"""Benewake TF LiDARs: frames, checksums, commands, frame rates, no-target handling, nodes."""
import math

import pytest

from xpi_sensors import benewake as bw


def frame(dist, strength=1000, temp=2448):
    body = bytes([0x59, 0x59, dist & 0xFF, (dist >> 8) & 0xFF, strength & 0xFF, strength >> 8,
                  temp & 0xFF, temp >> 8])
    return body + bytes([bw.checksum(body)])


def test_frame_rate_command():
    assert bw.frame_rate_command(1000) == bytes.fromhex('5A0603E8034E')     # manual's example
    assert bw.command(0x11) == bytes.fromhex('5A04116F')                    # save, from the manual


@pytest.mark.parametrize('hz,base,mx,rate', [(100, 250, 250, 125.0), (100, 1000, 1000, 100.0),
                                             (300, 250, 250, 250.0), (0, 1000, 1000, 0),
                                             (90, 250, 250, 83.33333333333333)])
def test_nearest_rate(hz, base, mx, rate):
    assert bw.nearest_rate(hz, base, mx) == pytest.approx(rate)


def test_parser_resync_and_checksum():
    p = bw.FrameParser()
    bad = bytearray(frame(150))
    bad[8] ^= 0xFF
    data = b'\x01\x59' + bytes(bad) + frame(250) + frame(90)[:5]   # 90 cm = 0x5A in the frame
    out = p.feed(data)
    assert [d for d, _, _ in out] == [250] and p.bad >= 1
    assert [d for d, _, _ in p.feed(frame(90)[5:])] == [90]


def test_parser_reply_and_negative_codes():
    p = bw.FrameParser()
    out = p.feed(frame(120) + bw.frame_rate_command(50) + frame(0xFFFF, 20))
    assert [d for d, _, _ in out] == [120, -1] and p.replies == [bw.frame_rate_command(50)]


def test_classify():
    assert bw.classify(250, 1000, 100) == 2.5
    assert bw.classify(250, 60, 100) == math.inf           # too weak
    assert bw.classify(0, 1000, 100) == math.inf           # sensor's "invalid"
    assert bw.classify(-4, 1000, 100) == math.inf          # TFmini-S ambient-light code
    assert bw.classify(30, 65535, 100) is None              # saturated
    assert bw.classify(250, 0, 100, use_strength=False) == 2.5


class Port:
    def __init__(self, data=b''):
        self.data, self.written = bytearray(data), []

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, n=1):
        chunk, self.data[:] = bytes(self.data[:n]), self.data[n:]
        return chunk

    def write(self, b):
        self.written.append(bytes(b))

    def close(self):
        pass


def test_reader_median_and_backlog():
    r = bw.RangeReader(Port(frame(100) + frame(300) + frame(110) + frame(105)), 'tf_luna', 100)
    assert r.read() == (1.1, 1000, pytest.approx(50.0))      # median (upper) of 1.00, 1.05, 1.10, 3.00
    assert r.read() is None                                  # buffer emptied: no backlog


def test_reader_mostly_no_target():
    r = bw.RangeReader(Port(frame(100, 50) + frame(100, 50) + frame(120)), 'tfmini_plus', 100)
    assert r.read()[0] == math.inf


def test_reader_tf03_no_temperature_or_strength():
    r = bw.RangeReader(Port(frame(5000, 0)), 'tf03', 100)
    rng, _, temp = r.read()
    assert rng == 50.0 and math.isnan(temp)


def test_unknown_model():
    with pytest.raises(ValueError, match='model'):
        bw.model_info('tf_huge')
    assert bw.model_info('luna')[0] == 'tf_luna'


@pytest.fixture
def make(ros):
    from xpi_sensors.tf_serial_node import TFSerialNode

    def factory(*args, **params):
        ros.OVERRIDES.update({'mock_hardware': True, **params})
        return TFSerialNode(*args)
    return factory


def test_node_sets_rate_and_publishes(make):
    import time
    node = make(model='tf_luna', frame_rate=100.0)
    assert node.ser.written[0] == bw.frame_rate_command(125)
    time.sleep(0.05)
    node.timer_callback()
    m = node.range_pub.messages[-1]
    assert 0.5 <= m.range <= 3.0 and m.max_range == 8.0 and m.min_range == 0.2
    assert m.field_of_view == pytest.approx(math.radians(2.0))
    assert node.temp_pub.messages[-1].data == pytest.approx(50.0)


def test_node_no_rate_change(make):
    node = make(frame_rate=0.0)
    assert node.ser.written == []
    assert node.temp_pub is None                             # tf02_pro default: no temperature


def test_tfmini_plus_defaults(ros):
    from xpi_sensors.tf_serial_node import TFSerialNode
    ros.OVERRIDES.update(mock_hardware=True)
    node = TFSerialNode('tfmini_plus_node', 'tfmini_plus', 'tfmini_plus_link')
    assert node.get_name() == 'tfmini_plus_node' and node.reader.model == 'tfmini_plus'
    assert node.frame_id == 'tfmini_plus_link'


@pytest.mark.parametrize('params,match', [(dict(model='x'), 'model'), (dict(publish_rate=0.0), 'publish_rate'),
                                          (dict(frame_rate=-1.0), 'frame_rate')])
def test_bad_params(make, params, match):
    with pytest.raises(ValueError, match=match):
        make(**params)


def test_no_port(ros, monkeypatch):
    import sys
    import types

    from xpi_commons.hardware import HardwareUnavailableError
    from xpi_sensors.tf_serial_node import TFSerialNode

    def broken(*a, **k):
        raise OSError('no such port')
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=broken))
    with pytest.raises(HardwareUnavailableError):
        TFSerialNode()
