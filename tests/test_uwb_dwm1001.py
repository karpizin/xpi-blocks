"""DWM1001 (PANS TLV API) driver and uwb_ranging_node."""
import json
import struct

import pytest

from xpi_navigation import dwm1001 as d


def pos(x, y, z, qf):
    return struct.pack('<iiiB', int(x * 1000), int(y * 1000), int(z * 1000), qf)


def loc_answer(anchors, tag_pos=(1.0, 2.0, 0.5, 80), err=0):
    """Bytes of a tag's dwm_loc_get answer; anchors: (addr, dist_m, qf, (x, y, z, qf))."""
    if err:
        return bytes([0x40, 1, err])
    rng = bytes([len(anchors)]) + b''.join(
        struct.pack('<HIB', a, int(dist * 1000), qf) + pos(*p) for a, dist, qf, p in anchors)
    return bytes([0x40, 1, 0, 0x41, 13]) + pos(*tag_pos) + bytes([0x49, len(rng)]) + rng


class FakePort:
    """Answers each 0C 00 with the next canned answer; anything else (shell text) is ignored."""

    def __init__(self, answers, shell=False):
        self.answers, self.shell, self.buf, self.writes = list(answers), shell, b'', []
        self.closed = False

    def reset_input_buffer(self):
        self.buf = b''

    def write(self, data):
        self.writes.append(bytes(data))
        if data == b'quit\r':
            self.shell = False
        elif data == d.CMD_LOC_GET:
            self.buf += b'dwm> ' if self.shell else (self.answers.pop(0) if self.answers else b'')

    def read(self, n):
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def close(self):
        self.closed = True


ANCHORS = [(0x1A01, 2.345, 100, (0, 5, 0, 100)), (0xC0DE, 7.0, 40, (0, 0, 0, 0))]


def test_parse_tag_answer():
    dwm = d.DWM1001(FakePort([loc_answer(ANCHORS)]))
    position, anchors = dwm.loc_get()
    assert position == {'x': 1.0, 'y': 2.0, 'z': 0.5, 'quality': 80}
    assert [a['id'] for a in anchors] == ['1A01', 'C0DE']
    assert anchors[0]['distance'] == pytest.approx(2.345) and anchors[1]['quality'] == 40
    assert anchors[0]['position']['y'] == 5.0 and anchors[1]['position'] is None


def test_no_position_without_quality():
    position, anchors = d.DWM1001(FakePort([loc_answer(ANCHORS, tag_pos=(0, 0, 0, 0))])).loc_get()
    assert position is None and len(anchors) == 2


def test_anchor_answer_with_long_addresses():
    rec = (0x1122334455667788).to_bytes(8, 'little') + struct.pack('<IB', 1500, 90) + pos(0, 0, 0, 0)
    _, anchors = d.parse_loc_get([(0x40, b'\0'), (0x48, bytes([1]) + rec)])
    assert anchors[0]['id'] == '1122334455667788' and anchors[0]['distance'] == 1.5


@pytest.mark.parametrize('answer,match', [(bytes([0x40, 1, 2]), 'error code 2'),
                                          (b'dwm> ', 'unexpected'), (b'', 'timeout')])
def test_errors(answer, match):
    port = FakePort([answer])
    with pytest.raises(d.DwmError, match=match):
        d.DWM1001(port, timeout=0.05).loc_get()


def test_truncated_range_list():
    with pytest.raises(d.DwmError, match='too short'):
        d.parse_loc_get([(0x40, b'\0'), (0x49, bytes([2]) + b'\0' * 20)])


@pytest.fixture
def make(ros):
    made = []

    def make(port=None, **params):
        ros.OVERRIDES.update(params)
        from xpi_navigation.uwb_ranging_node import UWBRangingNode
        node = UWBRangingNode(port=port)
        node.stop_event.set()        # tests call poll() themselves
        node.reader.join(1.0)
        made.append(node)
        return node
    yield make
    for n in made:
        n.destroy_node()


def pub(node, topic):
    return next(p for p in node.publishers_ if p.topic == topic)


def test_node_publishes_ranges_position_and_filters_quality(make):
    port = FakePort([loc_answer(ANCHORS)] * 3)
    node = make(port, min_quality=50, frame_id='map')
    node.poll()
    assert json.loads(pub(node, '~/raw_ranges').messages[-1].data) == {'1A01': 2.345}   # C0DE: q 40
    assert len(json.loads(pub(node, '~/anchors').messages[-1].data)) == 2
    p = pub(node, '~/position').messages[-1]
    assert (p.point.x, p.point.y, p.header.frame_id) == (1.0, 2.0, 'map')
    node.destroy_node()
    assert port.closed


def test_node_leaves_shell_mode(make):
    port = FakePort([loc_answer(ANCHORS)], shell=True)
    make(port)
    assert b'quit\r' in port.writes


def test_node_without_module_fails_loudly(make):
    from xpi_commons.hardware import HardwareUnavailableError
    with pytest.raises(HardwareUnavailableError, match='dwm_loc_get'):
        make(FakePort([]))


def test_read_error_publishes_nothing(make):
    port = FakePort([loc_answer(ANCHORS)])       # start-up uses the only answer
    node = make(port)
    node.poll()
    assert not pub(node, '~/raw_ranges').messages


def test_mock_ranges_match_simulated_path(make):
    node = make(mock_hardware=True)
    node.poll()
    ranges = json.loads(pub(node, '~/raw_ranges').messages[-1].data)
    p = pub(node, '~/position').messages[-1].point
    assert set(ranges) == {'1A01', '1A02', '1A03', '1A04'}
    assert ranges['1A04'] == pytest.approx((p.x ** 2 + p.y ** 2) ** 0.5, abs=0.3)
