"""SBUS frame parsing and decoding (sbus_receiver_node)."""
import pytest

from xpi_inputs.sbus_receiver_node import SBUS_FRAME_SIZE, decode_sbus, parse_sbus


def encode(channels, flags=0, end=0x00):
    bits = 0
    for i, v in enumerate(channels):
        bits |= (v & 0x7FF) << (11 * i)
    return bytes([0x0F]) + bits.to_bytes(22, 'little') + bytes([flags, end])


CH = [172, 992, 1811, 0, 2047, 1000, 1500, 300, 15, 0x0F, 992, 992, 992, 992, 172, 1811]


def test_decode_matches_channels_and_flags():
    channels, failsafe, lost = decode_sbus(encode(CH, flags=0x0C))
    assert channels == CH
    assert failsafe and lost
    assert decode_sbus(encode(CH))[1:] == (False, False)


def test_parse_resyncs_and_keeps_partial_frames():
    good = encode(CH)
    buf = bytearray(b'\x0f\x01\x02' + good + good[:10])   # garbage starting with 0x0F, a frame, half a frame
    frames = parse_sbus(buf)
    assert frames == [good]
    assert bytes(buf) == good[:10]                       # kept for the next read
    buf += good[10:]
    assert parse_sbus(buf) == [good] and not buf


def test_parse_accepts_sbus2_end_bytes_and_rejects_others():
    for end in (0x04, 0x14, 0x24, 0x34):
        assert len(parse_sbus(bytearray(encode(CH, end=end)))) == 1
    assert parse_sbus(bytearray(encode(CH, end=0x55))) == []


def test_start_byte_inside_channel_data_is_not_a_frame():
    frame = encode([0x0F] * 16)        # lots of 0x0F bits inside
    buf = bytearray(frame * 3)
    assert parse_sbus(buf) == [frame] * 3
    assert len(frame) == SBUS_FRAME_SIZE


@pytest.fixture
def node(ros, monkeypatch):
    import xpi_inputs.sbus_receiver_node as mod

    class FakeSerial:
        is_open = True

        def __init__(self, **_kw):
            self.data = bytearray()

        @property
        def in_waiting(self):
            return len(self.data)

        def read(self, n):
            out, self.data[:] = bytes(self.data[:n]), self.data[n:]
            return out

        def close(self):
            self.is_open = False

    monkeypatch.setattr(mod.serial, 'Serial', FakeSerial)
    n = mod.SbusReceiverNode()
    yield n
    n.destroy_node()


def test_node_publishes_newest_frame(node):
    pub = next(p for p in node.publishers_ if p.topic == '~/joy')
    older, newer = list(CH), list(CH)
    newer[0] = 1811
    node.ser.data += encode(older) + encode(newer)
    node.timer_callback()          # the former code raised IndexError here
    assert len(pub.messages) == 1
    assert pub.messages[0].axes[0] == pytest.approx((1811 - 992) / 820)


def test_node_holds_off_in_failsafe(node):
    pub = next(p for p in node.publishers_ if p.topic == '~/joy')
    node.ser.data += encode(CH, flags=0x08)
    node.timer_callback()
    assert pub.messages == []
