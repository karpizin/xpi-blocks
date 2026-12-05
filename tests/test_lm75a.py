"""LM75A: the temperature register decoded as the datasheet says, below zero too."""
import pytest

from xpi_sensors import lm75a_node
from xpi_sensors.lm75a_node import decode_temperature


def code_bytes(code11):
    """An 11-bit datasheet code as the (MSB, LSB) the chip sends: left-justified, 5 low bits 0."""
    word = (code11 & 0x7FF) << 5
    return word >> 8, word & 0xFF


# NXP LM75A datasheet, temperature register examples (11-bit binary / hex / value)
DATASHEET = [
    (0x3F8, 127.000),
    (0x3E8, 125.000),
    (0x0C8, 25.000),
    (0x001, 0.125),
    (0x000, 0.000),
    (0x7FF, -0.125),
    (0x738, -25.000),
    (0x649, -54.875),
    (0x648, -55.000),
]


@pytest.mark.parametrize('code, celsius', DATASHEET)
def test_datasheet_examples(code, celsius):
    assert decode_temperature(*code_bytes(code)) == celsius


def test_nine_bit_lm75_reads_the_same():
    """The older LM75 sends 9 bits (D15..D7); its lower bits are 0."""
    # -0.5 C: 9-bit code 0x1FF -> 0xFF80
    assert decode_temperature(0xFF, 0x80) == -0.5
    # -10 C: 9-bit code 492 -> 0xF600 (the value the old code published as +118 C)
    assert decode_temperature(0xF6, 0x00) == -10.0
    assert decode_temperature(0x19, 0x00) == 25.0


def test_low_bits_beyond_d5_are_ignored():
    assert decode_temperature(0x19, 0x1F) == 25.0       # D4..D0 undefined on some parts


class Bus:
    """read_word_data as SMBus returns it: the first byte on the wire is the low byte."""
    mock_mode = False

    def __init__(self, msb, lsb):
        self.word = msb | (lsb << 8)
        self.writes = []

    def read_byte_data(self, addr, reg):
        return 0x00

    def write_byte_data(self, addr, reg, value):
        self.writes.append((reg, value))

    def read_word_data(self, addr, reg):
        assert reg == lm75a_node.LM75ANode.LM75A_REG_TEMP
        return self.word

    def close(self):
        pass


@pytest.mark.parametrize('code, celsius', [(0x7B0, -10.0), (0x0C8, 25.0), (0x7FF, -0.125)])
def test_node_publishes_the_decoded_temperature(ros, monkeypatch, code, celsius):
    bus = Bus(*code_bytes(code))
    monkeypatch.setattr(lm75a_node, 'get_smbus', lambda *a, **k: bus)
    node = lm75a_node.LM75ANode()
    node.timer_callback()
    msg = node.temp_publisher.messages[-1]
    assert msg.temperature == celsius
