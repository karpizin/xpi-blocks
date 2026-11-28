"""SX127x LoRa driver and lora_raw_node against a register model of the chip."""
import time

import pytest
from std_msgs.msg import String, UInt8MultiArray

from xpi_comms import sx127x
from xpi_comms.sx127x import Sx127x, Sx127xError, time_on_air


class FakeSx127x:
    """SPI register model: FIFO with pointer, TX completes at once, RX packets injected."""

    def __init__(self, version=0x12):
        self.regs = {sx127x.REG_VERSION: version, sx127x.REG_LNA: 0x20}
        self.fifo = [0] * 256
        self.sent = []
        self.modes = []

    def xfer2(self, data):
        addr, write = data[0] & 0x7F, bool(data[0] & 0x80)
        if addr == sx127x.REG_FIFO:
            ptr = self.regs.get(sx127x.REG_FIFO_ADDR_PTR, 0)
            out = [0]
            for i, b in enumerate(data[1:]):
                if write:
                    self.fifo[(ptr + i) % 256] = b
                out.append(self.fifo[(ptr + i) % 256])
            self.regs[sx127x.REG_FIFO_ADDR_PTR] = (ptr + len(data) - 1) % 256
            return out
        if write:
            value = data[1]
            if addr == sx127x.REG_IRQ_FLAGS:   # write 1 to clear
                self.regs[addr] = self.regs.get(addr, 0) & ~value
                return [0, 0]
            self.regs[addr] = value
            if addr == sx127x.REG_OP_MODE:
                self.modes.append(value)
                if value & 0x07 == sx127x.MODE_TX:
                    n = self.regs[sx127x.REG_PAYLOAD_LENGTH]
                    self.sent.append(bytes(self.fifo[:n]))
                    self.regs[sx127x.REG_IRQ_FLAGS] = self.regs.get(sx127x.REG_IRQ_FLAGS, 0) | sx127x.IRQ_TX_DONE
            return [0, 0]
        return [0, self.regs.get(addr, 0)]

    def inject(self, payload, rssi_reg=100, snr_reg=36, crc_error=False):
        base = 0x40
        for i, b in enumerate(payload):
            self.fifo[base + i] = b
        self.regs[sx127x.REG_FIFO_RX_CURRENT] = base
        self.regs[sx127x.REG_RX_NB_BYTES] = len(payload)
        self.regs[sx127x.REG_PKT_RSSI] = rssi_reg
        self.regs[sx127x.REG_PKT_SNR] = snr_reg
        flags = sx127x.IRQ_RX_DONE | (sx127x.IRQ_CRC_ERROR if crc_error else 0)
        self.regs[sx127x.REG_IRQ_FLAGS] = self.regs.get(sx127x.REG_IRQ_FLAGS, 0) | flags

    @property
    def mode(self):
        return self.regs[sx127x.REG_OP_MODE]


def radio(chip, **kw):
    r = Sx127x(chip, sleep=lambda s: None)
    r.configure(kw.pop('freq', 433.0), **kw)
    return r


def test_time_on_air_matches_semtech_calculator():
    assert time_on_air(10, 7, 125000) == pytest.approx(0.041216)
    assert time_on_air(51, 12, 125000) == pytest.approx(2.465792)   # low data rate optimize on


def test_configuration_registers():
    chip = FakeSx127x()
    radio(chip, freq=868.1, sf=9, bw=125000, cr=5, tx_power=14, sync_word=0x34)
    frf = (chip.regs[0x06] << 16) | (chip.regs[0x07] << 8) | chip.regs[0x08]
    assert frf * 32e6 / 2 ** 19 == pytest.approx(868.1e6, abs=61)  # one Frf step
    assert chip.regs[sx127x.REG_MODEM_CONFIG1] == 0x72          # BW125, CR4/5, explicit header
    assert chip.regs[sx127x.REG_MODEM_CONFIG2] == 0x94          # SF9, CRC on
    assert chip.regs[sx127x.REG_MODEM_CONFIG3] == 0x04          # AGC, no LDRO at SF9
    assert chip.regs[sx127x.REG_SYNC_WORD] == 0x34
    assert chip.regs[sx127x.REG_PA_CONFIG] == 0x80 | 12          # PA_BOOST, 14 dBm
    assert chip.mode == sx127x.LONG_RANGE | sx127x.MODE_RX_CONTINUOUS   # 868: HF port, listening


def test_low_frequency_port_and_ldro():
    chip = FakeSx127x()
    radio(chip, freq=433.0, sf=12, bw=125000, tx_power=20)
    assert chip.mode & sx127x.LOW_FREQ
    assert chip.regs[sx127x.REG_MODEM_CONFIG3] & 0x08              # 32 ms symbols: LDRO required
    assert chip.regs[sx127x.REG_PA_DAC] == 0x87                    # +20 dBm mode


def test_no_chip_is_an_error():
    with pytest.raises(Sx127xError, match='RegVersion 0x00'):
        radio(FakeSx127x(version=0x00))


@pytest.mark.parametrize('kw', [{'sf': 6}, {'bw': 100000}, {'cr': 9}, {'tx_power': 25}, {'freq': 2400.0}])
def test_rejects_bad_settings(kw):
    with pytest.raises(ValueError):
        radio(FakeSx127x(), **kw)


def test_send_and_back_to_receive():
    chip = FakeSx127x()
    r = radio(chip)
    r.send(b'ping')
    assert chip.sent == [b'ping']
    assert chip.mode & 0x07 == sx127x.MODE_RX_CONTINUOUS
    with pytest.raises(ValueError):
        r.send(b'x' * 256)


def test_receive_rssi_snr_and_crc():
    chip = FakeSx127x()
    r = radio(chip, freq=433.0)
    assert r.poll_receive() is None
    chip.inject(b'hello', rssi_reg=100, snr_reg=36)
    assert r.poll_receive() == (b'hello', 100 - 164, 9.0)
    assert r.poll_receive() is None                          # IRQ cleared
    chip.inject(b'bad', crc_error=True)
    assert r.poll_receive() is None and r.crc_errors == 1
    chip.inject(b'weak', rssi_reg=30, snr_reg=0xF8)          # SNR -2 dB
    data, rssi, snr = r.poll_receive()
    assert (data, snr, rssi) == (b'weak', -2.0, 30 - 164 - 2)


# ---------------------------------------------------------------- the node

@pytest.fixture
def node_with_chip(ros, monkeypatch):
    import xpi_comms.lora_raw_node as mod
    chip = FakeSx127x()
    monkeypatch.setattr(mod, 'open_spi', lambda *a: chip)
    ros.OVERRIDES.update({'reset_pin': -1, 'dio0_pin': -1, 'frequency': 868.0})
    node = mod.LoRaRawNode()
    yield node, chip
    node.destroy_node()


def _wait(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return cond()


def test_node_sends_text_and_bytes(node_with_chip):
    node, chip = node_with_chip
    node.tx_callback(String(data='Gr\u00fc\u00dfe'))
    node.tx_bytes_callback(UInt8MultiArray(data=[0, 1, 255]))
    assert _wait(lambda: len(chip.sent) == 2)
    assert chip.sent == ['Gr\u00fc\u00dfe'.encode(), bytes([0, 1, 255])]


def test_node_publishes_received(node_with_chip):
    node, chip = node_with_chip
    chip.inject(b'\xffhi', rssi_reg=120, snr_reg=20)
    pubs = {p.topic: p for p in node.publishers_}
    assert _wait(lambda: pubs['~/rx'].messages)
    assert pubs['~/rx'].messages[0].data == '�hi'          # invalid UTF-8 replaced
    assert list(pubs['~/rx_bytes'].messages[0].data) == [255, 104, 105]
    assert pubs['~/rssi'].messages[0].data == 120 - 157
    assert pubs['~/snr'].messages[0].data == pytest.approx(5.0)


def test_node_rejects_oversized_payload(node_with_chip):
    node, chip = node_with_chip
    node.tx_callback(String(data='x' * 300))
    time.sleep(0.05)
    assert chip.sent == []


def test_missing_hardware_is_fatal(ros, monkeypatch):
    import xpi_comms.lora_raw_node as mod
    from xpi_commons.hardware import HardwareUnavailableError

    def no_spi(*a):
        raise FileNotFoundError('/dev/spidev0.1')
    monkeypatch.setattr(mod, 'open_spi', no_spi)
    ros.OVERRIDES.update({'reset_pin': -1, 'dio0_pin': -1})
    with pytest.raises(HardwareUnavailableError):
        mod.LoRaRawNode()


def test_mock_mode_is_explicit_and_loops_back(ros):
    import xpi_comms.lora_raw_node as mod
    ros.OVERRIDES.update({'mock_hardware': True})
    node = mod.LoRaRawNode()
    node.tx_callback(String(data='echo'))
    pubs = {p.topic: p for p in node.publishers_}
    assert _wait(lambda: pubs['~/rx'].messages)
    assert pubs['~/rx'].messages[0].data == 'echo'
    node.destroy_node()
