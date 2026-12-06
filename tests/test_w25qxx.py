"""w25qxx_node: SPI NOR flash: chip ID, page program with write enable and busy wait."""
import pytest
from std_msgs.msg import UInt8MultiArray

from xpi_commons.hardware import HardwareUnavailableError

pytest.importorskip('spidev')


class FakeFlash:
    """A W25Q64 on SPI: answers the JEDEC ID, keeps a memory, is busy for a few status reads."""

    def __init__(self, capacity=0x17, busy_reads=2, fail_open=False):
        self.capacity, self.busy_reads, self.fail_open = capacity, busy_reads, fail_open
        self.mem = {}
        self.xfers = []
        self.write_enabled = False
        self.busy = 0
        self.closed = False
        self.opened = None
        self.max_speed_hz = None

    def open(self, bus, device):
        if self.fail_open:
            raise FileNotFoundError(2, 'No such file or directory')
        self.opened = (bus, device)

    def close(self):
        self.closed = True

    def xfer2(self, data):
        data = list(data)
        self.xfers.append(data)
        cmd = data[0]
        if cmd == 0x9F:
            return [0xFF, 0xEF, 0x40, self.capacity]
        if cmd == 0x06:
            self.write_enabled = True
            return [0xFF]
        if cmd == 0x05:
            status = 1 if self.busy else 0
            self.busy = max(0, self.busy - 1)
            return [0xFF, status]
        addr = (data[1] << 16) | (data[2] << 8) | data[3]
        if cmd == 0x02:
            assert self.write_enabled, 'page program without write enable'
            for i, b in enumerate(data[4:]):
                self.mem[addr + i] = b
            self.write_enabled = False
            self.busy = self.busy_reads
            return [0xFF] * len(data)
        if cmd == 0x03:
            return [0xFF] * 4 + [self.mem.get(addr + i, 0xFF) for i in range(len(data) - 4)]
        raise AssertionError(f'unexpected command 0x{cmd:02X}')


@pytest.fixture
def flash(ros, monkeypatch):
    from xpi_commons import w25qxx_node as mod

    def make(chip=None, **params):
        chip = chip or FakeFlash()
        monkeypatch.setattr(mod.spidev, 'SpiDev', lambda: chip)
        ros.OVERRIDES.update(params)
        return mod.W25QxxNode(), chip
    return make


@pytest.mark.parametrize('cap,name', [(0x15, 'W25Q16 (2MB)'), (0x18, 'W25Q128 (16MB)'),
                                      (0x40, 'Unknown (Cap ID: 0x40)')])
def test_chip_detected(flash, ros, cap, name):
    node, chip = flash(FakeFlash(capacity=cap), spi_bus=1, spi_device=2, spi_speed=1000000)
    assert chip.opened == (1, 2) and chip.max_speed_hz == 1000000
    assert any(f'Detected Flash: {name}, Manufacturer ID: 0xEF' in r['msg'] for r in ros.LOG)


def test_write_then_read(flash):
    node, chip = flash()
    node._write_callback(UInt8MultiArray(data=[0x01, 0x02, 0x00, 10, 20, 30]))
    assert chip.mem == {0x010200: 10, 0x010201: 20, 0x010202: 30}
    assert [x[0] for x in chip.xfers[1:]] == [0x06, 0x02, 0x05, 0x05, 0x05]   # waited for BUSY
    assert node.read_data(0x010201, 3) == [20, 30, 0xFF]


def test_short_write_is_ignored(flash, ros):
    node, chip = flash()
    n = len(chip.xfers)
    node._write_callback(UInt8MultiArray(data=[0, 0, 1]))
    assert len(chip.xfers) == n
    assert any('Invalid write msg format' in r['msg'] for r in ros.LOG)


def test_mock_mode_touches_no_spi(flash):
    node, chip = flash(mock_hardware=True)
    node._write_callback(UInt8MultiArray(data=[0, 0, 0, 1, 2]))
    assert node.read_data(0, 4) == [0, 0, 0, 0]
    node._wait_not_busy()
    node._write_enable()
    assert chip.opened is None and chip.xfers == []


def test_missing_spi_stops_the_node(flash):
    with pytest.raises(HardwareUnavailableError, match='W25Qxx SPI flash'):
        flash(FakeFlash(fail_open=True))


def test_spi_closed_on_shutdown(flash):
    node, chip = flash()
    node.destroy_node()
    assert chip.closed


def test_write_across_a_page_boundary_is_refused(flash, ros):
    node, chip = flash()
    node._write_callback(UInt8MultiArray(data=[0x00, 0x01, 0xFE] + [7] * 3))   # 0x1FE..0x200
    assert chip.mem == {}
    assert any('256-byte page boundary' in r['msg'] for r in ros.LOG)
    node._write_callback(UInt8MultiArray(data=[0x00, 0x01, 0x00] + [7] * 256)) # a whole page: fine
    assert len(chip.mem) == 256
