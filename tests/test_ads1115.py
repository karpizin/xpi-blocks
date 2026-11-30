"""ADS1115: conversions in a reader thread, no 0 V on errors, settings validated."""
import math
import struct
import time

import pytest


class AdsBus:
    """Single-shot ADS1115: each channel returns a fixed code, the OS bit is set at once."""
    mock_mode = False

    def __init__(self, codes, fail=()):
        self.codes, self.fail, self.mux = codes, set(fail), 0

    def write_i2c_block_data(self, addr, reg, data):
        if reg == 0x01:
            self.mux = ((data[0] << 8 | data[1]) >> 12) & 0b11      # channel of a 1xx_GND mux

    def read_i2c_block_data(self, addr, reg, length):
        if self.mux in self.fail:
            raise OSError('remote I/O error')
        if reg == 0x01:
            return [0x80, 0x00]                                     # OS bit: done
        return list(struct.pack('>h', self.codes[self.mux]))

    def close(self):
        pass


@pytest.fixture
def ads(ros, monkeypatch):
    import xpi_sensors.ads1115_node as mod
    made = []

    def make(codes, fail=(), **params):
        bus = AdsBus(codes, fail)
        monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: bus)
        ros.OVERRIDES.update(params)
        node = mod.ADS1115Node()
        node.stop_event.set()                   # stop the thread; the tests call sweep()
        node.reader.join(1.0)
        made.append(node)
        return node
    yield make
    for node in made:
        node.destroy_node()


def test_sweep_publishes_volts(ads):
    node = ads({0: 16384, 1: -8192}, channels=[0, 1], pga='1')   # 4.096 V full scale
    node.sweep()
    assert node.channel_publishers[0].messages[-1].data == pytest.approx(2.048)
    assert node.channel_publishers[1].messages[-1].data == pytest.approx(-1.024)
    assert node.all_channels_publisher.messages[-1].data == pytest.approx([2.048, -1.024])


def test_failed_channel_is_not_zero(ads):
    node = ads({0: 16384, 1: 100}, fail=[1], channels=[0, 1], pga='1')
    node.sweep()
    assert not node.channel_publishers[1].messages               # nothing, not 0 V
    arr = node.all_channels_publisher.messages[-1].data
    assert arr[0] == pytest.approx(2.048) and math.isnan(arr[1])


def test_reader_thread_publishes(ros, monkeypatch):
    import xpi_sensors.ads1115_node as mod
    monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: AdsBus({0: 1000}))
    ros.OVERRIDES.update(publish_rate=50.0, data_rate=860)
    node = mod.ADS1115Node()
    try:
        for _ in range(200):
            if len(node.channel_publishers[0].messages) >= 3:
                break
            time.sleep(0.01)
        assert len(node.channel_publishers[0].messages) >= 3
    finally:
        node.destroy_node()


@pytest.mark.parametrize('params,match', [
    (dict(channels=[4]), 'channels'),
    (dict(pga='3'), 'pga'),
    (dict(data_rate=100), 'data_rate'),
    (dict(channels=[0, 1, 2, 3], data_rate=8, publish_rate=10.0), 'publish_rate'),
])
def test_bad_settings_refused(ros, monkeypatch, params, match):
    import xpi_sensors.ads1115_node as mod
    monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: AdsBus({0: 0}))
    ros.OVERRIDES.update(params)
    with pytest.raises(ValueError, match=match):
        mod.ADS1115Node()
