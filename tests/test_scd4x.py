"""SCD4x: modes, data-ready polling, self-calibration, altitude/pressure and forced recalibration."""
import pytest

from xpi_sensors import scd4x


class Scd4xBus:
    """Answers SCD4x commands; records them with their data words."""

    def __init__(self, ready=True, frc_word=0x8000 + 25):
        self.cmds, self.ready, self.frc_word = [], ready, frc_word

    def send(self, addr, data):
        assert addr == 0x62
        cmd = (data[0] << 8) | data[1]
        self.cmds.append((cmd, scd4x.unpack_words(data[2:]) if len(data) > 2 else []))

    def recv(self, addr, n):
        cmd = self.cmds[-1][0]
        words = {scd4x.CMD_DATA_READY: [0x8006 if self.ready else 0x8000],
                 scd4x.CMD_READ: [812, int((21.5 + 45) * 65535 / 175), int(0.4 * 65535)],
                 scd4x.CMD_SERIAL: [1, 2, 3],
                 scd4x.CMD_FRC: [self.frc_word]}.get(cmd, [0])
        return scd4x.pack_words(words)[:n]

    def names(self):
        return [c for c, _ in self.cmds]


@pytest.fixture
def make(ros, monkeypatch, fast_sleep):
    import xpi_sensors.scd4x_node as mod

    def factory(bus=None, **params):
        bus = bus or Scd4xBus()
        monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: bus)
        ros.OVERRIDES.update(params)
        return mod.SCD4xNode(), bus
    return factory


def test_crc_and_words():
    assert scd4x.crc8([0xBE, 0xEF]) == 0x92
    assert scd4x.unpack_words(scd4x.pack_words([0x1234, 7])) == [0x1234, 7]


def test_start_sequence_and_read(make):
    node, bus = make()
    assert bus.names()[:5] == [scd4x.CMD_STOP, scd4x.CMD_SERIAL, scd4x.CMD_SET_ASC,
                               scd4x.CMD_SET_ALTITUDE, scd4x.CMD_START_PERIODIC]
    assert bus.cmds[2][1] == [1]                                   # self-calibration on
    node.timer_callback()
    assert node.co2_pub.messages[-1].data == 812
    assert node.temp_pub.messages[-1].temperature == pytest.approx(21.5, abs=0.01)
    assert node.hum_pub.messages[-1].relative_humidity == pytest.approx(0.4, abs=0.001)
    # the read is a plain command, not an SMBus register read that sends a stray 0x00
    assert bus.names()[-2:] == [scd4x.CMD_DATA_READY, scd4x.CMD_READ]


def test_not_ready_publishes_nothing(make):
    node, bus = make(bus=Scd4xBus(ready=False))
    node.timer_callback()
    assert not node.co2_pub.messages and bus.names()[-1] == scd4x.CMD_DATA_READY


def test_low_power_asc_off_altitude_pressure(make):
    node, bus = make(measurement_mode='low_power', automatic_self_calibration=False, altitude=850.0,
                     ambient_pressure=91500.0, pressure_topic='/bme280/pressure')
    calls = dict(bus.cmds)
    assert calls[scd4x.CMD_SET_ASC] == [0] and calls[scd4x.CMD_SET_ALTITUDE] == [850]
    assert scd4x.CMD_START_LOW_POWER in calls and calls[scd4x.CMD_SET_PRESSURE] == [915]
    assert node._health.stale_timeout == 90.0
    from sensor_msgs.msg import FluidPressure
    sub = next(s for s in node.subscriptions_ if s.topic == '/bme280/pressure')
    sub.callback(FluidPressure(fluid_pressure=100800.0))
    assert bus.cmds[-1] == (scd4x.CMD_SET_PRESSURE, [1008])


def test_single_shot(make):
    node, bus = make(measurement_mode='single_shot', publish_rate=0.1)
    assert scd4x.CMD_START_PERIODIC not in bus.names()
    node.timer_callback()                                          # first: only a trigger
    assert not node.co2_pub.messages and bus.names()[-1] == scd4x.CMD_SINGLE_SHOT
    node.timer_callback()                                          # read the previous, trigger again
    assert node.co2_pub.messages[-1].data == 812 and bus.names()[-1] == scd4x.CMD_SINGLE_SHOT


@pytest.mark.parametrize('params,match', [(dict(measurement_mode='turbo'), 'measurement_mode'),
                                          (dict(measurement_mode='single_shot', publish_rate=1.0), 'single_shot'),
                                          (dict(altitude=5000.0), 'altitude')])
def test_bad_params(make, params, match):
    with pytest.raises(ValueError, match=match):
        make(**params)


def test_forced_recalibration(make, ros):
    from std_msgs.msg import Int32
    node, bus = make()
    sub = next(s for s in node.subscriptions_ if s.topic == '~/calibrate')
    sub.callback(Int32(data=420))
    names = bus.names()
    i = names.index(scd4x.CMD_FRC)
    assert names[i - 1] == scd4x.CMD_STOP and names[i + 1] == scd4x.CMD_START_PERIODIC
    assert bus.cmds[i][1] == [420]
    assert any('correction +25 ppm' in r['msg'] for r in ros.LOG)
    bus.frc_word = 0xFFFF
    sub.callback(Int32(data=420))
    assert any('refused the forced recalibration' in r['msg'] for r in ros.LOG)
    sub.callback(Int32(data=5000))
    assert any('outside 400..2000' in r['msg'] for r in ros.LOG)


def test_mock(ros):
    from xpi_sensors.scd4x_node import SCD4xNode
    ros.OVERRIDES.update(mock_hardware=True)
    node = SCD4xNode()
    node.timer_callback()
    assert 400 <= node.co2_pub.messages[-1].data <= 1000
