"""Barometric altitude, dew point and the BME280/BME680 derived topics."""
import pytest

from xpi_sensors import atmosphere as atm


def test_altitude_reference_points():
    assert atm.altitude_m(101325.0, 101325.0) == pytest.approx(0.0)
    # ICAO standard atmosphere: 898.7 hPa at 1000 m, 795.0 hPa at 2000 m
    assert atm.altitude_m(89876.0, 101325.0) == pytest.approx(1000.0, abs=1.0)
    assert atm.altitude_m(79501.0, 101325.0) == pytest.approx(2000.0, abs=2.0)
    assert atm.altitude_m(101325.0 - 100, 101325.0) == pytest.approx(8.4, abs=0.2)  # 1 hPa


def test_sea_level_roundtrip():
    p0 = atm.sea_level_pa(95000.0, 540.0)
    assert atm.altitude_m(95000.0, p0) == pytest.approx(540.0, abs=1e-6)


@pytest.mark.parametrize('t,rh,dp', [(20.0, 0.5, 9.3), (25.0, 0.8, 21.3), (0.0, 1.0, 0.0),
                                     (30.0, 0.3, 10.5), (-10.0, 0.7, -14.4)])
def test_dew_point(t, rh, dp):
    assert atm.dew_point_c(t, rh) == pytest.approx(dp, abs=0.15)


def test_dew_point_dry_air():
    assert atm.dew_point_c(20.0, 0.0) is None


@pytest.fixture
def bme280(ros):
    from xpi_sensors.bme280_node import BME280Node

    def make(**params):
        ros.OVERRIDES.update(mock_hardware=True, **params)
        return BME280Node()
    return make


def test_bme280_publishes_altitude_and_dew_point(bme280):
    node = bme280(sea_level_pressure=1013.25)
    node.timer_callback()
    p = node.press_publisher.messages[-1].fluid_pressure
    t = node.temp_publisher.messages[-1].temperature
    rh = node.hum_publisher.messages[-1].relative_humidity
    alt = node.derived.alt_pub.messages[-1].data
    assert alt == pytest.approx(atm.altitude_m(p, 101325.0), abs=1e-3)
    dew = node.derived.dew_pub.messages[-1]
    assert dew.temperature == pytest.approx(atm.dew_point_c(t, rh), abs=1e-3)
    assert dew.header.frame_id == 'bme280_link'


def test_set_altitude(bme280, ros):
    from std_msgs.msg import Float32
    node = bme280()
    sub = next(s for s in node.subscriptions_ if s.topic == '~/set_altitude')
    sub.callback(Float32(data=100.0))
    assert any('no pressure reading yet' in r['msg'] for r in ros.LOG)
    node.timer_callback()
    sub.callback(Float32(data=250.0))
    node.derived.publish(None, None, None, node.derived.last_pressure)
    assert node.derived.alt_pub.messages[-1].data == pytest.approx(250.0, abs=0.01)
    sub.callback(Float32(data=20000.0))
    assert any('outside -500..9000' in r['msg'] for r in ros.LOG)


def test_bad_sea_level_units(bme280):
    with pytest.raises(ValueError, match='hPa'):
        bme280(sea_level_pressure=101325.0)


def test_bme280_burst_read():
    """Raw data comes from one 8-byte read at 0xF7, not from separate byte reads."""
    import inspect

    import xpi_sensors.bme280_node as mod
    src = inspect.getsource(mod.BME280Node.timer_callback)
    assert 'read_i2c_block_data(self.address, self.BME280_REGISTER_PRESSDATA, 8)' in src
    assert 'read_byte_data' not in src


def test_bme680_mock(ros):
    from xpi_sensors.bme680_node import BME680Node
    ros.OVERRIDES.update(mock_hardware=True, sea_level_pressure=1005.0)
    node = BME680Node()
    node.timer_callback()
    assert node.press_pub.messages[-1].fluid_pressure == pytest.approx(100500.0, abs=60)
    assert abs(node.derived.alt_pub.messages[-1].data) < 5.0
    assert node.derived.dew_pub.messages and node.gas_pub.messages


def test_bme680_no_hardware(ros):
    from xpi_commons.hardware import HardwareUnavailableError
    from xpi_sensors.bme680_node import BME680Node
    with pytest.raises(HardwareUnavailableError):
        BME680Node()
