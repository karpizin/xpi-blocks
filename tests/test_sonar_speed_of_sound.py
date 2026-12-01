"""HC-SR04: speed of sound from the air temperature and humidity."""
import pytest

from xpi_sensors import sonar_node as mod


def test_speed_of_sound():
    assert mod.speed_of_sound(20.0) == pytest.approx(343.5, abs=0.2)
    assert mod.speed_of_sound(0.0) == pytest.approx(331.4)
    assert mod.speed_of_sound(20.0, 1.0) - mod.speed_of_sound(20.0, 0.0) == pytest.approx(1.24)
    # error of the fixed gpiozero value at 5 degC over 2 m
    assert 2.0 * mod.GPIOZERO_SPEED_OF_SOUND / mod.speed_of_sound(5.0) == pytest.approx(2.05, abs=0.01)


@pytest.fixture
def node(ros):
    def make(**params):
        ros.OVERRIDES.update(mock_hardware=True, **params)
        return mod.SonarNode()
    return make


def test_parameter_sets_speed(node):
    n = node(temperature=0.0)
    assert n.sensor.speed_of_sound == pytest.approx(331.4)


def test_topics_update_speed(node):
    from sensor_msgs.msg import RelativeHumidity, Temperature
    n = node(temperature_topic='/bme280/temperature', humidity_topic='/bme280/humidity')
    subs = {s.topic: s for s in n.subscriptions_}
    subs['/bme280/temperature'].callback(Temperature(temperature=30.0))
    assert n.sensor.speed_of_sound == pytest.approx(331.4 + 18.18)
    subs['/bme280/humidity'].callback(RelativeHumidity(relative_humidity=0.5))
    assert n.sensor.speed_of_sound == pytest.approx(331.4 + 18.18 + 0.62)
    subs['/bme280/temperature'].callback(Temperature(temperature=float('nan')))
    subs['/bme280/temperature'].callback(Temperature(temperature=500.0))
    assert n.air_temperature == 30.0


def test_bad_temperature(node):
    with pytest.raises(ValueError, match='temperature'):
        node(temperature=150.0)
