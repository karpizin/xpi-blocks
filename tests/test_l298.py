"""L298 / L293 driver: DC speed and direction, limits, watchdog, stop on exit. Uses gpiozero mock
pins, so the pin states are the real ones. The stepper mode is the C++ l298_stepper_node
(xpi_realtime, gtest in src/xpi_realtime/test)."""
import math

import pytest
from std_msgs.msg import Float32

from xpi_actuators import l298_driver_node as mod
from xpi_commons.actuator import started  # noqa: E402


@pytest.fixture
def make(ros):
    nodes = []

    def factory(**params):
        ros.OVERRIDES.update({'mock_hardware': True, **params})
        node = started(mod.L298DriverNode())
        nodes.append(node)
        return node
    yield factory
    for node in nodes:
        node.destroy_node()


def sub(node, topic):
    return next(s for s in node.subscriptions_ if s.topic == topic).callback


def dc_state(node, motor='a'):
    in1, in2 = getattr(node, f'motor_{motor}_in1'), getattr(node, f'motor_{motor}_in2')
    pwm = getattr(node, f'motor_{motor}_pwm')
    return int(in1.value), int(in2.value), (pwm.value if pwm else None)


# ---------------------------------------------------------------- DC
@pytest.fixture
def dc(make):
    return make(driver_mode='dc_dual', motor_a_pwm_pin=12, motor_b_pwm_pin=13)


@pytest.mark.parametrize('speed, state', [(0.6, (1, 0, 0.6)), (-0.25, (0, 1, 0.25)), (0.0, (0, 0, 0))])
def test_dc_direction_and_pwm(dc, speed, state):
    sub(dc, '~/motor_a/cmd_speed')(Float32(data=speed))
    assert dc_state(dc, 'a') == pytest.approx(state)
    assert dc_state(dc, 'b') == (0, 0, 0)                      # the other motor untouched


@pytest.mark.parametrize('speed, expected', [(3.0, 1.0), (-7.0, 1.0), (math.nan, 0.0),
                                             (math.inf, 0.0)])
def test_dc_clamps_and_nan_stops(dc, speed, expected):
    sub(dc, '~/motor_b/cmd_speed')(Float32(data=0.5))
    sub(dc, '~/motor_b/cmd_speed')(Float32(data=speed))
    assert dc_state(dc, 'b')[2] == pytest.approx(expected)


def test_dc_max_speed(make):
    node = make(driver_mode='dc_dual', motor_a_pwm_pin=12, max_speed=0.4)
    sub(node, '~/motor_a/cmd_speed')(Float32(data=0.9))
    assert dc_state(node, 'a') == pytest.approx((1, 0, 0.4))
    sub(node, '~/motor_a/cmd_speed')(Float32(data=-0.9))
    assert dc_state(node, 'a') == pytest.approx((0, 1, 0.4))


def test_dc_without_pwm_pin_is_on_off(make):
    node = make(driver_mode='dc_dual')
    sub(node, '~/motor_a/cmd_speed')(Float32(data=0.3))
    assert dc_state(node, 'a') == (1, 0, None)
    sub(node, '~/motor_a/cmd_speed')(Float32(data=-0.3))
    assert dc_state(node, 'a') == (0, 1, None)


def test_dc_watchdog_stops_a_silent_motor(dc):
    clock = [100.0]
    dc.watchdog._clock = lambda: clock[0]
    sub(dc, '~/motor_a/cmd_speed')(Float32(data=0.7))
    sub(dc, '~/motor_b/cmd_speed')(Float32(data=0.7))
    clock[0] += 0.3
    sub(dc, '~/motor_b/cmd_speed')(Float32(data=0.7))   # motor B keeps streaming
    dc._watchdog_tick()
    assert dc_state(dc, 'a')[2] == pytest.approx(0.7)       # 0.3 s < 0.5 s timeout
    clock[0] += 0.3
    dc._watchdog_tick()
    assert dc_state(dc, 'a') == (0, 0, 0)                   # A: 0.6 s silent -> stopped
    assert dc_state(dc, 'b')[2] == pytest.approx(0.7)       # B: fed 0.3 s ago


def test_dc_watchdog_disabled(make, ros):
    node = make(driver_mode='dc_dual', motor_a_pwm_pin=12, cmd_timeout=0.0)
    assert not node.watchdog.enabled
    assert any('watchdog DISABLED' in r['msg'] for r in ros.LOG)


def test_dc_stops_on_exit(ros):
    ros.OVERRIDES.update(mock_hardware=True, driver_mode='dc_dual', motor_a_pwm_pin=12, motor_b_pwm_pin=13)
    node = started(mod.L298DriverNode())
    a_pins = (node.motor_a_in1, node.motor_a_in2, node.motor_a_pwm)
    sub(node, '~/motor_a/cmd_speed')(Float32(data=-0.8))
    seen = []
    for dev in a_pins:      # record the last value written before close()
        orig = dev.close
        dev.close = (lambda d=dev, o=orig: (seen.append(d.value), o()))
    node.destroy_node()
    assert seen == [0, 0, 0]


def test_invalid_mode(make):
    with pytest.raises(ValueError, match='driver_mode'):
        make(driver_mode='servo')


# ---------------------------------------------------------------- stepper
def test_stepper_mode_points_to_the_cpp_node(make):
    """The stepper mode moved to xpi_realtime l298_stepper_node (real-time step thread)."""
    with pytest.raises(ValueError, match='l298_stepper_node'):
        make(driver_mode='stepper')


def test_default_mode_is_dc(make):
    node = make()
    assert node.driver_mode == 'dc_dual'


@pytest.mark.parametrize('value', [None, 'None', '', -1])
def test_optional_pwm_pin_from_launch(make, value):
    """l298.launch.py passes 'None' (a string) when no PWM pin is wired."""
    node = make(driver_mode='dc_dual', motor_a_pwm_pin=value, motor_b_pwm_pin='12')
    assert node.motor_a_pwm is None and node.motor_b_pwm is not None
