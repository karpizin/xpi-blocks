"""L298 / L293 driver: DC speed and direction, limits, watchdog, stop on exit; stepper steps,
speed timing and the enable pin. Uses gpiozero mock pins, so the pin states are the real ones."""
import math
import threading
import time

import pytest
from std_msgs.msg import Float32, Int32

from xpi_actuators import l298_driver_node as mod


@pytest.fixture
def make(ros):
    nodes = []

    def factory(**params):
        ros.OVERRIDES.update({'mock_hardware': True, **params})
        node = mod.L298DriverNode()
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
    node = mod.L298DriverNode()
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
def coils(node):
    return [int(p.value) for p in node.pins[:4]]


def pause(seconds):
    threading.Event().wait(seconds)       # real time (the ros fixture may stub time.sleep)


def wait_until(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        pause(0.002)
    return False


def test_stepper_delay_from_speed(make):
    node = make(stepper_steps_per_revolution=200, stepper_motor_max_rpm=60, stepper_step_delay_s=0.002)
    assert node._calculate_stepper_delay(1.0) == pytest.approx(1 / 200)       # 200 steps/s
    assert node._calculate_stepper_delay(-0.25) == pytest.approx(1 / 50)
    assert node._calculate_stepper_delay(0.0) == 0.0
    node.stepper_motor_max_rpm = 6000
    assert node._calculate_stepper_delay(1.0) == pytest.approx(0.002)        # minimum delay


def test_stepper_full_step_sequence(make):
    node = make()
    seen = []
    for direction in (1, 1, 1, 1, -1):
        node._step_stepper(direction)
        seen.append(coils(node))
    # two-phase full step for IN1..IN4 = A+ A- B+ B-, and one step back
    assert seen == [[0, 1, 1, 0], [0, 1, 0, 1], [1, 0, 0, 1], [1, 0, 1, 0], [1, 0, 0, 1]]


def test_stepper_moves_the_commanded_steps(make):
    node = make(stepper_motor_max_rpm=600, stepper_step_delay_s=0.001, stepper_enable_pin=5)
    steps = []
    orig = node._step_stepper
    node._step_stepper = lambda d: (steps.append(d), orig(d))
    sub(node, '~/cmd_steps')(Int32(data=10))
    assert wait_until(lambda: len(steps) == 10)
    sub(node, '~/cmd_steps')(Int32(data=-3))
    assert wait_until(lambda: len(steps) == 13)
    pause(0.05)
    assert steps == [1] * 10 + [-1] * 3
    assert wait_until(lambda: coils(node) == [0, 0, 0, 0])                  # idle: coils off
    assert wait_until(lambda: not node.stepper_enable_device.value)        # and driver disabled


def test_stepper_speed_sets_the_step_rate(make):
    """Half speed must step at half the rate (it used to run every speed at full speed)."""
    node = make(stepper_steps_per_revolution=200, stepper_motor_max_rpm=60, stepper_step_delay_s=0.001)

    def rate(speed):
        times = []
        orig = node._step_stepper
        node._step_stepper = lambda d: (times.append(time.monotonic()), orig(d))
        sub(node, '~/cmd_speed')(Float32(data=speed))
        pause(0.4)
        node._step_stepper = orig
        sub(node, '~/cmd_speed')(Float32(data=0.0))
        pause(0.05)
        return (len(times) - 1) / (times[-1] - times[0])
    full, half = rate(1.0), rate(0.5)
    assert full == pytest.approx(200, rel=0.25)
    assert half == pytest.approx(100, rel=0.25)


def test_stepper_speed_watchdog(make):
    node = make()
    clock = [0.0]
    node.watchdog._clock = lambda: clock[0]
    sub(node, '~/cmd_speed')(Float32(data=0.5))
    assert node.current_speed_factor == 0.5
    clock[0] += 1.0
    node._watchdog_tick()
    assert node.current_speed_factor == 0.0


def test_stepper_thread_stops_on_exit(ros):
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.L298DriverNode()
    sub(node, '~/cmd_speed')(Float32(data=0.2))
    thread = node.motor_thread
    assert thread.is_alive()
    node.destroy_node()
    assert not thread.is_alive()
    assert not any(t is thread for t in threading.enumerate())
