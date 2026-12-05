"""Parameters that used to be declared but ignored now change what the node does."""
import json
import os
import sys
import types

import pytest
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, String
from xpi_commons.actuator import started  # noqa: E402


# --- INA219: shunt_ohms and max_amps set the calibration ---------------------------------------

def test_ina219_default_calibration():
    from xpi_sensors.ina219_node import ina219_calibration
    gain, cal, lsb_ma, power_lsb = ina219_calibration(0.1, 3.2)
    assert gain == 3                                   # 320 mV range
    assert lsb_ma * 32767 / 1000 >= 3.2 * 0.999        # full scale reaches max_amps
    assert power_lsb == pytest.approx(20 * lsb_ma / 1000)
    assert cal % 2 == 0


def test_ina219_high_current_shunt():
    from xpi_sensors.ina219_node import ina219_calibration
    gain, cal, lsb_ma, _ = ina219_calibration(0.01, 10.0)    # 100 mV at 10 A
    assert gain == 2
    assert lsb_ma == pytest.approx(10.0 / 32767 * 1000, rel=1e-3)
    assert abs(cal - 0.04096 / (lsb_ma / 1000 * 0.01)) < 1


def test_ina219_range_too_large():
    from xpi_sensors.ina219_node import ina219_calibration
    with pytest.raises(ValueError, match='smaller shunt'):
        ina219_calibration(0.1, 5.0)


# --- MPU9250: i2c_address reaches the driver ----------------------------------------------------

@pytest.fixture
def mpu(ros, monkeypatch):
    import xpi_sensors.mpu9250_node as mod
    made = []

    class FakeMPU:
        def __init__(self, **kw):
            made.append(kw)

        def configure(self):
            pass
    monkeypatch.setattr(mod, 'HAS_HARDWARE', True)
    monkeypatch.setattr(mod, 'MPU9250', FakeMPU)
    monkeypatch.setattr(mod, 'AK8963_ADDRESS', 0x0C, raising=False)
    return ros, mod, made


def test_mpu9250_address(mpu):
    ros, mod, made = mpu
    ros.OVERRIDES.update(i2c_address=0x69, mock_hardware=False)
    mod.MPU9250Node()
    assert made[-1]['address_mpu_master'] == 0x69


def test_mpu9250_bad_address(mpu):
    ros, mod, made = mpu
    ros.OVERRIDES.update(i2c_address=0x50, mock_hardware=False)
    with pytest.raises(ValueError, match='0x68 or 0x69'):
        mod.MPU9250Node()


# --- BNO055: i2c_bus selects the bus ---------------------------------------------------------

def test_blinka_i2c_other_bus(monkeypatch):
    fake = types.ModuleType('adafruit_extended_bus')
    fake.ExtendedI2C = lambda bus: ('extended', bus)
    monkeypatch.setitem(sys.modules, 'adafruit_extended_bus', fake)
    from xpi_commons.i2c_helper import blinka_i2c
    assert blinka_i2c(3) == ('extended', 3)


def test_bno055_uses_i2c_bus(ros, monkeypatch):
    import xpi_sensors.bno055_node as mod
    buses = []
    monkeypatch.setattr(mod, 'HAS_HARDWARE', True)
    monkeypatch.setattr(mod, 'blinka_i2c', lambda bus: buses.append(bus) or object())
    monkeypatch.setattr(mod, 'adafruit_bno055',
                        types.SimpleNamespace(BNO055_I2C=lambda i2c: object()), raising=False)
    ros.OVERRIDES.update(i2c_bus=3, mock_hardware=False)
    mod.BNO055Node()
    assert buses == [3]


# --- wind vane: v_ref scales the reading ----------------------------------------------------

@pytest.mark.parametrize('v_ref', [3.3, 5.0])
def test_wind_vane_v_ref(ros, v_ref):
    from xpi_sensors.wind_vane_node import WindVaneNode
    ros.OVERRIDES.update(v_ref=v_ref)
    node = WindVaneNode()
    node.voltage_callback(Float32(data=2.55 * v_ref / 3.3))     # just below the N threshold
    assert node.card_pub.messages[-1].data == 'N'


# --- joy_mapper: drive_type tank ------------------------------------------------------------

def _joy(axes):
    return Joy(axes=axes, buttons=[0] * 4)


def _joy_twist(ros, axes, **params):
    from xpi_inputs.joy_mapper_node import JoyMapperNode
    ros.OVERRIDES.update(params)
    node = JoyMapperNode()
    node.joy_callback(_joy(axes))
    return node.pub_cmd_vel.messages[-1]


def test_joy_tank_straight(ros):
    t = _joy_twist(ros, [0.0, 1.0, 0.0, 0.0, 1.0], drive_type='tank', scale_linear=0.5, scale_angular=2.0)
    assert (t.linear.x, t.angular.z) == pytest.approx((0.5, 0.0))


def test_joy_tank_spin(ros):
    t = _joy_twist(ros, [0.0, -1.0, 0.0, 0.0, 1.0], drive_type='tank', scale_linear=0.5, scale_angular=2.0)
    assert (t.linear.x, t.angular.z) == pytest.approx((0.0, 2.0))   # right track forward: turn left


def test_joy_arcade_unchanged(ros):
    t = _joy_twist(ros, [0.0, 0.5, 0.0, -0.5, 0.0], scale_linear=1.0, scale_angular=1.0)
    assert (t.linear.x, t.angular.z) == pytest.approx((0.5, -0.5))


def test_joy_bad_drive_type(ros):
    from xpi_inputs.joy_mapper_node import JoyMapperNode
    ros.OVERRIDES.update(drive_type='mecanum')
    with pytest.raises(ValueError):
        JoyMapperNode()


# --- buzzer: is_passive -------------------------------------------------------------------

@pytest.mark.parametrize('passive', [True, False])
def test_buzzer_kind(ros, passive):
    from gpiozero import Buzzer, TonalBuzzer
    from std_msgs.msg import Bool
    from xpi_actuators.buzzer_node import BuzzerNode
    ros.OVERRIDES.update(mock_hardware=True, is_passive=passive, gpio_pin=18)
    node = BuzzerNode()
    try:
        assert isinstance(node.buzzer, TonalBuzzer if passive else Buzzer)
        node.beep_callback(Bool(data=True))
        assert node.buzzer.is_active
        node.beep_callback(Bool(data=False))
        assert not node.buzzer.is_active
    finally:
        node.buzzer.close()


# --- TM1637: display_digits ----------------------------------------------------------------

@pytest.mark.parametrize('digits,text,shown', [(4, '12', '12  '), (4, 'HELLO', 'HELL'), (6, 'ABC', 'ABC   ')])
def test_tm1637_digits(ros, digits, text, shown):
    """Exactly display_digits digits are written (a longer text starts scrolling from its start)."""
    import xpi_actuators.tm1637_node as mod
    from xpi_actuators.lib.segment_text import seg7
    ros.OVERRIDES.update(mock_hardware=True, display_digits=digits)
    node = mod.TM1637Node()
    node.display_text_callback(String(data=text))
    assert node.display.segments == [seg7(c) for c in shown]


# --- VEML6070: integration_time -------------------------------------------------------------

class Bus:
    mock_mode = False

    def __init__(self):
        self.writes = []

    def write_byte(self, addr, value):
        self.writes.append((addr, value))

    def read_byte(self, addr):
        return 0


def test_veml6070_integration_time(ros, monkeypatch):
    import xpi_sensors.veml6070_node as mod
    bus = Bus()
    monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: bus)
    ros.OVERRIDES.update(integration_time=mod.VEML6070Node.IT_4)
    node = mod.VEML6070Node()
    assert bus.writes[0] == (0x38, (3 << 2) | 0x02)
    assert node.get_uv_level(4 * 600) == 'Moderate'     # 600 counts at 1T


def test_veml6070_bad_integration_time(ros, monkeypatch):
    import xpi_sensors.veml6070_node as mod
    monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: Bus())
    ros.OVERRIDES.update(integration_time=7)
    with pytest.raises(ValueError):
        mod.VEML6070Node()


# --- RTC monitor: i2c_bus picks the DS3231 hwmon --------------------------------------------

def test_find_ds3231_temp(tmp_path):
    from xpi_comms.rtc_monitor_node import find_ds3231_temp
    devices = tmp_path / 'devices'
    for h, name, dev in [('hwmon0', 'cpu_thermal', 'thermal_zone0'),
                         ('hwmon1', 'ds3231', '1-0068'), ('hwmon2', 'ds3231', '3-0068')]:
        (tmp_path / h).mkdir()
        (tmp_path / h / 'name').write_text(name + '\n')
        (devices / dev).mkdir(parents=True)
        os.symlink(devices / dev, tmp_path / h / 'device')
    assert find_ds3231_temp(1, str(tmp_path)) == str(tmp_path / 'hwmon1' / 'temp1_input')
    assert find_ds3231_temp(3, str(tmp_path)) == str(tmp_path / 'hwmon2' / 'temp1_input')
    assert find_ds3231_temp(4, str(tmp_path)) is None


# --- Piper: config_path and the voice's sample rate -------------------------------------------

def test_piper_config(ros, tmp_path, monkeypatch):
    import xpi_audio.piper_tts_node as mod
    monkeypatch.setattr(mod.PiperTtsNode, 'check_piper', lambda self: True)
    model = tmp_path / 'voice.onnx'
    cfg = tmp_path / 'custom.json'
    cfg.write_text(json.dumps({'audio': {'sample_rate': 16000}}))
    ros.OVERRIDES.update(model_path=str(model), config_path=str(cfg))
    node = mod.PiperTtsNode()
    assert node.sample_rate == 16000
    assert node.piper_command()[-2:] == ['--config', str(cfg)]


def test_piper_config_next_to_model(ros, tmp_path, monkeypatch):
    import xpi_audio.piper_tts_node as mod
    monkeypatch.setattr(mod.PiperTtsNode, 'check_piper', lambda self: True)
    model = tmp_path / 'voice.onnx'
    (tmp_path / 'voice.onnx.json').write_text(json.dumps({'audio': {'sample_rate': 22050}}))
    ros.OVERRIDES.update(model_path=str(model))
    assert mod.PiperTtsNode().sample_rate == 22050


def test_piper_no_config(ros, tmp_path, monkeypatch):
    import xpi_audio.piper_tts_node as mod
    monkeypatch.setattr(mod.PiperTtsNode, 'check_piper', lambda self: True)
    ros.OVERRIDES.update(model_path=str(tmp_path / 'missing.onnx'))
    node = mod.PiperTtsNode()
    assert node.sample_rate == mod.DEFAULT_SAMPLE_RATE and '--config' not in node.piper_command()


# --- direct GPIO servo ----------------------------------------------------------------------

def test_direct_servo(ros):
    import math as _m
    from xpi_actuators.direct_servo_node import DirectServoNode
    ros.OVERRIDES.update(mock_hardware=True, pin=18, initial_value=0.5)
    node = started(DirectServoNode())
    try:
        assert node.servo.value == pytest.approx(0.5)
        node.cmd_callback(Float32(data=3.0))
        assert node.servo.value == pytest.approx(1.0)              # clamped
        node.cmd_callback(Float32(data=_m.nan))
        assert node.servo.value is None                            # detached
    finally:
        node.destroy_node()


def test_direct_servo_bad_pulses(ros):
    from xpi_actuators.direct_servo_node import DirectServoNode
    ros.OVERRIDES.update(mock_hardware=True, min_pulse=0.002, max_pulse=0.001)
    with pytest.raises(ValueError):
        started(DirectServoNode())


# --- direct GPIO servo: command watchdog -----------------------------------------------------

class _Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _servo(ros, **params):
    from xpi_actuators.direct_servo_node import DirectServoNode
    ros.OVERRIDES.update(mock_hardware=True, **params)
    node = started(DirectServoNode())
    clock = _Clock()
    node.watchdog._clock = clock
    return node, clock


def test_direct_servo_watchdog_off_by_default(ros):
    node, clock = _servo(ros)
    try:
        assert not node.watchdog.enabled
        node.cmd_callback(Float32(data=0.6))
        clock.t += 60
        node._watchdog_tick()
        assert node.servo.value == pytest.approx(0.6)
    finally:
        node.destroy_node()


def test_direct_servo_watchdog_releases(ros):
    node, clock = _servo(ros, cmd_timeout=0.5)
    try:
        clock.t += 5
        node._watchdog_tick()
        assert node.servo.value == pytest.approx(0.0)              # not armed before a command
        node.cmd_callback(Float32(data=0.6))
        for _ in range(5):                                         # commands keep coming
            clock.t += 0.3
            node._watchdog_tick()
            node.cmd_callback(Float32(data=0.6))
        assert node.servo.value == pytest.approx(0.6)
        clock.t += 0.6
        node._watchdog_tick()
        assert node.servo.value is None                            # released
        assert any('no command in 0.50 s, releasing it' in r['msg'] for r in ros.LOG)
    finally:
        node.destroy_node()


def test_direct_servo_watchdog_failsafe_position(ros):
    node, clock = _servo(ros, cmd_timeout=0.5, failsafe_value=-0.2)
    try:
        node.cmd_callback(Float32(data=0.8))
        clock.t += 1
        node._watchdog_tick()
        assert node.servo.value == pytest.approx(-0.2)
        n = len(ros.LOG)
        node.cmd_callback(Float32(data=-0.2))                      # at the failsafe: not watched
        clock.t += 1
        node._watchdog_tick()
        assert len(ros.LOG) == n
    finally:
        node.destroy_node()


def test_direct_servo_watchdog_inactive_and_hold(ros):
    node, clock = _servo(ros, cmd_timeout=0.5, hold_on_deactivate=True, failsafe_value=0.1)
    try:
        node.cmd_callback(Float32(data=0.8))
        node.trigger_deactivate()
        assert node.servo.value == pytest.approx(0.1)              # watched: no holding at 0.8
        node.servo.value = 0.9
        clock.t += 1
        node._watchdog_tick()
        assert node.servo.value == pytest.approx(0.9)              # inactive: the tick does nothing
    finally:
        node.destroy_node()


@pytest.mark.parametrize('params', [dict(cmd_timeout=-1.0), dict(failsafe_value=1.5)])
def test_direct_servo_watchdog_bad_params(ros, params):
    from xpi_actuators.direct_servo_node import DirectServoNode
    ros.OVERRIDES.update(mock_hardware=True, **params)
    with pytest.raises(ValueError):
        started(DirectServoNode())
