"""Lifecycle actuators: hardware only in configure, commands only while active, a guaranteed stop.

The base class (xpi_commons.actuator.ActuatorNode) is checked with a fake actuator that records
what it is asked to do; then every node that moves things goes through the same cycle with
simulated GPIO / I2C: unconfigured -> configure -> activate -> deactivate -> activate ->
cleanup -> configure -> shutdown.
"""
import importlib

import pytest

from xpi_commons import run
from xpi_commons.actuator import ERROR, FAILURE, SUCCESS, ActuatorNode, started
from xpi_commons.hardware import HardwareUnavailableError

pytest.importorskip('gpiozero')
from gpiozero import Device  # noqa: E402
from std_msgs.msg import Float32, Float32MultiArray  # noqa: E402


class FakeActuator(ActuatorNode):
    """Records the hooks; ``moving`` is what a command set, ``fail`` makes a hook raise."""

    def __init__(self, fail=None):
        super().__init__('fake_actuator')
        self.calls, self.fail, self.moving = [], fail or {}, None
        self.create_subscription(Float32, '~/cmd', self.cmd, 10)

    def _hook(self, name):
        self.calls.append(name if name != 'stop_outputs' else f'stop:{self.stop_reason}')
        if name in self.fail:
            raise self.fail[name]

    def open_hardware(self):
        self._hook('open_hardware')
        self.moving = 0.0

    def stop_outputs(self):
        # a command arriving while the node stops must already be refused
        self.refused_during_stop = not self.accept_command()
        self._hook('stop_outputs')
        self.moving = 0.0

    def enable_outputs(self):
        self._hook('enable_outputs')

    def disable_outputs(self):
        self._hook('disable_outputs')

    def close_hardware(self):
        self._hook('close_hardware')
        self.moving = None

    def cmd(self, msg):
        if self.accept_command():
            self.moving = msg.data


def test_autostart_configures_then_activates(ros):
    node = started(FakeActuator())
    assert node.calls == ['open_hardware', 'stop:configure', 'disable_outputs', 'enable_outputs']
    assert node.active and node.lifecycle_state_ == 'active'
    node.cmd(Float32(data=0.5))
    assert node.moving == 0.5


def test_autostart_false_touches_nothing(ros):
    ros.OVERRIDES['autostart'] = False
    node = started(FakeActuator())
    assert node.calls == [] and node.lifecycle_state_ == 'unconfigured' and not node.hardware_open
    assert any('autostart is false' in r['msg'] for r in ros.LOG)


def test_commands_are_ignored_until_active_and_logged_once(ros):
    ros.OVERRIDES['autostart'] = False
    node = FakeActuator()
    node.cmd(Float32(data=1.0))
    node.cmd(Float32(data=1.0))
    assert node.moving is None
    warns = [r for r in ros.LOG if r['level'] == 'warn' and 'command ignored' in r['msg']]
    assert len(warns) == 1 and 'unconfigured' in warns[0]['msg'] and 'activate' in warns[0]['msg']
    assert node.trigger_configure() == SUCCESS
    node.cmd(Float32(data=1.0))
    assert node.moving == 0.0                     # inactive: still stopped
    assert node.trigger_activate() == SUCCESS
    node.cmd(Float32(data=0.3))
    assert node.moving == 0.3


def test_deactivate_stops_first_and_refuses_commands(ros):
    node = started(FakeActuator())
    node.cmd(Float32(data=0.8))
    node.calls.clear()
    assert node.trigger_deactivate() == SUCCESS
    assert node.calls == ['stop:deactivate', 'disable_outputs'] and node.moving == 0.0
    assert node.refused_during_stop
    node.cmd(Float32(data=0.8))
    assert node.moving == 0.0
    assert node.trigger_activate() == SUCCESS     # and back
    node.cmd(Float32(data=0.2))
    assert node.moving == 0.2


def test_a_failing_stop_still_disables_and_closes(ros):
    node = started(FakeActuator())
    node.fail['stop_outputs'] = OSError('I2C gone')
    node.calls.clear()
    assert node.trigger_deactivate() == ERROR
    # deactivate: stop (fails), disable anyway; on_error: again, then close
    assert node.calls == ['stop:deactivate', 'disable_outputs', 'stop:error', 'disable_outputs',
                          'close_hardware']
    assert node.lifecycle_state_ == 'unconfigured' and not node.hardware_open
    assert any(r['level'] == 'error' and 'I2C gone' in r['msg'] for r in ros.LOG)


@pytest.mark.parametrize('exc, raised', [
    (HardwareUnavailableError('no TB6612'), HardwareUnavailableError),
    (ValueError('bad pin'), ValueError),
    (OSError('bus 1 missing'), HardwareUnavailableError),
])
def test_configure_failure(ros, exc, raised):
    node = FakeActuator(fail={'open_hardware': exc})
    with pytest.raises(raised):
        node.xpi_autostart()
    assert node.calls == ['open_hardware', 'close_hardware']    # what was opened is released
    assert node.lifecycle_state_ == 'unconfigured' and node.configure_error is exc


def test_run_node_exits_1_when_configure_fails(ros, monkeypatch):
    class Broken(FakeActuator):
        def __init__(self):
            super().__init__(fail={'open_hardware': HardwareUnavailableError('missing')})
    assert run.run_node(Broken) == 1
    assert isinstance(run.last_error, HardwareUnavailableError)
    assert ros.NODES[-1].destroyed


def test_run_node_activates(ros):
    assert run.run_node(FakeActuator) == 0
    node = ros.NODES[-1]
    assert node.calls[:4] == ['open_hardware', 'stop:configure', 'disable_outputs', 'enable_outputs']
    # destroyed without a transition (Ctrl-C): stopped, disabled, closed
    assert node.calls[4:] == ['stop:shutdown', 'disable_outputs', 'close_hardware']


def test_shutdown_cleanup_and_reconfigure(ros):
    node = started(FakeActuator())
    assert node.trigger_deactivate() == SUCCESS and node.trigger_cleanup() == SUCCESS
    assert node.calls[-1] == 'close_hardware' and not node.hardware_open
    node.calls.clear()
    assert node.trigger_configure() == SUCCESS and node.trigger_activate() == SUCCESS
    assert node.calls == ['open_hardware', 'stop:configure', 'disable_outputs', 'enable_outputs']
    node.calls.clear()
    assert node.trigger_shutdown() == SUCCESS
    assert node.calls == ['stop:shutdown', 'disable_outputs', 'close_hardware']
    assert node.lifecycle_state_ == 'finalized'
    node.calls.clear()
    node.destroy_node()
    assert node.calls == []                       # already closed


def test_activate_failure_stops_again(ros):
    ros.OVERRIDES['autostart'] = False
    node = FakeActuator(fail={'enable_outputs': OSError('STBY pin busy')})
    assert node.trigger_configure() == SUCCESS
    node.calls.clear()
    assert node.trigger_activate() == FAILURE
    assert node.calls == ['enable_outputs', 'stop:error', 'disable_outputs']
    assert node.lifecycle_state_ == 'inactive' and not node.active


# ---------- every lifecycle actuator ----------

class RecordingBus:
    def __init__(self):
        self.ops = []

    def write_byte_data(self, addr, reg, value):
        self.ops.append((reg, value))

    def read_byte_data(self, addr, reg):
        return 0

    def write_i2c_block_data(self, addr, reg, data):
        self.ops.append((reg, list(data)))

    def close(self):
        self.ops.append('close')


def channel_off_tick(bus, ch):
    """The OFF tick last written to a PCA9685 channel (0 = off); None if never written."""
    for op in reversed(bus.ops):
        if op == (0xFD, 0x10):
            return 0
        if isinstance(op, tuple) and op[0] == 0x06 + 4 * ch and isinstance(op[1], list):
            on_h, off_l, off_h = op[1][1], op[1][2], op[1][3]
            if off_h & 0x10:
                return 0
            return 4096 if on_h & 0x10 else off_l | (off_h & 0x0F) << 8
    return None


class FakeServo:
    """gpiozero.Servo stand-in: value None = detached (no pulses)."""
    def __init__(self, pin, initial_value=0.0, **kw):
        self.pin, self.value, self.closed = pin, initial_value, False

    def detach(self):
        self.value = None

    def close(self):
        self.closed = True


def _tb6612(node, v=None):
    if v is not None:
        node.motor_a_callback(Float32(data=v))
    return node.motor_a_pwm.value if node.motor_a_pwm else None


def _l298(node, v=None):
    if v is not None:
        node.cmd_motor_a_speed_callback(Float32(data=v))
    return (node.motor_a_in1.value or node.motor_a_in2.value) if node.motor_a_in1 else None


def _vnh(node, v=None):
    if v is not None:
        node.motor_a_callback(Float32(data=v))
    return node.mot_a_pwm.value if node.mot_a_pwm else None


def _pca_motor(node, v=None):
    if v is not None:
        node.motor_a_callback(Float32(data=v))
    return None if node.bus is None else channel_off_tick(node.test_bus, 0)


def _pca(node, v=None):
    if v is not None:
        node.cmd_callback(Float32MultiArray(data=[v]))
    return None if node.bus is None else channel_off_tick(node.test_bus, 0)


def _esc(node, v=None):
    if v is not None:
        node.cmd_callback(Float32(data=v))
    return None if node.esc is None else (node.esc.value - node.stop_value)


def _servo(node, v=None):
    if v is not None:
        node.cmd_callback(Float32(data=v))
    return None if node.servo is None else (node.servo.value is not None and node.servo.value != 0.0)


# module, class, overrides, output(node, command) -> truthy when moving, gpiozero mock?
ACTUATORS = [
    ('xpi_actuators.tb6612_driver_node', 'TB6612DriverNode', {'mock_hardware': True, 'stby_pin': 25}, _tb6612, 'gpio'),
    ('xpi_actuators.l298_driver_node', 'L298DriverNode', {'mock_hardware': True}, _l298, 'gpio'),
    ('xpi_actuators.vnh2sp30_node', 'VNH2SP30Node', {'mock_hardware': True, 'motor_a_en_pin': 20}, _vnh, 'gpio'),
    ('xpi_actuators.pca9685_motor_node', 'PCA9685MotorNode', {}, _pca_motor, 'bus'),
    ('xpi_actuators.pca9685_node', 'PCA9685Node', {}, _pca, 'bus'),
    ('xpi_actuators.esc_driver_node', 'ESCDriverNode', {'stop_value': -1.0}, _esc, 'servo'),
    ('xpi_actuators.direct_servo_node', 'DirectServoNode', {'initial_value': 0.0}, _servo, 'servo'),
]


@pytest.fixture
def make_actuator(ros, monkeypatch):
    made = []

    def make(module_name, cls_name, overrides, kind):
        ros.OVERRIDES.update(overrides)
        mod = importlib.import_module(module_name)
        bus = RecordingBus()
        if kind == 'bus':
            monkeypatch.setattr(mod, 'get_smbus', lambda *a, **k: bus)
        if kind == 'servo':
            monkeypatch.setattr(mod, 'Servo', FakeServo)
        node = getattr(mod, cls_name)()
        node.test_bus = bus
        made.append(node)
        return node
    yield make
    Device.pin_factory = None


@pytest.mark.parametrize('module_name, cls_name, overrides, output, kind', ACTUATORS,
                         ids=[a[1] for a in ACTUATORS])
def test_actuator_lifecycle_cycle(ros, make_actuator, module_name, cls_name, overrides, output, kind):
    ros.OVERRIDES['autostart'] = False
    node = make_actuator(module_name, cls_name, overrides, kind)
    assert not node.hardware_open and output(node) is None     # unconfigured: hardware untouched
    assert node.test_bus.ops == []

    assert node.trigger_configure() == SUCCESS
    assert not output(node)                                       # opened, stopped
    assert not output(node, 0.7)                                  # inactive: command ignored

    assert node.trigger_activate() == SUCCESS
    assert output(node, 0.7)                                      # active: it moves

    assert node.trigger_deactivate() == SUCCESS
    assert not output(node)                                       # guaranteed stop
    assert not output(node, 0.7)                                  # and stays stopped

    assert node.trigger_activate() == SUCCESS and output(node, 0.6)
    assert node.trigger_deactivate() == SUCCESS and node.trigger_cleanup() == SUCCESS
    assert not node.hardware_open and output(node) is None

    assert node.trigger_configure() == SUCCESS and node.trigger_activate() == SUCCESS
    assert output(node, 0.5)
    assert node.trigger_shutdown() == SUCCESS
    assert node.lifecycle_state_ == 'finalized' and output(node) is None
    if kind == 'bus':
        assert node.test_bus.ops[-1] == 'close'


def test_tb6612_stby_follows_the_state(ros, make_actuator):
    ros.OVERRIDES['autostart'] = False
    node = make_actuator(*ACTUATORS[0][:3], 'gpio')
    node.trigger_configure()
    stby = Device.pin_factory.pin(25)
    assert stby.state == 0                    # standby until activate (was HIGH at start before)
    node.trigger_activate()
    assert stby.state == 1
    node.trigger_deactivate()
    assert stby.state == 0


def test_vnh2sp30_enable_follows_the_state(ros, make_actuator):
    ros.OVERRIDES['autostart'] = False
    node = make_actuator(*ACTUATORS[2][:3], 'gpio')
    node.trigger_configure()
    en = Device.pin_factory.pin(20)
    assert en.state == 0
    node.trigger_activate()
    assert en.state == 1
    node.trigger_deactivate()
    assert en.state == 0


@pytest.mark.parametrize('idx', [4, 6], ids=['PCA9685Node', 'DirectServoNode'])
def test_servos_hold_on_deactivate_when_asked(ros, make_actuator, idx):
    module_name, cls_name, overrides, output, kind = ACTUATORS[idx]
    node = make_actuator(module_name, cls_name, {**overrides, 'hold_on_deactivate': True}, kind)
    started(node)
    assert output(node, 0.7)
    held = output(node)
    node.trigger_deactivate()
    assert output(node) and output(node) == held      # still holding the position
    assert output(node, 0.2) == held                  # and commands are ignored
    node.trigger_shutdown()
    assert output(node) is None               # shutdown releases in any case


def test_esc_keeps_stop_pulses_when_inactive(ros, make_actuator):
    node = started(make_actuator(*ACTUATORS[5][:3], 'servo'))
    node.cmd_callback(Float32(data=0.5))
    node.trigger_deactivate()
    assert node.esc is not None and node.esc.value == -1.0 and not node.esc.closed


def test_direct_servo_starts_without_pulses(ros, make_actuator):
    ros.OVERRIDES['autostart'] = False
    node = make_actuator(*ACTUATORS[6][:3], 'servo')
    node.trigger_configure()
    assert node.servo.value is None           # claimed but limp: it does not jump at configure
    node.trigger_activate()
    assert node.servo.value == 0.0            # initial_value on activate


def test_every_motor_node_is_a_lifecycle_actuator():
    """Nodes that drive motors, ESCs or servos from xpi_actuators: all are ActuatorNodes."""
    for module_name, cls_name, *_ in ACTUATORS:
        mod = importlib.import_module(module_name)
        assert issubclass(getattr(mod, cls_name), ActuatorNode), cls_name


def _fatals(ros, text):
    return [r for r in ros.LOG if r['level'] == 'fatal' and text in r['msg']]


def test_an_unlogged_hardware_error_is_logged_once(ros):
    """get_smbus raises HardwareUnavailableError without logging: the node used to exit 1
    in silence."""
    node = FakeActuator(fail={'open_hardware': HardwareUnavailableError('Cannot open I2C bus 1')})
    with pytest.raises(HardwareUnavailableError):
        node.xpi_autostart()
    assert len(_fatals(ros, 'Cannot open I2C bus 1')) == 1


def test_a_logged_hardware_error_is_not_repeated(ros):
    from xpi_commons.hardware import hardware_unavailable

    class Missing(FakeActuator):
        def open_hardware(self):
            hardware_unavailable(self, 'TB6612 motor GPIO', OSError('no pin factory'))
    assert run.run_node(Missing) == 1
    assert len(_fatals(ros, 'TB6612 motor GPIO')) == 1


def test_run_node_logs_an_unlogged_error_from_a_constructor(ros):
    from rclpy.node import Node

    class Plain(Node):
        def __init__(self):
            super().__init__('plain')
            raise HardwareUnavailableError('Cannot open I2C bus 3')
    assert run.run_node(Plain) == 1
    assert len(_fatals(ros, 'Cannot open I2C bus 3')) == 1
