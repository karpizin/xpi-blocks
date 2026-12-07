"""PCA9685 drivers write each channel's ON/OFF registers in one I2C transaction."""
import pytest
from std_msgs.msg import Float32, Float32MultiArray
from xpi_commons.actuator import started  # noqa: E402


class RecordingBus:
    def __init__(self):
        self.ops = []

    def write_byte_data(self, addr, reg, value):
        self.ops.append(('byte', addr, reg, value))

    def read_byte_data(self, addr, reg):
        return 0x00

    def write_i2c_block_data(self, addr, reg, data):
        self.ops.append(('block', addr, reg, list(data)))


@pytest.fixture
def bus(monkeypatch):
    b = RecordingBus()
    import xpi_actuators.pca9685_node as servo
    import xpi_actuators.pca9685_motor_node as motor
    monkeypatch.setattr(servo, 'get_smbus', lambda *a, **k: b)
    monkeypatch.setattr(motor, 'get_smbus', lambda *a, **k: b)
    return b


def _led_writes(bus):
    """Writes that touch LEDn registers (0x06..0x45)."""
    return [op for op in bus.ops if 0x06 <= op[2] <= 0x45]


def test_auto_increment_enabled(ros, bus):
    from xpi_actuators.pca9685_node import PCA9685Node
    started(PCA9685Node())
    mode1 = [op for op in bus.ops if op[:3] == ('byte', 0x40, 0x00)]
    assert mode1[-1][3] & 0x20
    # configure leaves every channel off: the chip keeps its last pulses across restarts
    assert bus.ops[-1] == ('byte', 0x40, 0xFD, 0x10)


@pytest.mark.parametrize('duty, regs', [
    (0.5, [0x00, 0x00, 0xFF, 0x07]),     # off tick 2047
    (0.0, [0x00, 0x00, 0x00, 0x10]),     # full OFF bit
    (1.0, [0x00, 0x10, 0x00, 0x00]),     # full ON bit
])
def test_servo_node_single_block_write(ros, bus, duty, regs):
    from xpi_actuators.pca9685_node import PCA9685Node
    node = started(PCA9685Node())
    bus.ops.clear()
    node.cmd_callback(Float32MultiArray(data=[float('nan'), duty]))
    assert _led_writes(bus) == [('block', 0x40, 0x06 + 4, regs)]


def test_motor_node_single_block_writes(ros, bus):
    from xpi_actuators.pca9685_motor_node import PCA9685MotorNode
    node = started(PCA9685MotorNode())
    bus.ops.clear()
    node.motor_a_callback(Float32(data=0.5))
    writes = _led_writes(bus)
    assert writes and all(op[0] == 'block' and len(op[3]) == 4 for op in writes)


# ---------- command watchdog (an ESC or a motor on a channel must stop) ----------

class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def channel_duty(bus, ch):
    """Duty last written to a channel: 0.0 off, 1.0 on, else OFF tick / 4095; None if never."""
    for op in reversed(bus.ops):
        if op[:3] == ('byte', 0x40, 0xFD) and op[3] == 0x10:
            return 0.0
        if op[0] == 'block' and op[2] == 0x06 + 4 * ch:
            on_l, on_h, off_l, off_h = op[3]
            if off_h & 0x10:
                return 0.0
            if on_h & 0x10:
                return 1.0
            return round((off_l | (off_h & 0x0F) << 8) / 4095, 3)
    return None


@pytest.fixture
def make_pca(ros, bus):
    def make(**params):
        from xpi_actuators.pca9685_node import PCA9685Node
        ros.OVERRIDES.update(params)
        node = started(PCA9685Node())
        clock = Clock()
        node.watchdog._clock = clock
        return node, clock
    return make


def send(node, *duties):
    node.cmd_callback(Float32MultiArray(data=list(duties)))


def test_watchdog_off_by_default(make_pca, bus):
    node, clock = make_pca()
    assert not node.watchdog.enabled
    send(node, 0.075)
    clock.t += 60
    node._watchdog_tick()
    assert channel_duty(bus, 0) == 0.075          # a servo set once stays where it is


def test_a_silent_channel_is_turned_off(make_pca, bus, ros):
    node, clock = make_pca(cmd_timeout=0.5)
    send(node, 0.0, 0.08)                          # ESC on channel 1
    clock.t += 0.4
    node._watchdog_tick()
    assert channel_duty(bus, 1) == 0.08            # still within the timeout
    clock.t += 0.2
    node._watchdog_tick()
    assert channel_duty(bus, 1) == 0.0             # stopped
    assert any('no command for channel 1' in r['msg'] for r in ros.LOG)
    send(node, float('nan'), 0.09)                 # a new command drives it again
    assert channel_duty(bus, 1) == 0.09


def test_streaming_commands_keep_the_channel_alive(make_pca, bus):
    node, clock = make_pca(cmd_timeout=0.5)
    for _ in range(10):
        send(node, float('nan'), 0.08)
        clock.t += 0.3
        node._watchdog_tick()
    assert channel_duty(bus, 1) == 0.08


def test_failsafe_value_instead_of_off(make_pca, bus):
    node, clock = make_pca(cmd_timeout=0.5, failsafe_value=0.075)   # 1.5 ms at 50 Hz: neutral
    send(node, float('nan'), 0.09)
    clock.t += 1.0
    node._watchdog_tick()
    assert channel_duty(bus, 1) == 0.075
    send(node, float('nan'), 0.075)               # at neutral already: nothing to watch
    clock.t += 5.0
    bus.ops.clear()
    node._watchdog_tick()
    assert bus.ops == []


def test_only_the_watched_channels(make_pca, bus):
    node, clock = make_pca(cmd_timeout=0.5, watched_channels=[1])
    send(node, 0.06, 0.08)                         # servo on 0, ESC on 1
    clock.t += 1.0
    node._watchdog_tick()
    assert channel_duty(bus, 0) == 0.06 and channel_duty(bus, 1) == 0.0


def test_hold_on_deactivate_still_stops_watched_channels(make_pca, bus):
    node, clock = make_pca(cmd_timeout=0.5, watched_channels=[1], hold_on_deactivate=True)
    send(node, 0.06, 0.08)
    node.trigger_deactivate()
    assert channel_duty(bus, 0) == 0.06            # the servo holds
    assert channel_duty(bus, 1) == 0.0             # the ESC stops


def test_inactive_node_does_not_act(make_pca, bus):
    node, clock = make_pca(cmd_timeout=0.5, hold_on_deactivate=True, watched_channels=[1])
    send(node, 0.06)
    node.trigger_deactivate()
    clock.t += 5
    bus.ops.clear()
    node._watchdog_tick()
    assert bus.ops == []


@pytest.mark.parametrize('params', [{'cmd_timeout': -1.0}, {'cmd_timeout': float('inf')},
                                    {'watched_channels': [16]}, {'failsafe_value': 1.5}])
def test_bad_watchdog_parameters(ros, bus, params):
    from xpi_actuators.pca9685_node import PCA9685Node
    ros.OVERRIDES.update(params)
    with pytest.raises(ValueError):
        PCA9685Node()
