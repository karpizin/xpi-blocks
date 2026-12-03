"""xpi_commons.run.run_node: quiet shutdown on SIGINT / SIGTERM, configuration errors, cleanup."""
import pytest
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from xpi_commons import run
from xpi_commons.hardware import hardware_unavailable


class Spins(Node):
    destroyed = 0

    def __init__(self):
        super().__init__('spins')
        self.closed = False

    def destroy_node(self):
        Spins.destroyed += 1
        super().destroy_node()


@pytest.fixture
def spin_raises(monkeypatch):
    calls = []

    def set_exc(exc):
        def spin(node):
            calls.append(node)
            raise exc
        monkeypatch.setattr(rclpy, 'spin', spin)
        return calls
    return set_exc


@pytest.mark.parametrize('exc', [KeyboardInterrupt(), ExternalShutdownException()])
def test_signals_end_quietly(ros, spin_raises, exc):
    calls = spin_raises(exc)
    Spins.destroyed = 0
    closed = []
    assert run.run_node(Spins, cleanup=lambda node: closed.append(node)) == 0
    assert len(calls) == 1 and closed == calls and Spins.destroyed == 1


def test_second_sigint_during_shutdown_is_ignored(ros, spin_raises):
    """ros2 launch: the terminal's SIGINT and the one launch forwards. The second arrives while
    the node shuts down; it must not raise inside cleanup / destroy_node."""
    import os
    import signal
    events = []

    class Node2(Node):
        def __init__(self):
            super().__init__('twice')

        def destroy_node(self):
            os.kill(os.getpid(), signal.SIGINT)          # the second Ctrl-C, right now
            events.append('destroyed')
            super().destroy_node()

    def cleanup(node):
        os.kill(os.getpid(), signal.SIGINT)
        events.append('cleaned')

    before = signal.getsignal(signal.SIGINT)
    spin_raises(KeyboardInterrupt())
    assert run.run_node(Node2, cleanup=cleanup) == 0
    assert events == ['cleaned', 'destroyed']
    assert signal.getsignal(signal.SIGINT) is before     # Ctrl-C works again afterwards
    with pytest.raises(KeyboardInterrupt):
        os.kill(os.getpid(), signal.SIGINT)              # delivered before the next bytecode
        for _ in range(1000):
            pass


def test_sigint_kept_when_asked(ros, spin_raises, monkeypatch):
    import signal
    monkeypatch.setenv('XPI_KEEP_SIGINT', '1')
    seen = []

    class Node3(Node):
        def __init__(self):
            super().__init__('keep')

        def destroy_node(self):
            seen.append(signal.getsignal(signal.SIGINT))
            super().destroy_node()

    spin_raises(KeyboardInterrupt())
    assert run.run_node(Node3) == 0
    assert seen[0] is not signal.SIG_IGN


def test_cleanup_failure_still_destroys(ros, spin_raises):
    spin_raises(KeyboardInterrupt())
    Spins.destroyed = 0

    def bad(node):
        raise OSError('port gone')
    assert run.run_node(Spins, cleanup=bad) == 0
    assert Spins.destroyed == 1
    assert any('cleanup failed: port gone' in r['msg'] for r in ros.LOG)


def test_bug_in_spin_is_not_swallowed(ros, spin_raises):
    spin_raises(ZeroDivisionError('bug'))
    Spins.destroyed = 0
    with pytest.raises(ZeroDivisionError):
        run.run_node(Spins)
    assert Spins.destroyed == 1                     # but the node is still cleaned up


class NeedsHardware(Node):
    def __init__(self):
        super().__init__('needs_hardware')
        hardware_unavailable(self, 'XYZ at 0x10', OSError('no ACK'))


class BadConfig(Node):
    def __init__(self, value=-1):
        super().__init__('bad_config')
        if value < 0:
            raise ValueError(f'value must be >= 0, got {value}')


class CustomError(Exception):
    pass


class CustomConfig(Node):
    def __init__(self):
        raise CustomError('broker URL missing')


def test_missing_hardware_exit_code(ros):
    assert run.run_node(NeedsHardware) == 1
    assert type(run.last_error).__name__ == 'HardwareUnavailableError'
    assert sum('XYZ at 0x10' in r['msg'] for r in ros.LOG) == 1        # logged once, by the node


def test_invalid_configuration(ros, spin_raises):
    assert run.run_node(BadConfig) == 1
    assert isinstance(run.last_error, ValueError)
    assert any('invalid configuration: value must be >= 0' in r['msg'] for r in ros.LOG)
    calls = spin_raises(KeyboardInterrupt())
    assert run.run_node(BadConfig, node_kwargs={'value': 3}) == 0 and len(calls) == 1
    assert run.last_error is None


class FloatParam(Node):
    def __init__(self):
        super().__init__('float_param')
        self.declare_parameter('refresh_rate', 4.0)


def test_wrong_parameter_type_is_a_config_error(ros, spin_raises):
    """``refresh_rate:=7`` (an integer for a float parameter): one fatal line, exit 1."""
    ros.OVERRIDES['refresh_rate'] = 7
    assert run.run_node(FloatParam) == 1
    assert type(run.last_error).__name__ == 'InvalidParameterTypeException'
    assert any('invalid configuration' in r['msg'] and 'refresh_rate' in r['msg'] for r in ros.LOG)
    ros.OVERRIDES['refresh_rate'] = 7.0
    spin_raises(KeyboardInterrupt())
    assert run.run_node(FloatParam) == 0


def test_converted_nodes_use_run_node(ros):
    """The nodes converted last: main() goes through run_node (wrong type -> exit 1, no traceback)."""
    from xpi_sensors import thermal_mlx90640_node, tf_serial_node
    ros.OVERRIDES['mock_hardware'] = True
    ros.OVERRIDES['refresh_rate'] = 7
    assert thermal_mlx90640_node.main() == 1
    ros.OVERRIDES['model'] = 'tf9000'
    ros.LOG.clear()
    assert tf_serial_node.main_tfmini_plus() == 1          # node_kwargs reach the node
    assert isinstance(run.last_error, ValueError)
    assert any(r['node'] == 'tfmini_plus_node' and 'tf9000' in r['msg'] for r in ros.LOG)


def test_custom_config_errors(ros):
    with pytest.raises(CustomError):
        run.run_node(CustomConfig)
    assert run.run_node(CustomConfig, config_errors=(CustomError,)) == 1


def test_logger_name():
    assert run._logger_name(BadConfig) == 'bad_config'
    assert run._logger_name(type('MQTTBridgeNode', (), {})) == 'mqtt_bridge_node'
    assert run._logger_name(type('BME280Node', (), {})) == 'bme280_node'


def test_every_node_main_uses_run_node():
    """New nodes should not bring the old boilerplate back."""
    import pathlib
    import re
    root = pathlib.Path(__file__).resolve().parents[1]
    allowed = {'mcp_server_node.py', 'xpi_top.py'}          # own threads / main loop
    offenders = []
    for path in list(root.glob('src/*/*/*.py')) + list(root.glob('projects/*/nodes/*.py')):
        text = path.read_text()
        if path.name not in allowed and re.search(r'^def main\b', text, re.M) and 'rclpy.spin(' in text:
            offenders.append(str(path.relative_to(root)))
    assert not offenders, 'use xpi_commons.run.run_node in main(): ' + ', '.join(offenders)
