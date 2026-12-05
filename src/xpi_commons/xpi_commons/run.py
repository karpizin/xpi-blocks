"""``run_node``: the ``main()`` of every xpi node.

    def main(args=None):
        return run_node(MyNode, args)

It replaces the init / spin / destroy / shutdown boilerplate and gets the edge cases right:

* Ctrl-C (SIGINT) and ``ros2 launch`` stopping the node (SIGTERM; rclpy then raises
  ExternalShutdownException from spin) both end quietly, without a traceback;
* a node that cannot find its hardware (``hardware_unavailable`` already logged why) or whose
  parameters are invalid (ValueError; a parameter of the wrong type, e.g. ``rate:=7`` for a
  float, or rejected by a parameter range; plus ``config_errors``) exits with code 1 and one fatal
  log line instead of a traceback;
* a lifecycle actuator (xpi_commons.actuator.ActuatorNode) is configured and activated right
  after it is created (unless autostart:=false), with the same exit code 1 when that fails;
* ``cleanup(node)`` (close a port, stop a stream) runs before the node is destroyed, also when
  spin ended with an error, and a failing cleanup does not keep the node from shutting down;
* ``rclpy.try_shutdown()``: no "rcl_shutdown already called" error after a signal;
* a second Ctrl-C while shutting down is ignored. ``ros2 launch`` forwards the SIGINT that the
  terminal already sent to the whole process group, so every node gets two; the second one used
  to raise KeyboardInterrupt inside ``destroy_node`` / ``cleanup`` and print a traceback (and
  could skip the cleanup).
"""
import os
import re
import signal
import threading

import rclpy
from rclpy.exceptions import (InvalidParameterTypeException, InvalidParameterValueException,
                              ParameterUninitializedException)
from rclpy.executors import ExternalShutdownException

from xpi_commons.hardware import HardwareUnavailableError


# Raised while declaring parameters from a wrong command line / YAML: the user's input, not a bug.
_PARAMETER_ERRORS = (InvalidParameterTypeException, InvalidParameterValueException,
                     ParameterUninitializedException)

# The exception that made the last run_node() return 1, for tests (they cannot see it otherwise).
last_error = None


def run_node(node_cls, args=None, *, cleanup=None, config_errors=(), node_kwargs=None):
    """Create ``node_cls(**node_kwargs)``, spin it until shutdown; returns the exit code."""
    global last_error
    last_error = None
    node = None
    try:
        rclpy.init(args=args)
        try:
            node = node_cls(**(node_kwargs or {}))
            start = getattr(node, 'xpi_autostart', None)     # ActuatorNode: configure + activate
            if start is not None:
                start()
        except HardwareUnavailableError as e:
            last_error = e
            if not e.logged:                            # e.g. from get_smbus: say why once
                rclpy.logging.get_logger(_logger_name(node_cls, node_kwargs)).fatal(str(e))
            return 1
        except (ValueError, *_PARAMETER_ERRORS, *config_errors) as e:
            last_error = e
            rclpy.logging.get_logger(_logger_name(node_cls, node_kwargs)).fatal(f'invalid configuration: {e}')
            return 1
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        restore = _ignore_sigint()
        try:
            if node is not None:
                if cleanup is not None:
                    try:
                        cleanup(node)
                    except Exception as e:  # noqa: BLE001 - still destroy the node
                        node.get_logger().warning(f'cleanup failed: {e}')
                node.destroy_node()
            rclpy.try_shutdown()
        finally:
            restore()
    return 0


def _ignore_sigint():
    """Ignore SIGINT while the node shuts down; returns the function that undoes it.

    Only the main thread may change signal handlers (a node run from a test thread keeps them).
    Afterwards Python's own handler comes back (Ctrl-C = KeyboardInterrupt), not rclpy's, which
    belongs to the context that has just been shut down. Set XPI_KEEP_SIGINT=1 to keep the
    second SIGINT, e.g. to break out of a cleanup that hangs.
    """
    if threading.current_thread() is not threading.main_thread() or os.environ.get('XPI_KEEP_SIGINT'):
        return lambda: None
    previous = signal.signal(signal.SIGINT, signal.SIG_IGN)

    def restore():
        # None: the handler was installed outside Python (rclpy's C handler)
        signal.signal(signal.SIGINT, previous if previous is not None else signal.default_int_handler)
    return restore


def _logger_name(node_cls, node_kwargs=None):
    """For the log line of a node that could not be created: the node name passed in
    ``node_kwargs`` (one class behind several executables), else its module (``vl53l1x_node``),
    or the class name in snake case for a script run directly."""
    for key in ('name', 'node_name'):
        if isinstance((node_kwargs or {}).get(key), str):
            return node_kwargs[key]
    module = node_cls.__module__.rsplit('.', 1)[-1]
    if module not in ('__main__', '') and not module.startswith('test'):
        return module
    name = re.sub(r'([A-Z]+)([A-Z][a-z])', r'\1_\2', node_cls.__name__)
    return re.sub(r'([a-z0-9])([A-Z])', r'\1_\2', name).lower()
