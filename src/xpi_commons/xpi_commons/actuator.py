"""ActuatorNode: a managed (lifecycle) node for anything that moves: motors, ESCs, servos.

What the outputs do in each state:

    unconfigured  hardware not opened: the node does not touch a pin
    inactive      hardware opened and every output stopped / disabled; commands are ignored
    active        commands drive the outputs
    finalized     hardware stopped and closed

    configure   open the hardware, stop and disable every output
    activate    enable the outputs (driver enable / STBY pins, servo pulses); commands now count
    deactivate  stop and disable: always, as the first thing; a failing stop is an error
    cleanup     close the hardware
    shutdown    stop, disable, close (from any state); also on_error and destroy_node

A subclass implements the hooks: ``open_hardware`` (outputs in their stopped state),
``stop_outputs`` (idempotent, callable whenever the hardware is open), and when it has them
``enable_outputs`` / ``disable_outputs`` (driver enable pins, servo pulses) and
``close_hardware`` (tolerates a half-opened state). Command callbacks start with
``if not self.accept_command(): return``; timers that drive outputs check ``self.active``.
Parameters are read and checked in ``__init__``: a bad value still stops the node at start.

``autostart`` (default true): run_node configures and activates the node right after creating
it, so ``ros2 run`` and launch files work as before, and missing hardware still ends the
process with one error line and exit code 1. With ``autostart:=false`` the node waits,
unconfigured, for a manager: ``ros2 lifecycle set /node configure`` and ``activate``, launch_ros
lifecycle events, or nav2_lifecycle_manager.
"""
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn

from xpi_commons.hardware import HardwareUnavailableError

SUCCESS = TransitionCallbackReturn.SUCCESS
FAILURE = TransitionCallbackReturn.FAILURE
ERROR = TransitionCallbackReturn.ERROR


class ActuatorNode(LifecycleNode):

    def __init__(self, node_name, **kwargs):
        super().__init__(node_name, **kwargs)
        self.declare_parameter('autostart', True)
        self.lifecycle_state = 'unconfigured'
        self.hardware_open = False
        self.configure_error = None
        self.stop_reason = None
        self._ignored = 0

    # ---- hooks for the subclass ----

    def open_hardware(self):
        """Open the hardware with every output stopped. Raise on failure."""
        raise NotImplementedError

    def stop_outputs(self):
        """Stop every output (motors at 0, ESC at its stop value). Idempotent.
        ``self.stop_reason`` says why: 'configure', 'deactivate', 'shutdown' or 'error'."""
        raise NotImplementedError

    def enable_outputs(self):
        """Enable the outputs for commands (driver enable pins, servo pulses)."""

    def disable_outputs(self):
        """Disable what enable_outputs enabled."""

    def close_hardware(self):
        """Release the hardware; must cope with a partly opened state."""

    # ---- for the subclass ----

    @property
    def active(self):
        return self.lifecycle_state == 'active'

    def accept_command(self):
        """True when a command may drive the outputs; otherwise the command is dropped and the
        first one dropped since the node left the active state is logged."""
        if self.lifecycle_state == 'active':
            return True
        if self._ignored == 0:
            self.get_logger().warning(
                f'command ignored: the node is {self.lifecycle_state} '
                f'(ros2 lifecycle set {self.get_fully_qualified_name()} activate)')
        self._ignored += 1
        return False

    # ---- lifecycle ----

    def on_configure(self, state):
        self.configure_error = None
        try:
            self.open_hardware()
            self.hardware_open = True
            self.stop_reason = 'configure'
            self.stop_outputs()
            self.disable_outputs()
        except Exception as e:  # noqa: BLE001 - reported, the node stays unconfigured
            self.configure_error = e
            if isinstance(e, HardwareUnavailableError):
                if not e.logged:
                    self.get_logger().fatal(str(e))
                    e.logged = True
            else:
                self.get_logger().error(f'configure failed: {e}')
            self.hardware_open = True                           # close what was opened
            self._release()
            return FAILURE
        self.lifecycle_state = 'inactive'
        self._ignored = 0
        self.get_logger().info('configured: outputs stopped, waiting for activate')
        return SUCCESS

    def on_activate(self, state):
        try:
            self.enable_outputs()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'activate failed: {e}')
            self._safe_stop('error')
            return FAILURE
        self.lifecycle_state = 'active'
        self._ignored = 0
        self.get_logger().info('active: accepting commands')
        return SUCCESS

    def on_deactivate(self, state):
        self.lifecycle_state = 'inactive'        # first: no command gets through from now on
        self._ignored = 0
        if not self._safe_stop('deactivate'):
            return ERROR                         # on_error closes the hardware
        self.get_logger().info('deactivated: outputs stopped')
        return SUCCESS

    def on_cleanup(self, state):
        self._release()
        self.lifecycle_state = 'unconfigured'
        return SUCCESS

    def on_shutdown(self, state):
        self.lifecycle_state = 'finalized'
        self._safe_stop('shutdown')
        self._release()
        return SUCCESS

    def on_error(self, state):
        self.lifecycle_state = 'unconfigured'
        self._safe_stop('error')
        self._release()
        return SUCCESS

    def _safe_stop(self, reason):
        """Stop and disable the outputs; True when both worked."""
        if not self.hardware_open:
            return True
        self.stop_reason = reason
        ok = True
        for step in (self.stop_outputs, self.disable_outputs):
            try:
                step()
            except Exception as e:  # noqa: BLE001 - keep going: disable even if stop failed
                ok = False
                self.get_logger().error(f'{step.__name__} failed: {e}')
        return ok

    def _release(self):
        if not self.hardware_open:
            return
        self.hardware_open = False
        try:
            self.close_hardware()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'close_hardware failed: {e}')

    def xpi_autostart(self):
        """Called by run_node: configure and activate unless autostart is false."""
        if not self.get_parameter('autostart').value:
            self.get_logger().info('autostart is false: unconfigured, waiting for a lifecycle manager')
            return
        if self.trigger_configure() != SUCCESS:
            e = self.configure_error
            if isinstance(e, (HardwareUnavailableError, ValueError)):
                raise e
            err = HardwareUnavailableError(f'configure failed: {e}')
            err.logged = True                    # on_configure has logged it
            raise err from e
        if self.trigger_activate() != SUCCESS:
            err = HardwareUnavailableError('activate failed (see the error above)')
            err.logged = True
            raise err

    def destroy_node(self):
        if self.hardware_open:                   # Ctrl-C / launch stop: no transition ran
            self.lifecycle_state = 'finalized'
            self._safe_stop('shutdown')
            self._release()
        super().destroy_node()


def started(node):
    """``node`` configured and activated as run_node does it (for tests and scripts)."""
    node.xpi_autostart()
    return node
