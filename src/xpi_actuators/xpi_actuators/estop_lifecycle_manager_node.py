#!/usr/bin/env python3
"""Emergency stop that does not depend on the mux alone: deactivate the drivers while it holds.

cmd_vel_mux_node stops its output when the e-stop engages, and diff_drive and the motor drivers
then stop. But if the mux itself crashes (or is killed) while the stop is pressed, nothing
publishes zero any more: the drivers stop only by their command timeout, and a driver fed
from another source keeps running. This node watches the mux and deactivates the lifecycle
drivers (motors, ESCs, servos: xpi_commons.actuator.ActuatorNode) through their
``change_state`` service:

* **e-stop engaged** (``estop_topic``, latched Bool from the mux): DEACTIVATE every driver at
  once (deactivate always stops the outputs first);
* **mux silent** (no message on ``heartbeat_topic``, the mux output it publishes at its rate,
  for ``heartbeat_timeout`` s) or its state not known yet: the same, the mux cannot be trusted;
* **released and the mux alive:** ACTIVATE them again (``reactivate_on_release``; false = leave
  them inactive for a person: ``ros2 lifecycle set /<driver> activate``).

Every ``check_period`` s it reads each driver's state (``get_state``) and corrects it, so a
driver restarted by respawn (it comes back active with ``autostart``) is deactivated again
while the stop holds, and one that was unconfigured is configured before it is activated.
``~/drivers_active`` (Bool, latched) says whether every driver is active.
"""
import time

from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from xpi_commons.estop import DEFAULT_ESTOP_TOPIC
from xpi_commons.run import run_node

STATE_NAMES = {State.PRIMARY_STATE_UNCONFIGURED: 'unconfigured', State.PRIMARY_STATE_INACTIVE: 'inactive',
               State.PRIMARY_STATE_ACTIVE: 'active', State.PRIMARY_STATE_FINALIZED: 'finalized'}
TRANSITION_NAMES = {Transition.TRANSITION_CONFIGURE: 'configure', Transition.TRANSITION_ACTIVATE: 'activate',
                    Transition.TRANSITION_DEACTIVATE: 'deactivate'}


NOT_KNOWN = 'e-stop state not known (mux not running?)'
NO_OUTPUT = 'no output from the mux yet'
WAITING = (NOT_KNOWN, NO_OUTPUT)
_START = object()   # nothing decided yet: the first check always acts and logs


class _Driver:
    def __init__(self, node, name):
        self.name = name if name.startswith('/') else '/' + name
        self.get_client = node.create_client(GetState, f'{self.name}/get_state')
        self.change_client = node.create_client(ChangeState, f'{self.name}/change_state')
        self.state = None          # last primary state id read, None = not known
        self.pending = None        # (future, sent at)
        self.reachable = True      # for logging a lost driver once


class EstopLifecycleManagerNode(Node):

    def __init__(self):
        super().__init__('estop_lifecycle_manager')
        self.declare_parameter('managed_nodes', [''])          # driver node names, e.g. ['/tb6612_driver_node']
        self.declare_parameter('estop_topic', DEFAULT_ESTOP_TOPIC)
        self.declare_parameter('heartbeat_topic', '/cmd_vel_safe')   # the mux output (published at its rate)
        self.declare_parameter('heartbeat_timeout', 1.0)       # s without it: the mux is gone; 0 = off
        self.declare_parameter('reactivate_on_release', True)
        self.declare_parameter('check_period', 0.2)            # s between state checks
        self.declare_parameter('service_timeout', 2.0)         # s to wait for a driver's answer

        names = [n.strip() for n in self.get_parameter('managed_nodes').value if n.strip()]
        if not names:
            raise ValueError("managed_nodes is empty: list the driver nodes, e.g. ['/tb6612_driver_node']")
        self.heartbeat_timeout = float(self.get_parameter('heartbeat_timeout').value)
        self.check_period = float(self.get_parameter('check_period').value)
        self.service_timeout = float(self.get_parameter('service_timeout').value)
        if not (self.heartbeat_timeout >= 0 and self.check_period > 0 and self.service_timeout > 0):
            raise ValueError('heartbeat_timeout must be >= 0, check_period and service_timeout > 0')
        self.reactivate = bool(self.get_parameter('reactivate_on_release').value)
        self._now = time.monotonic

        self.drivers = [_Driver(self, n) for n in names]
        self.estop = None            # None until the mux has said
        self.last_heartbeat = None
        self._stopping = _START      # the reason the drivers are held inactive, None = released

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, self.get_parameter('estop_topic').value, self._on_estop, latched)
        if self.heartbeat_timeout > 0:
            self.create_subscription(Twist, self.get_parameter('heartbeat_topic').value, self._on_heartbeat, 10)
        self.active_pub = self.create_publisher(Bool, '~/drivers_active', latched)
        self._published = None
        self.create_timer(self.check_period, self._tick)
        self.get_logger().info(
            f"E-stop lifecycle manager for {', '.join(d.name for d in self.drivers)}: deactivates them "
            f"while the e-stop holds or the mux is silent for {self.heartbeat_timeout:g} s")

    # ------------------------------------------------------------------ inputs
    def _on_estop(self, msg):
        self.estop = bool(msg.data)
        self._tick()                 # react now, not at the next check

    def _on_heartbeat(self, _msg):
        self.last_heartbeat = self._now()

    # ------------------------------------------------------------------ decision
    def stop_reason(self):
        """Why the drivers must be inactive now, or None when they may run."""
        if self.estop is None:
            return NOT_KNOWN
        if self.estop:
            return 'e-stop engaged'
        if self.heartbeat_timeout > 0:
            if self.last_heartbeat is None:
                return NO_OUTPUT
            if self._now() - self.last_heartbeat > self.heartbeat_timeout:
                return f'mux silent for more than {self.heartbeat_timeout:g} s'
        return None

    def _tick(self):
        reason = self.stop_reason()
        if reason != self._stopping:
            if reason is not None:
                if self._stopping is _START or self._stopping in WAITING:
                    # start-up: the mux comes up after us; a stop of a running robot is an error
                    self.get_logger().warning(f'Holding the drivers inactive: {reason}.')
                else:
                    self.get_logger().error(f'Deactivating the drivers: {reason}.')
                for d in self.drivers:                   # fast path: no state read first
                    self._change(d, Transition.TRANSITION_DEACTIVATE)
            elif self.reactivate:
                self.get_logger().warning('E-stop released and the mux is running: activating the drivers.')
            else:
                self.get_logger().warning('E-stop released: the drivers stay inactive until activated by hand.')
            self._stopping = reason
        for d in self.drivers:
            self._reconcile(d)
        active = all(d.state == State.PRIMARY_STATE_ACTIVE for d in self.drivers)
        if active != self._published:
            self._published = active
            self.active_pub.publish(Bool(data=active))

    def _wanted(self):
        """The driver state to hold: ACTIVE, INACTIVE, or None (leave it)."""
        if self._stopping is not None:
            return State.PRIMARY_STATE_INACTIVE
        return State.PRIMARY_STATE_ACTIVE if self.reactivate else None

    # ------------------------------------------------------------------ service calls
    def _busy(self, d):
        if d.pending is None:
            return False
        future, sent = d.pending
        if future.done():
            d.pending = None
            return False
        if self._now() - sent > self.service_timeout:
            self.get_logger().warning(f'{d.name}: no answer in {self.service_timeout:g} s', throttle_duration_sec=10.0)
            d.pending = None
            d.state = None
            return False
        return True

    def _reconcile(self, d):
        if self._busy(d):
            return
        if not d.get_client.service_is_ready():
            if d.reachable:
                self.get_logger().warning(f'{d.name}: lifecycle services not available (not running, or not a lifecycle node)')
            d.reachable, d.state = False, None
            return
        if not d.reachable:
            self.get_logger().info(f'{d.name}: lifecycle services available again')
            d.reachable = True
        future = d.get_client.call_async(GetState.Request())
        d.pending = (future, self._now())
        future.add_done_callback(lambda f, d=d: self._on_state(d, f))

    def _on_state(self, d, future):
        d.pending = None
        try:
            d.state = future.result().current_state.id
        except Exception as e:  # noqa: BLE001 - the driver went away mid-call
            self.get_logger().warning(f'{d.name}: get_state failed: {e}', throttle_duration_sec=10.0)
            d.state = None
            return
        want = self._wanted()
        if want == State.PRIMARY_STATE_INACTIVE and d.state == State.PRIMARY_STATE_ACTIVE:
            self._change(d, Transition.TRANSITION_DEACTIVATE)
        elif want == State.PRIMARY_STATE_ACTIVE:
            if d.state == State.PRIMARY_STATE_INACTIVE:
                self._change(d, Transition.TRANSITION_ACTIVATE)
            elif d.state == State.PRIMARY_STATE_UNCONFIGURED:
                self._change(d, Transition.TRANSITION_CONFIGURE)   # activated at a later check

    def _change(self, d, transition):
        if not d.change_client.service_is_ready():
            return
        req = ChangeState.Request()
        req.transition.id = transition
        future = d.change_client.call_async(req)
        d.pending = (future, self._now())
        future.add_done_callback(lambda f, d=d, t=transition: self._on_changed(d, t, f))

    def _on_changed(self, d, transition, future):
        d.pending = None
        name = TRANSITION_NAMES.get(transition, str(transition))
        try:
            ok = future.result().success
        except Exception as e:  # noqa: BLE001
            ok, e_text = False, str(e)
        else:
            e_text = ''
        if ok:
            d.state = {Transition.TRANSITION_DEACTIVATE: State.PRIMARY_STATE_INACTIVE,
                       Transition.TRANSITION_ACTIVATE: State.PRIMARY_STATE_ACTIVE,
                       Transition.TRANSITION_CONFIGURE: State.PRIMARY_STATE_INACTIVE}.get(transition, d.state)
            self.get_logger().info(f'{d.name}: {name} -> {STATE_NAMES.get(d.state, d.state)}')
        elif transition != Transition.TRANSITION_DEACTIVATE or d.state == State.PRIMARY_STATE_ACTIVE:
            # a deactivate of a driver that was not active is refused, and that is fine
            self.get_logger().error(f'{d.name}: {name} failed {e_text}'.rstrip(), throttle_duration_sec=5.0)
            d.state = None


def main(args=None):
    return run_node(EstopLifecycleManagerNode, args)


if __name__ == '__main__':
    main()
