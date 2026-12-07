"""estop_lifecycle_manager: drivers are deactivated while the e-stop holds or the mux is silent."""
import pytest
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from std_msgs.msg import Bool

UNCONF, INACTIVE, ACTIVE = (State.PRIMARY_STATE_UNCONFIGURED, State.PRIMARY_STATE_INACTIVE,
                            State.PRIMARY_STATE_ACTIVE)
# Humble's lifecycle state machine for the transitions the manager uses
MACHINE = {(UNCONF, Transition.TRANSITION_CONFIGURE): INACTIVE,
           (INACTIVE, Transition.TRANSITION_ACTIVATE): ACTIVE,
           (ACTIVE, Transition.TRANSITION_DEACTIVATE): INACTIVE}


class Future:
    def __init__(self, result=None, done=True):
        self._result, self._done, self._cbs = result, done, []

    def done(self):
        return self._done

    def result(self):
        return self._result

    def add_done_callback(self, cb):
        if self._done:
            cb(self)
        else:
            self._cbs.append(cb)

    def finish(self, result):
        self._result, self._done = result, True
        for cb in self._cbs:
            cb(self)


class FakeDriver:
    """A lifecycle driver node: its get_state / change_state services."""

    def __init__(self, state=ACTIVE, up=True, answering=True):
        self.state, self.up, self.answering = state, up, answering
        self.transitions = []
        self.held = []

    def get_state(self, req):
        r = GetState.Response()
        r.current_state.id = self.state
        return r

    def change_state(self, req):
        t = req.transition.id
        self.transitions.append(t)
        new = MACHINE.get((self.state, t))
        r = ChangeState.Response()
        r.success = new is not None
        if new is not None:
            self.state = new
        return r


class FakeClient:
    def __init__(self, driver, handler):
        self.driver, self.handler = driver, handler

    def service_is_ready(self):
        return self.driver.up

    def call_async(self, req):
        if not self.driver.answering:
            f = Future(done=False)
            self.driver.held.append(f)
            return f
        return Future(getattr(self.driver, self.handler)(req))


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def manager(ros, monkeypatch):
    from xpi_actuators import estop_lifecycle_manager_node as mod

    def make(drivers, **params):
        def create_client(self, srv_type, name, **kw):
            node, service = name.rsplit('/', 1)
            return FakeClient(drivers[node], service)
        monkeypatch.setattr(ros.Node, 'create_client', create_client)
        ros.OVERRIDES.update({'managed_nodes': list(drivers), **params})
        node = mod.EstopLifecycleManagerNode()
        clock = Clock()
        node._now = clock
        return node, clock
    return make


def estop(node, on):
    node._on_estop(Bool(data=on))


def beat(node):
    node._on_heartbeat(Twist())


def run_mux(node, clock, released=True):
    beat(node)
    estop(node, not released)


def test_drivers_held_until_the_mux_is_up(manager, ros):
    motor = FakeDriver(ACTIVE)                    # autostart brought it up active
    node, clock = manager({'/tb6612_driver_node': motor})
    node._tick()
    assert motor.state == INACTIVE and node.stop_reason().startswith('e-stop state not known')
    estop(node, False)                            # the mux says released, but no output yet
    assert motor.state == INACTIVE and node.stop_reason() == 'no output from the mux yet'
    beat(node)
    node._tick()
    assert motor.state == ACTIVE
    assert node.active_pub.messages[-1].data is True
    assert not [r for r in ros.LOG if r['level'] == 'error']     # waiting for the mux is not an error


def test_estop_deactivates_at_once_and_release_reactivates(manager, ros):
    a, b = FakeDriver(ACTIVE), FakeDriver(ACTIVE)
    node, clock = manager({'/left': a, '/right': b})
    run_mux(node, clock)
    estop(node, True)                             # no tick needed: the callback acts
    assert a.state == b.state == INACTIVE
    assert any('Deactivating the drivers: e-stop engaged' in r['msg'] for r in ros.LOG)
    assert node.active_pub.messages[-1].data is False
    estop(node, False)
    assert a.state == b.state == ACTIVE


def test_silent_mux_deactivates(manager, ros):
    motor = FakeDriver()
    node, clock = manager({'/m': motor}, heartbeat_timeout=0.5)
    run_mux(node, clock)
    assert motor.state == ACTIVE
    clock.t += 0.6                                # the mux crashed with the stop pressed
    node._tick()
    assert motor.state == INACTIVE
    assert any('mux silent for more than 0.5 s' in r['msg'] for r in ros.LOG)
    beat(node)                                    # respawned, released
    node._tick()
    assert motor.state == ACTIVE


def test_heartbeat_off(manager):
    motor = FakeDriver(INACTIVE)
    node, clock = manager({'/m': motor}, heartbeat_timeout=0.0)
    estop(node, False)
    assert motor.state == ACTIVE
    clock.t += 100
    node._tick()
    assert motor.state == ACTIVE


def test_respawned_driver_is_deactivated_again(manager):
    motor = FakeDriver()
    node, clock = manager({'/m': motor})
    run_mux(node, clock, released=False)
    assert motor.state == INACTIVE
    motor.state = ACTIVE                          # restarted by respawn, autostart
    node._tick()
    assert motor.state == INACTIVE


def test_unconfigured_driver_is_configured_then_activated(manager):
    motor = FakeDriver(UNCONF)                    # started with autostart:=false
    node, clock = manager({'/m': motor})
    run_mux(node, clock)
    assert motor.state == INACTIVE                # configured
    beat(node)
    node._tick()
    assert motor.state == ACTIVE
    assert motor.transitions == [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]


def test_no_reactivation_when_asked(manager, ros):
    motor = FakeDriver()
    node, clock = manager({'/m': motor}, reactivate_on_release=False)
    run_mux(node, clock, released=False)
    estop(node, False)
    assert motor.state == INACTIVE
    assert any('stay inactive until activated by hand' in r['msg'] for r in ros.LOG)
    motor.state = ACTIVE                          # a person: ros2 lifecycle set /m activate
    beat(node)
    node._tick()
    assert motor.state == ACTIVE                  # left alone


def test_missing_driver_is_reported_others_managed(manager, ros):
    gone, motor = FakeDriver(up=False), FakeDriver()
    node, clock = manager({'/gone': gone, '/m': motor})
    run_mux(node, clock, released=False)
    assert motor.state == INACTIVE
    assert any('/gone: lifecycle services not available' in r['msg'] for r in ros.LOG)
    gone.up = True
    node._tick()
    assert gone.state == INACTIVE
    assert any('/gone: lifecycle services available again' in r['msg'] for r in ros.LOG)


def test_unanswered_call_times_out(manager, ros):
    motor = FakeDriver(answering=False)
    node, clock = manager({'/m': motor}, service_timeout=1.0)
    run_mux(node, clock)
    n = len(motor.held)
    node._tick()
    assert len(motor.held) == n                   # still waiting: no second call
    clock.t += 1.5
    beat(node)
    node._tick()
    assert len(motor.held) == n + 1               # given up, asked again
    assert any('no answer in 1 s' in r['msg'] for r in ros.LOG)


@pytest.mark.parametrize('params,match', [(dict(managed_nodes=['']), 'managed_nodes'),
                                          (dict(check_period=0.0), 'check_period')])
def test_bad_params(manager, ros, params, match):
    from xpi_actuators import estop_lifecycle_manager_node as mod
    ros.OVERRIDES.update(params)
    if 'managed_nodes' not in params:
        ros.OVERRIDES['managed_nodes'] = ['/m']
    with pytest.raises(ValueError, match=match):
        mod.EstopLifecycleManagerNode()


def test_names_without_slash(manager, ros):
    motor = FakeDriver()
    node, clock = manager({'/motor': motor}, managed_nodes=['motor', ' '])
    assert [d.name for d in node.drivers] == ['/motor']
    run_mux(node, clock, released=False)
    assert motor.state == INACTIVE
