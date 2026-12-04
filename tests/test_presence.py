"""PIR / RCWL-0516: presence with a hold time and a false-trigger filter."""
import pytest

from xpi_sensors.presence import PresenceTracker


def run(tracker, samples):
    """samples: [(t, motion)] -> presence after each."""
    return [(tracker.update(t, m), tracker.present)[1] for t, m in samples]


def test_hold_time():
    tr = PresenceTracker(hold_time=30.0)
    seq = [(0, False), (1, True), (3, False), (20, False), (30.9, False), (31, False)]
    assert run(tr, seq) == [False, True, True, True, True, False]


def test_motion_extends_hold():
    tr = PresenceTracker(hold_time=10.0)
    run(tr, [(0, True), (1, False), (9, True), (10, False)])
    assert tr.present
    assert run(tr, [(18.9, False), (19, False)]) == [True, False]


def test_trigger_count():
    tr = PresenceTracker(hold_time=5.0, trigger_count=2, trigger_window=10.0)
    assert run(tr, [(0, True), (1, False)]) == [False, False]          # one twitch: ignored
    assert run(tr, [(15, True), (16, False)]) == [False, False]        # the first is too old
    assert run(tr, [(20, True)]) == [True]                             # two within 10 s
    assert run(tr, [(21, False), (26, False)]) == [True, False]
    assert run(tr, [(27, True)]) == [False]                            # counting starts again


def test_bad_params():
    with pytest.raises(ValueError):
        PresenceTracker(hold_time=-1)
    with pytest.raises(ValueError):
        PresenceTracker(trigger_count=0)


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


class Pin:
    motion_detected = is_active = False

    def close(self):
        pass


@pytest.fixture(params=['pir', 'rcwl'])
def node(request, ros):
    clock = Clock()
    ros.OVERRIDES.update(mock_hardware=True, hold_time=5.0)
    if request.param == 'pir':
        from xpi_sensors.pir_node import PIRNode
        n = PIRNode()
        tick = n.timer_callback
    else:
        from xpi_sensors.rcwl0516_node import RCWL0516Node
        n = RCWL0516Node()
        tick = n.check_sensor
    n.pir = n.sensor = Pin()
    n.presence.clock = clock
    return n, tick, clock


def presence_pub(n):
    return next(p for p in n.publishers_ if p.topic == '~/presence')


def test_node_presence(node, ros):
    n, tick, clock = node
    pub = presence_pub(n)
    assert [m.data for m in pub.messages] == [False]                   # initial state, latched
    Pin.motion_detected = Pin.is_active = True
    tick()
    Pin.motion_detected = Pin.is_active = False
    for clock.t in (1.0, 4.0):
        tick()
    assert [m.data for m in pub.messages] == [False, True]             # published on change only
    clock.t = 5.0
    tick()
    assert [m.data for m in pub.messages] == [False, True, False]
    assert any('nobody for 5 s' in r['msg'] for r in ros.LOG)


def test_presence_is_latched(node):
    from rclpy.qos import DurabilityPolicy
    n, _, _ = node
    assert presence_pub(n).qos.durability == DurabilityPolicy.TRANSIENT_LOCAL


@pytest.mark.parametrize('cls', ['pir_node.PIRNode', 'rcwl0516_node.RCWL0516Node'])
def test_no_gpio(ros, monkeypatch, cls):
    import importlib
    import sys
    import types

    from xpi_commons.hardware import HardwareUnavailableError

    def broken(*a, **k):
        raise OSError('no GPIO')
    monkeypatch.setitem(sys.modules, 'gpiozero', types.SimpleNamespace(MotionSensor=broken,
                                                                         DigitalInputDevice=broken))
    mod_name, cls_name = cls.split('.')
    mod = importlib.import_module(f'xpi_sensors.{mod_name}')
    with pytest.raises(HardwareUnavailableError):
        getattr(mod, cls_name)()
