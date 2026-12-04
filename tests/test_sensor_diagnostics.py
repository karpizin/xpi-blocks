"""SensorNode: /diagnostics from what a node publishes and logs, threshold alerts, MCP health."""
import math

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import Imu, Range, Temperature
from std_msgs.msg import Int32

from xpi_commons import sensor_health as sh


# --- Threshold -------------------------------------------------------------------------------

def test_threshold_above_with_hysteresis():
    t = sh.Threshold(above=1000, hysteresis=50)
    assert [t.update(v) for v in (900, 1001, 980, 951, 949, 999, 1000.5)] == \
        [False, True, True, True, False, False, True]


def test_threshold_below_and_both():
    t = sh.Threshold(below=10, hysteresis=2)
    assert [t.update(v) for v in (15, 9, 11, 12.5)] == [False, True, True, False]
    band = sh.Threshold(above=30, below=10)
    assert [band.update(v) for v in (20, 31, 20, 5)] == [False, True, False, True]
    assert band.describe() == '> 30 or < 10'


def test_threshold_nan_keeps_state_inf_is_beyond_limits():
    t = sh.Threshold(above=1)
    t.update(5)
    assert t.update(math.nan) is True
    assert t.update(0.5) is False
    assert t.update(math.inf) is True                 # REP 117: no target within range
    assert t.update(-math.inf) is False               # too close
    low = sh.Threshold(below=0.1)
    assert low.update(-math.inf) is True and low.update(math.inf) is False


@pytest.mark.parametrize('kwargs,match', [({}, 'alert_above'),
                                          ({'above': 1, 'hysteresis': -1}, 'hysteresis'),
                                          ({'above': 10, 'below': 20}, 'lower')])
def test_threshold_bad_setup(kwargs, match):
    with pytest.raises(ValueError, match=match):
        sh.Threshold(**kwargs)


def test_topic_match_and_value_field():
    assert sh.topic_matches('~/co2', 'co2') and sh.topic_matches('/scd4x/co2', 'co2')
    assert not sh.topic_matches('~/max_temperature', 'temperature')
    assert sh.topic_matches('~/temperature', '~/temperature')
    assert not sh.topic_matches('~/temperature', '/x/temperature')
    assert not sh.topic_matches('~/co2', '')
    assert sh.value_field(Int32) == 'data' and sh.value_field(Temperature) == 'temperature'
    assert sh.value_field(Range) == 'range' and sh.value_field(Imu) is None
    assert sh.split_source('battery_state.percentage') == ('battery_state', 'percentage')
    assert sh.split_source('co2') == ('co2', None)
    from sensor_msgs.msg import BatteryState
    assert sh.value_field(BatteryState) is None
    assert sh.value_field(BatteryState, 'percentage') == 'percentage'
    assert sh.value_field(BatteryState, 'charge_level') is None


def test_node_alert_on_a_named_field(ros):
    from sensor_msgs.msg import BatteryState
    from xpi_commons.sensor_node import SensorNode
    ros.OVERRIDES.update(alert_source='battery_state.percentage', alert_below=0.2)
    node = SensorNode('battery_node')
    pub = node.create_publisher(BatteryState, '~/battery_state', 10)
    pub.publish(BatteryState(percentage=0.5))
    pub.publish(BatteryState(percentage=0.15))
    assert [m.data for m in node._alert_pub.messages] == [False, True]
    with pytest.raises(ValueError, match="no field 'voltage_mv'"):
        ros.OVERRIDES.update(alert_source='battery_state.voltage_mv')
        SensorNode('other').create_publisher(BatteryState, '~/battery_state', 10)


# --- SensorHealth ----------------------------------------------------------------------------

def test_health_states():
    h = sh.SensorHealth(now=0.0)
    assert h.status(1.0) == (sh.OK, 'starting')
    h.on_problem('warn', 'no answer at 0x62', 2.0)
    assert h.status(3.0)[0] == sh.WARN and 'before the first data' in h.status(3.0)[1]
    assert h.status(16.0)[0] == sh.ERROR                       # nothing within the start grace
    for t in (16.0, 17.0, 18.0, 19.0):                         # 1 Hz
        h.on_publish('~/co2', t)
    assert h.status(19.5) == (sh.OK, 'ok')
    assert h.rate('~/co2') == pytest.approx(1.0)
    assert h.stale_time() == 3.0
    assert h.status(22.5)[0] == sh.ERROR and 'no data for' in h.status(22.5)[1]
    h.on_publish('~/co2', 23.0)
    h.on_problem('warn', 'read failed: NACK', 23.0)
    level, msg = h.status(23.5)
    assert level == sh.WARN and 'read failed' in msg
    h.on_publish('~/co2', 24.0)
    assert h.status(24.5)[0] == sh.WARN                        # still inside the window
    for t in range(25, 35):
        h.on_publish('~/co2', float(t))
    assert h.status(34.5) == (sh.OK, 'ok')                     # window over
    assert dict(h.values(34.5))['warnings and errors'] == '2'


def test_health_slow_sensor_and_explicit_timeout():
    h = sh.SensorHealth(now=0.0)
    for t in (0.0, 10.0, 20.0):                                # every 10 s
        h.on_publish('~/pm2_5', t)
    assert h.stale_time() == 30.0 and h.status(45.0)[0] == sh.OK
    h2 = sh.SensorHealth(now=0.0, stale_timeout=2.0)
    h2.on_publish('~/x', 0.0)
    assert h2.status(2.5)[0] == sh.ERROR


def test_health_event_driven_never_stale():
    h = sh.SensorHealth(now=0.0, event_driven=True)
    assert h.status(100.0) == (sh.OK, 'waiting for events')
    h.on_publish('~/motion', 1.0)
    assert h.status(500.0)[0] == sh.OK


# --- SensorNode through real sensor nodes ----------------------------------------------------

def diag(node):
    node.publish_diagnostics()
    (st,) = node._diag_pub.messages[-1].status
    level = st.level[0] if isinstance(st.level, (bytes, bytearray)) else st.level
    return level, st.message, {kv.key: kv.value for kv in st.values}, st


def test_node_reports_ok_with_rate(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = STCC4Node()
    level, msg, values, st = diag(node)
    assert (level, msg) == (sh.OK, 'starting (mock hardware)')
    assert st.name == 'stcc4_node' and node._diag_pub.topic == '/diagnostics'
    node.timer_callback()
    node.timer_callback()
    level, msg, values, _ = diag(node)
    assert level == sh.OK and 'rate ~/co2' in values and values['warnings and errors'] == '0'


def test_node_warnings_counted_and_logged(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(mock_hardware=True)
    node = STCC4Node()
    node.timer_callback()

    def broken():
        raise OSError('NACK')
    node.sensor.read = broken
    node.timer_callback()
    level, msg, values, _ = diag(node)
    assert level == sh.WARN and 'STCC4 read failed: NACK' in msg
    assert any('read failed' in r['msg'] for r in ros.LOG)     # still reaches the real logger
    assert values['warnings and errors'] == '1'


def test_node_alert(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(mock_hardware=True, alert_source='co2', alert_above=1000.0,
                         alert_hysteresis=100.0)
    node = STCC4Node()
    values = iter([900, 1200, 950, 850])
    node.sensor.read = lambda: (next(values), 21.0, 40.0, 0)
    for _ in range(4):
        node.timer_callback()
    assert [m.data for m in node._alert_pub.messages] == [False, True, True, False]
    assert node._alert_pub.topic == '~/alert'
    assert sum('alert ON' in r['msg'] for r in ros.LOG) == 1
    assert 'alert' in diag(node)[2]


def test_node_alert_on_float_and_range_topics(ros):
    from xpi_sensors.bmv080_node import BMV080Node
    ros.OVERRIDES.update(mock_hardware=True, alert_source='pm2_5', alert_above=1.0)
    node = BMV080Node()
    node.timer_callback()
    assert node._alert_pub.messages[-1].data is True           # mock PM2.5 is above 1


@pytest.mark.parametrize('source,match', [('imu', 'no single value'),
                                          ('~/imu', 'no single value')])
def test_node_alert_bad_topic_type(ros, source, match):
    from xpi_sensors.bmi323_node import BMI323Node
    ros.OVERRIDES.update(mock_hardware=True, alert_source=source, alert_above=1.0)
    with pytest.raises(ValueError, match=match):
        BMI323Node()


def test_node_alert_unknown_topic_is_an_error(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(mock_hardware=True, alert_source='pm10', alert_above=1.0)
    node = STCC4Node()
    node._check_alert_source()
    level, msg, _, _ = diag(node)
    assert level == sh.ERROR and "matches none of this node's topics" in msg and '~/co2' in msg


def test_node_alert_needs_a_limit(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(mock_hardware=True, alert_source='co2')
    with pytest.raises(ValueError, match='alert_above'):
        STCC4Node()


def test_diagnostics_can_be_switched_off(ros):
    from xpi_sensors.stcc4_node import STCC4Node
    ros.OVERRIDES.update(mock_hardware=True, diagnostics=False)
    node = STCC4Node()
    assert node._diag_pub is None
    assert not any(p.topic == '/diagnostics' for p in node.publishers_)


def test_event_driven_node(ros):
    from xpi_sensors.rcwl0516_node import RCWL0516Node
    assert RCWL0516Node.DIAGNOSTICS_EVENT_DRIVEN


def test_all_sensor_nodes_use_sensor_node():
    import importlib
    import pathlib
    from xpi_commons.sensor_node import SensorNode
    src = pathlib.Path(__file__).resolve().parent.parent / 'src/xpi_sensors/xpi_sensors'
    for f in sorted(src.glob('*_node.py')):
        text = f.read_text()
        assert 'SensorNode' in text, f'{f.name} does not derive from SensorNode'
    mod = importlib.import_module('xpi_sensors.stcc4_node')
    assert issubclass(mod.STCC4Node, SensorNode)


# --- MCP server ------------------------------------------------------------------------------

def test_mcp_server_reports_sensor_health(ros, monkeypatch):
    from xpi_llm import mcp_server_node as mod
    bridge = mod.RobotBridge()
    sub = next(s for s in bridge.subscriptions_ if s.topic == '/diagnostics')
    clock = [100.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])

    def status(name, level, message):
        st = DiagnosticStatus(name=name, message=message)
        st.level = bytes([level]) if isinstance(st.level, bytes) else level
        st.values = [KeyValue(key='k', value='v')]
        return st
    sub.callback(DiagnosticArray(status=[status('scd4x', 0, 'ok')]))
    sub.callback(DiagnosticArray(status=[status('pms5003_node', 2, 'no data for 9.0 s')]))
    clock[0] = 103.0
    sub.callback(DiagnosticArray(status=[status('bh1750', 1, '2 warning(s)')]))
    health = bridge.state()['sensor_health']
    assert health == {'ok': 1, 'problems': {'bh1750': 'WARN: 2 warning(s)',
                                            'pms5003_node': 'ERROR: no data for 9.0 s'}}
    clock[0] = 107.0                                            # scd4x silent for 7 s
    assert bridge.sensor_health()['problems']['scd4x'].startswith('NO REPORT')
