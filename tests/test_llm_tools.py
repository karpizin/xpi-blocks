"""LLM tool execution: what reaches the actuators for a given model answer.

The LLM is a fake that returns a fixed (text, tool_call); the nodes run on the
ROS stub, so the test sees exactly the messages published to relays, PCA9685,
motors and DAC.
"""
import math
import threading

import pytest
from std_msgs.msg import String

from xpi_llm.tool_args import as_bool, as_float, as_int
from xpi_commons.actuator import started  # noqa: E402


class FakeLLM:
    def __init__(self, *replies, delay=0.0):
        self.replies = list(replies)
        self.prompts = []
        self.delay = delay

    def generate(self, prompt, tools=None, **kwargs):
        self.prompts.append(prompt)
        if self.delay:
            threading.Event().wait(self.delay)
        return self.replies.pop(0) if self.replies else ('', {})

    def get_model_name(self):
        return 'fake'


def call(name, **arguments):
    return '', {'name': name, 'arguments': arguments}


def _pub(node, topic):
    return next(p for p in node.publishers_ if p.topic == topic)


def _sub(node, topic):
    return next(s for s in node.subscriptions_ if s.topic == topic)


# ---------------------------------------------------------------- argument coercion
@pytest.mark.parametrize('value,expected', [(5, 5), (5.0, 5), ('5', 5), (' 7 ', 7), (0, 0), (15, 15),
                                            (5.5, None), (16, None), (-1, None), (True, None),
                                            (float('nan'), None), (None, None), ('five', None)])
def test_as_int(value, expected):
    assert as_int(value, 0, 15) == expected


@pytest.mark.parametrize('value,expected', [(True, True), (False, False), ('true', True), ('OFF', False),
                                            (1, None), (0, None), ('yes', None), (None, None)])
def test_as_bool(value, expected):
    assert as_bool(value) == expected


@pytest.mark.parametrize('value,expected', [(0.5, 0.5), ('0.25', 0.25), (1, 1.0), (1.01, None),
                                            (float('inf'), None), (float('nan'), None), (True, None)])
def test_as_float(value, expected):
    assert as_float(value, 0.0, 1.0) == expected


# ---------------------------------------------------------------- tool_calling_node
@pytest.fixture
def tool_node(ros, monkeypatch):
    import xpi_llm.tool_calling_node as mod
    import xpi_llm.llm_params as params_mod

    def make(*replies, **params):
        llm = FakeLLM(*replies)
        monkeypatch.setattr(params_mod, 'llm_client_factory', lambda *a, **k: llm)
        ros.OVERRIDES.update(params)
        node = mod.ToolCallingNode()

        def say(text):
            _sub(node, '~/command').callback(String(data=text))
            node.commands.join()
            return _pub(node, '~/response').messages[-1].data
        return node, llm, say
    return make


def test_relay_with_gemini_float_id(tool_node):
    """Gemini sends relay_id 5.0: it must switch relay 5, not be rejected."""
    node, llm, say = tool_node(call('set_relay_state', relay_id=5.0, state=True))
    assert 'relay 5' in say('turn on relay 5')
    msgs = _pub(node, '/relay_node_5/cmd').messages
    assert [m.data for m in msgs] == [True]
    assert all(not _pub(node, t).messages for t in ['/relay_node/cmd', '/relay_node_4/cmd'])


@pytest.mark.parametrize('args', [dict(relay_id=5.5, state=True), dict(relay_id=16, state=True),
                                  dict(relay_id=5, state=1), dict(relay_id=5), dict(state=True)])
def test_relay_bad_arguments_do_nothing(tool_node, args):
    node, llm, say = tool_node(call('set_relay_state', **args))
    assert 'Invalid' in say('relay')
    assert not any(p.messages for p in node.publishers_ if p.topic.startswith('/relay_node'))


def test_pwm_sets_only_one_channel(tool_node):
    """The other 15 channels must be left alone (NaN), not switched to 0."""
    node, llm, say = tool_node(call('set_pwm_channel', channel_id=3.0, duty_cycle=0.075),
                               pwm_allowed_channels=[3])
    assert 'channel 3' in say('center servo 3')
    data = list(_pub(node, '/pwm_driver/cmd').messages[-1].data)
    assert len(data) == 4 and data[3] == pytest.approx(0.075)
    assert all(math.isnan(v) for v in data[:3])


def test_pwm_topic_parameter(tool_node):
    node, llm, say = tool_node(call('set_pwm_channel', channel_id=0, duty_cycle=0.5),
                               pwm_topic='/pca9685_node/cmd', pwm_allowed_channels=[0])
    say('x')
    assert _pub(node, '/pca9685_node/cmd').messages


@pytest.mark.parametrize('args', [dict(channel_id=3, duty_cycle=1.5), dict(channel_id=3, duty_cycle='nan'),
                                  dict(channel_id=20, duty_cycle=0.5)])
def test_pwm_bad_arguments_do_nothing(tool_node, args):
    node, llm, say = tool_node(call('set_pwm_channel', **args), pwm_allowed_channels=list(range(16)))
    assert 'Invalid' in say('x')
    assert not _pub(node, '/pwm_driver/cmd').messages


def test_non_dict_arguments(tool_node):
    node, llm, say = tool_node(('', {'name': 'set_relay_state', 'arguments': '5'}))
    assert 'Invalid arguments' in say('x')


def test_text_reply_is_published(tool_node):
    node, llm, say = tool_node(('I can only switch relays and PWM channels.', {}))
    assert say('make coffee') == 'I can only switch relays and PWM channels.'


def test_commands_run_one_at_a_time_in_order(tool_node, monkeypatch):
    import xpi_llm.tool_calling_node as mod
    import xpi_llm.llm_params as params_mod
    llm = FakeLLM(call('set_relay_state', relay_id=1, state=True),
                  call('set_relay_state', relay_id=1, state=False), delay=0.02)
    monkeypatch.setattr(params_mod, 'llm_client_factory', lambda *a, **k: llm)
    node = mod.ToolCallingNode()
    active, peak = [0], [0]
    real = llm.generate

    def counting(*a, **k):
        active[0] += 1
        peak[0] = max(peak[0], active[0])
        try:
            return real(*a, **k)
        finally:
            active[0] -= 1
    llm.generate = counting
    cb = _sub(node, '~/command').callback
    cb(String(data='on'))
    cb(String(data='off'))
    node.commands.join()
    assert peak[0] == 1
    assert [m.data for m in _pub(node, '/relay_node_1/cmd').messages] == [True, False]


# ---------------------------------------------------------------- PCA9685 driver
def test_pca9685_nan_leaves_channel_unchanged(ros):
    from xpi_actuators.pca9685_node import PCA9685Node
    from std_msgs.msg import Float32MultiArray
    ros.OVERRIDES.update({'mock_hardware': True})
    node = started(PCA9685Node())
    writes = []
    node.set_pwm = lambda ch, on, off: writes.append(ch)
    node.cmd_callback(Float32MultiArray(data=[float('nan'), float('nan'), float('nan'), 0.075]))
    assert writes == [3]


# ---------------------------------------------------------------- mcp_agent_node
@pytest.fixture
def agent(ros, monkeypatch):
    import xpi_llm.mcp_agent_node as mod

    def make(*replies, **params):
        llm = FakeLLM(*replies)
        monkeypatch.setattr(mod, 'llm_client_factory', lambda *a, **k: llm)
        ros.OVERRIDES.update(params)
        node = mod.MCPAgentNode()

        def say(text):
            _sub(node, '~/command').callback(String(data=text))
            node.commands.join()
            return _pub(node, '~/response').messages[-1].data
        return node, llm, say
    return make


def test_agent_control_relay_uses_relay_id(agent):
    node, llm, say = agent(call('control_relay', relay_id=3.0, state=True))
    assert 'Relay 3 -> ON' in say('turn on relay 3')
    assert [m.data for m in _pub(node, '/relay_node_3/cmd').messages] == [True]
    assert not _pub(node, '/relay_node/cmd').messages


@pytest.mark.parametrize('name,args', [
    ('control_relay', dict(relay_id=3, state='maybe')),
    ('control_relay', dict(state=True)),
    ('set_led_effect', dict(effect_id=500)),
    ('set_led_effect', dict(effect='rm -rf /')),
    ('set_analog_voltage', dict(voltage=12.0)),
    ('set_analog_voltage', dict(voltage=float('nan'))),
    ('set_analog_voltage', dict()),
])
def test_agent_rejects_bad_arguments(agent, name, args):
    node, llm, say = agent(call(name, **args))
    assert 'Rejected' in say('x')
    for topic in ['/relay_node_3/cmd', '/relay_node/cmd', '/ws2812_strip_driver/set_effect',
                  '/mcp4725_node/cmd_voltage']:
        assert not _pub(node, topic).messages


def test_agent_voltage_within_limit(agent):
    node, llm, say = agent(call('set_analog_voltage', voltage='1.5'))
    say('x')
    assert _pub(node, '/mcp4725_node/cmd_voltage').messages[-1].data == pytest.approx(1.5)


def test_agent_led_effect_by_name(agent):
    node, llm, say = agent(call('set_led_effect', effect='rainbow_cycle'))
    say('x')
    assert _pub(node, '/ws2812_strip_driver/set_effect').messages[-1].data == 'rainbow_cycle'


def test_agent_humidity_in_percent(agent):
    from sensor_msgs.msg import RelativeHumidity
    node, llm, say = agent()
    sub = next(s for s in node.subscriptions_ if s.topic == '/aht20/humidity')
    sub.callback(RelativeHumidity(relative_humidity=0.456))
    assert node.robot_state['sensors']['hum_pct'] == pytest.approx(45.6)


def test_agent_sensor_topic_parameter(agent):
    node, llm, say = agent(light_topic='/lux_sensor/illuminance', uv_topic='')
    topics = {s.topic for s in node.subscriptions_}
    assert '/lux_sensor/illuminance' in topics and '/bh1750/illuminance' not in topics
    assert '/veml6070/uv_index_level' not in topics


def test_agent_unknown_tool(agent):
    node, llm, say = agent(call('self_destruct'))
    assert 'Unknown tool' in say('x')


# ---------------------------------------------------------------- choosing the LLM backend
@pytest.mark.parametrize('params,expected', [
    ({}, ('gemini', '', '', False)),
    ({'llm_client_type': 'ollama', 'llm_model': 'gemma4:e4b', 'llm_think': 'off'},
     ('ollama', 'gemma4:e4b', 'http://localhost:11434', False)),
    ({'llm_client_type': 'ollama', 'ollama_host': 'http://pi5.local:11434', 'llm_think': 'auto'},
     ('ollama', '', 'http://pi5.local:11434', None)),
    ({'llm_client_type': 'llamacpp', 'llm_base_url': 'http://192.168.1.20:8080/v1'},
     ('llamacpp', '', 'http://192.168.1.20:8080/v1', False)),
    ({'llm_client_type': 'qwen', 'llm_model': 'qwen-plus', 'llm_think': 'on'}, ('qwen', 'qwen-plus', '', True)),
])
def test_tool_node_backend_parameters(ros, monkeypatch, params, expected):
    import xpi_llm.llm_params as params_mod
    import xpi_llm.tool_calling_node as mod
    seen = []
    monkeypatch.setattr(params_mod, 'llm_client_factory',
                        lambda kind, api_key=None, model=None, host=None, think=None:
                        seen.append((kind, model, host, think)) or FakeLLM())
    ros.OVERRIDES.update(params)
    mod.ToolCallingNode()
    assert seen == [expected]


def test_agent_backend_parameters(ros, monkeypatch):
    import xpi_llm.mcp_agent_node as mod
    seen = []
    monkeypatch.setattr(mod, 'llm_client_factory',
                        lambda kind, api_key=None, model=None, host=None, think=None:
                        seen.append((kind, model, host, think)) or FakeLLM())
    ros.OVERRIDES.update({'llm_client_type': 'ollama', 'llm_model': 'qwen3.5:9b', 'llm_think': 'off'})
    mod.MCPAgentNode()
    assert seen == [('ollama', 'qwen3.5:9b', '', False)]


# ---------------------------------------------------------------- motion goes through the mux
import time  # noqa: E402

from std_msgs.msg import Bool  # noqa: E402


def _wait(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return cond()


def _estop(node, active):
    _sub(node, '/cmd_vel_mux_node/estop_active').callback(Bool(data=active))


def _mux_listening(node):
    _pub(node, 'cmd_vel/agent').get_subscription_count = lambda: 1


def test_agent_moves_through_mux_input(agent):
    node, llm, say = agent(call('move_robot', speed=1.0, turn=-0.5, duration=0.2),
                           max_move_speed=0.5, max_linear_speed=0.4, max_angular_speed=2.0)
    _mux_listening(node)
    assert 'Driving' in say('go')
    twist = _pub(node, 'cmd_vel/agent')
    assert _wait(lambda: len(twist.messages) >= 2 and twist.messages[-1].linear.x == 0.0)
    first = twist.messages[0]
    assert first.linear.x == pytest.approx(0.5 * 0.4)          # speed limited to 0.5, then m/s
    assert first.angular.z == pytest.approx(-0.5 * 2.0)
    assert twist.messages[-1].angular.z == 0.0                  # stop at the end
    assert not any(p.topic.startswith('/motor_driver') for p in node.publishers_)


def test_agent_does_not_move_without_mux(agent):
    node, llm, say = agent(call('move_robot', speed=0.5))
    assert 'nothing subscribes to cmd_vel/agent' in say('go')
    assert not _pub(node, 'cmd_vel/agent').messages


def test_agent_refuses_motion_and_relay_on_during_estop(agent):
    node, llm, say = agent(call('move_robot', speed=0.5), call('control_relay', relay_id=1, state=True),
                           call('control_relay', relay_id=1, state=False))
    _mux_listening(node)
    _estop(node, True)
    assert 'Emergency stop is active' in say('go')
    assert all(m.linear.x == 0.0 for m in _pub(node, 'cmd_vel/agent').messages)
    assert 'Rejected control_relay ON' in say('relay on')
    assert 'OFF' in say('relay off')                            # switching off stays possible
    assert [m.data for m in _pub(node, '/relay_node_1/cmd').messages] == [False]
    assert 'Emergency stop: ACTIVE' in llm.prompts[-1]


def test_estop_during_move_stops_it(agent):
    node, llm, say = agent(call('move_robot', speed=0.5, duration=5.0))
    _mux_listening(node)
    say('go')
    twist = _pub(node, 'cmd_vel/agent')
    assert _wait(lambda: twist.messages and twist.messages[-1].linear.x > 0)
    _estop(node, True)
    assert _wait(lambda: twist.messages[-1].linear.x == 0.0, timeout=1.0)
    n = len(twist.messages)
    time.sleep(0.3)
    assert all(m.linear.x == 0.0 for m in twist.messages[n - 1:])


def test_agent_legacy_motor_output_mixes_turn(agent):
    node, llm, say = agent(call('move_robot', speed=0.5, turn=0.25, duration=0.05), motion_output='motors')
    say('go')
    a, b = _pub(node, '/motor_driver/motor_a/cmd_vel'), _pub(node, '/motor_driver/motor_b/cmd_vel')
    assert _wait(lambda: a.messages and a.messages[-1].data == 0.0)
    assert a.messages[0].data == pytest.approx(0.25) and b.messages[0].data == pytest.approx(0.75)


def test_tool_node_pwm_refused_during_estop_and_outside_allowed(tool_node):
    node, llm, say = tool_node(call('set_pwm_channel', channel_id=2, duty_cycle=0.07),
                               call('set_pwm_channel', channel_id=5, duty_cycle=0.07),
                               call('set_relay_state', relay_id=0, state=True),
                               pwm_allowed_channels=[0, 1, 2])
    _estop(node, True)
    assert 'Refused to change PCA9685 channel 2' in say('servo')
    assert 'not in pwm_allowed_channels' in say('esc')
    assert 'Refused to switch relay 0 ON' in say('pump on')
    assert not _pub(node, '/pwm_driver/cmd').messages
    assert not _pub(node, '/relay_node/cmd').messages


def test_pwm_tool_off_by_default(tool_node):
    """No channel allowed unless listed: the model is not offered the tool, and a call is refused."""
    node, llm, say = tool_node(call('set_pwm_channel', channel_id=0, duty_cycle=0.5))
    assert 'set_pwm_channel' not in [t['function']['name'] for t in node.tools]
    assert 'not in pwm_allowed_channels' in say('x')
    assert not _pub(node, '/pwm_driver/cmd').messages
