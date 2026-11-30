"""mcp_server_node: a standard MCP server whose safety rules hold whatever the client asks.

The tests talk to the server with the MCP SDK's own client (in-process) over the rclpy stub.
"""
import asyncio
import json
import threading

import pytest

pytest.importorskip('mcp')
from mcp import Client  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

ALL_ACTIONS = ['get_robot_state', 'look', 'move', 'set_relay', 'set_led_effect', 'say', 'set_analog_voltage']


def pubs(node, topic):
    return next(p for p in node.publishers_ if p.topic == topic)


def subs(node, topic):
    return next(s for s in node.subscriptions_ if s.topic == topic)


@pytest.fixture
def robot(ros):
    """make(**params) -> (bridge, server); mux running and e-stop released unless said otherwise."""
    from xpi_llm.mcp_server_node import build_server
    from xpi_llm.mcp_server_node import RobotBridge

    def make(mux=True, **params):
        ros.OVERRIDES.update(params)
        bridge = RobotBridge()
        if mux:
            subs(bridge, '/cmd_vel_mux_node/estop_active').callback(Bool(data=False))
            pubs(bridge, 'cmd_vel/agent').get_subscription_count = lambda: 1
            pubs(bridge, '/estop').get_subscription_count = lambda: 1
        return bridge, build_server(bridge)
    return make


def run(server, *calls):
    """Run tool calls [(name, args)] in one client session; returns the results."""
    async def go():
        async with Client(server) as client:
            out = []
            for name, args in calls:
                if name == '__list__':
                    out.append(sorted(t.name for t in (await client.list_tools()).tools))
                elif name == '__resource__':
                    out.append(await client.read_resource(args))
                else:
                    out.append(await client.call_tool(name, args))
            return out
    return asyncio.run(go())


def wait(seconds):
    """Real sleep (the ros fixture caps time.sleep)."""
    threading.Event().wait(seconds)


def text(result):
    return result.content[0].text


# --- whitelist --------------------------------------------------------------------------------

def test_default_tools_are_read_only_plus_stops(robot):
    _, server = robot()
    [names] = run(server, ('__list__', None))
    assert names == ['emergency_stop', 'get_robot_state', 'look', 'stop']


def test_tools_whitelist(robot):
    _, server = robot(tools=['move'])
    [names] = run(server, ('__list__', None))
    assert names == ['emergency_stop', 'move', 'stop']        # stops can never be removed
    [res] = run(server, ('set_relay', {'relay_id': 1, 'on': True}))
    assert res.is_error                                       # not offered -> unknown tool


def test_unknown_tool_name_refuses_to_start(robot):
    with pytest.raises(ValueError, match='publish_any_topic'):
        robot(tools=['move', 'publish_any_topic'])


def test_no_release_estop_tool_exists(robot):
    _, server = robot(tools=ALL_ACTIONS)
    [names] = run(server, ('__list__', None))
    assert not [n for n in names if 'release' in n]


# --- motion -----------------------------------------------------------------------------------

def test_move_streams_through_mux_and_is_clamped(robot):
    bridge, server = robot(tools=['move'], max_linear_speed=0.2, max_move_duration=0.3)
    [res] = run(server, ('move', {'linear': 5.0, 'angular': 0.0, 'duration': 10}))
    assert not res.is_error and 'limits are' in text(res)
    cmd = pubs(bridge, 'cmd_vel/agent')
    wait(0.5)
    speeds = [m.linear.x for m in cmd.messages]
    assert max(speeds) == pytest.approx(0.2) and speeds[-1] == 0.0   # clamped, then stopped by itself


def test_move_refused_without_mux(robot):
    bridge, server = robot(tools=['move'], mux=False)
    [res] = run(server, ('move', {'linear': 0.1}))
    assert res.is_error and 'cmd_vel_mux_node is not running' in text(res)
    assert not [m for m in pubs(bridge, 'cmd_vel/agent').messages if m.linear.x]


def test_estop_refuses_motion_relay_and_dac(robot):
    bridge, server = robot(tools=['move', 'set_relay', 'set_analog_voltage'], allowed_relays=[2])
    subs(bridge, '/cmd_vel_mux_node/estop_active').callback(Bool(data=True))
    move, relay_on, relay_off, dac = run(server, ('move', {'linear': 0.1}),
                                         ('set_relay', {'relay_id': 2, 'on': True}),
                                         ('set_relay', {'relay_id': 2, 'on': False}),
                                         ('set_analog_voltage', {'voltage': 1.0}))
    assert move.is_error and 'emergency stop is active' in text(move)
    assert relay_on.is_error and not relay_off.is_error     # switching OFF is always allowed
    assert dac.is_error


def test_estop_during_move_stops_it(robot):
    bridge, server = robot(tools=['move'], max_move_duration=5.0)
    run(server, ('move', {'linear': 0.1, 'duration': 5}))
    wait(0.1)
    subs(bridge, '/cmd_vel_mux_node/estop_active').callback(Bool(data=True))
    wait(0.2)
    cmd = pubs(bridge, 'cmd_vel/agent')
    n = len(cmd.messages)
    wait(0.3)
    assert cmd.messages[-1].linear.x == 0.0 and len(cmd.messages) == n   # stopped, no more streaming


def test_emergency_stop_tool_engages_mux_latch(robot):
    bridge, server = robot()
    [res] = run(server, ('emergency_stop', {'reason': 'person too close'}))
    assert not res.is_error and 'Only a person can release it' in text(res)
    assert pubs(bridge, '/estop').messages[-1].data is True


def test_stop_cancels_move(robot):
    bridge, server = robot(tools=['move'], max_move_duration=5.0)
    run(server, ('move', {'linear': 0.1, 'duration': 5}), ('stop', {}))
    wait(0.2)
    cmd = pubs(bridge, 'cmd_vel/agent')
    n = len(cmd.messages)
    wait(0.2)
    assert cmd.messages[-1].linear.x == 0.0 and len(cmd.messages) == n


# --- other tools ------------------------------------------------------------------------------

def test_relay_only_allowed_ids(robot):
    bridge, server = robot(tools=['set_relay'], allowed_relays=[3])
    ok, denied = run(server, ('set_relay', {'relay_id': 3, 'on': True}),
                     ('set_relay', {'relay_id': 4, 'on': True}))
    assert not ok.is_error and pubs(bridge, '/relay_node_3/cmd').messages[-1].data is True
    assert denied.is_error and 'not allowed' in text(denied)
    assert not [p for p in bridge.publishers_ if p.topic == '/relay_node_4/cmd']


@pytest.mark.parametrize('tool,args', [
    ('set_led_effect', {'effect': 'rm -rf /'}),
    ('say', {'text': 'x' * 301}),
    ('set_analog_voltage', {'voltage': 12.0}),
    ('move', {'linear': 'fast'}),
    ('set_relay', {'relay_id': 99, 'on': True}),
])
def test_bad_arguments_refused(robot, tool, args):
    bridge, server = robot(tools=ALL_ACTIONS, allowed_relays=[1])
    [res] = run(server, (tool, args))
    assert res.is_error


def test_say_and_led(robot):
    bridge, server = robot(tools=['say', 'set_led_effect'])
    run(server, ('say', {'text': 'Hello,\n  world'}), ('set_led_effect', {'effect': 'fire'}))
    assert pubs(bridge, '/piper_tts/say').messages[-1].data == 'Hello, world'
    assert pubs(bridge, '/ws2812_strip_driver/set_effect').messages[-1].data == 'fire'


def test_rate_limit_spares_stops(robot):
    bridge, server = robot(tools=['set_led_effect'], max_calls_per_minute=2)
    results = run(server, *[('set_led_effect', {'effect': 'fire'})] * 3, ('stop', {}), ('emergency_stop', {}))
    assert [r.is_error for r in results] == [False, False, True, False, False]
    assert 'rate limit' in text(results[2])


def test_look_waits_for_the_scene(robot):
    bridge, server = robot(look_timeout=2.0)
    trigger = pubs(bridge, '/vlm_observer_node/trigger')
    trigger.get_subscription_count = lambda: 1
    scene_cb = subs(bridge, '/vlm/scene_description').callback
    threading.Timer(0.2, lambda: scene_cb(String(data='A cat on the sofa.'))).start()
    [res] = run(server, ('look', {'question': 'Any animals?'}))
    assert text(res) == 'A cat on the sofa.' and trigger.messages[-1].data == 'Any animals?'


def test_look_without_vlm(robot):
    _, server = robot()
    [res] = run(server, ('look', {}))
    assert res.is_error and 'vlm_observer_node' in text(res)


def test_state_tool_resource_and_audit(robot):
    bridge, server = robot(tools=['get_robot_state', 'set_led_effect'])
    subs(bridge, '/aht20/temperature').callback(type(subs(bridge, '/aht20/temperature').msg_type())(temperature=21.5))
    state, resource, _ = run(server, ('get_robot_state', {}), ('__resource__', 'robot://state'),
                             ('set_led_effect', {'effect': 'nope nope'}))
    s = json.loads(text(state))
    assert s['emergency_stop'] == 'released' and s['sensors']['temp_c'] == 21.5
    assert s['tools'] == ['get_robot_state', 'set_led_effect', 'stop', 'emergency_stop']
    assert json.loads(resource.contents[0].text)['limits']['max_linear_speed_m_s'] == 0.2
    audit = [json.loads(m.data) for m in pubs(bridge, '~/audit').messages]
    assert [(a['tool'], a['ok']) for a in audit] == [('get_robot_state', True), ('set_led_effect', False)]
    assert audit[-1]['args'] == {'effect': 'nope nope'}       # refused by the schema, still audited


# --- HTTP transport ---------------------------------------------------------------------------

def test_http_requires_token_and_checks_it(robot):
    httpx = pytest.importorskip('httpx')
    from xpi_llm.mcp_server_node import http_app
    _, server = robot()
    app = http_app(server, '0.0.0.0', 'secret-token-1234567890')

    async def go():
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(transport=transport, base_url='http://robot') as c:
            no = await c.post('/mcp', json={})
            bad = await c.post('/mcp', json={}, headers={'Authorization': 'Bearer wrong'})
            return no.status_code, bad.status_code
    assert asyncio.run(go()) == (401, 401)


def test_main_refuses_open_http_without_token(ros, monkeypatch):
    import xpi_llm.mcp_server_node as mod
    monkeypatch.delenv('XPI_MCP_TOKEN', raising=False)
    ros.OVERRIDES.update(transport='http', host='0.0.0.0')
    started = []
    monkeypatch.setattr(mod, 'build_server', lambda b: started.append(b))
    mod.main()
    assert not started and any('bearer token' in line for line in map(str, ros.LOG))



def test_sensor_table_matches_mcp_agent():
    import inspect
    import re
    from xpi_llm import mcp_agent_node, robot_resources
    agent = [(k, p, t) for k, p, t, _ in mcp_agent_node.SENSOR_RESOURCES]
    server = [(k, p, t) for k, p, t, _ in robot_resources.SENSOR_RESOURCES]
    assert agent == server
    declared = dict(re.findall(r"declare_parameter\('(\w+_topic)', '([^']*)'\)",
                               inspect.getsource(mcp_agent_node)))
    assert {p: declared[p] for p in robot_resources.SENSOR_TOPIC_DEFAULTS} == robot_resources.SENSOR_TOPIC_DEFAULTS
