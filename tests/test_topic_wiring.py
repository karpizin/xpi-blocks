"""Topics a node takes from other nodes of this repository exist under the default name.

A subscriber with a hard-coded or default topic like ``/bh1750/illuminance`` starts without
error and silently receives nothing when the publisher is really ``/illuminance`` or
``/bh1750_node/illuminance``. For each node and parameter listed in CHECKED, the default topic
must be published (or, for a tool output, subscribed) by a node of the repository, under its own
node name (``ros2 run``) or under the name and namespace a launch file of the repository gives
it. A private topic ``~/x`` of node ``n`` in namespace ``ns`` is ``/ns/n/x``; a relative topic
``x`` is ``/ns/x``.
"""
import ast
import fnmatch
import pathlib
import re

import pytest

REPO = pathlib.Path(__file__).resolve().parent.parent
SRC = REPO / 'src'


def _modules():
    """{module stem: path} of the Python node modules."""
    return {p.stem: p for p in SRC.glob('*/*/*_node.py')}


def _executables():
    exes = {}
    for setup in SRC.glob('*/setup.py'):
        for exe, mod in re.findall(r"['\"]\s*([\w-]+)\s*=\s*[\w.]+\.(\w+):\w+", setup.read_text()):
            exes[exe] = mod
    return exes


def _launch_nodes():
    """(launch file, executable, name or None, namespace or '') of every Node(...) in a launch file."""
    out = []
    for launch in sorted(SRC.glob('*/launch/*.py')):
        for call in ast.walk(ast.parse(launch.read_text())):
            if not (isinstance(call, ast.Call) and getattr(call.func, 'id', '') == 'Node'):
                continue
            kw = {k.arg: k.value.value for k in call.keywords
                  if isinstance(k.value, ast.Constant) and isinstance(k.value.value, str)}
            if 'executable' in kw:
                out.append((launch.name, kw['executable'], kw.get('name'), kw.get('namespace', '').strip('/')))
    return out


def _node_names():
    """{module: {(namespace, name)}}: its own name at the root, plus how launch files run it."""
    exes, names = _executables(), {}
    for mod, path in _modules().items():
        m = re.search(r"super\(\).__init__\(\s*['\"](\w+)['\"]", path.read_text())
        names[mod] = {('', m.group(1))} if m else set()
    for _, exe, name, ns in _launch_nodes():
        mod = exes.get(exe)
        if mod in names:
            own = next(iter(names[mod]), ('', None))[1]
            names[mod].add((ns, name or own))
    return names


def _qualify(topic, ns, name):
    if topic.startswith('/'):
        return topic
    if topic.startswith('~/'):
        return '/' + '/'.join(p for p in (ns, name, topic[2:]) if p)
    return '/' + '/'.join(p for p in (ns, topic) if p)


def _endpoints(kind):
    """Fully qualified topics every module publishes ('publisher') or subscribes ('subscription')."""
    names = _node_names()
    out = set()
    for mod, path in _modules().items():
        for node in ast.walk(ast.parse(path.read_text())):
            if not (isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == f'create_{kind}'
                    and len(node.args) > 1):
                continue
            t = node.args[1]
            if isinstance(t, ast.JoinedStr):      # f'~/voltage_ch{ch}' -> pattern '~/voltage_ch*'
                topic = ''.join(v.value if isinstance(v, ast.Constant) else '*' for v in t.values)
            elif isinstance(t, ast.Constant) and isinstance(t.value, str):
                topic = t.value
            else:
                continue
            for ns, name in names.get(mod) or {('', None)}:
                if name is None and topic.startswith('~/'):
                    continue
                out.add(_qualify(topic, ns, name))
    return out


def _has(endpoints, topic):
    return topic in endpoints or any('*' in e and fnmatch.fnmatchcase(topic, e) for e in endpoints)


def _param_defaults(module):
    tree = ast.parse(_modules()[module].read_text())
    return {n.args[0].value: n.args[1].value for n in ast.walk(tree)
            if isinstance(n, ast.Call) and getattr(n.func, 'attr', '') == 'declare_parameter'
            and len(n.args) > 1 and isinstance(n.args[0], ast.Constant)
            and isinstance(n.args[1], ast.Constant) and isinstance(n.args[1].value, str)}


# node module -> (parameters it subscribes with, parameters it publishes with)
CHECKED = {
    'mcp_agent_node': (
        ['co2_topic', 'noise_topic', 'temperature_topic', 'humidity_topic', 'light_topic', 'uv_topic',
         'eco2_topic', 'tvoc_topic', 'temperature_precise_topic', 'humidity_precise_topic',
         'battery_topic'],
        ['led_effect_topic', 'dac_topic', 'vlm_trigger_topic']),
    'ble_bridge_node': (['battery_topic'], []),
    'swarm_controller_node': (['gps_topic', 'neighbors_topic'], []),
    'beacon_slam_node': (['odom_topic'], []),
    'ble_slam_node': (['ranges_topic', 'odom_topic'], []),
    'mcp_server_node': (
        # cmd_vel_topic, estop_command_topic, estop_topic: cmd_vel_mux_node builds its topic names
        # from its configuration; checked end to end instead.
        ['battery_topic', 'scene_topic', 'active_input_topic'],
        ['led_effect_topic', 'say_topic', 'dac_topic', 'vlm_trigger_topic']),
    'wind_vane_node': (['input_voltage_topic'], []),
}

CASES = [(mod, p, 'publisher') for mod, (subs, _) in CHECKED.items() for p in subs] + \
        [(mod, p, 'subscription') for mod, (_, pubs) in CHECKED.items() for p in pubs]


@pytest.mark.parametrize('module,param,other_side', CASES, ids=lambda v: str(v))
def test_default_topic_has_a_peer(module, param, other_side):
    topic = _param_defaults(module)[param]
    peers = _endpoints(other_side)
    assert _has(peers, topic), f'{module} {param}={topic}: no node of the repository has a {other_side} on it'


def test_qualify():
    assert _qualify('~/range', 'vl53l1x', 'vl53l1x') == '/vl53l1x/vl53l1x/range'
    assert _qualify('~/range', '', 'vl53l1x') == '/vl53l1x/range'
    assert _qualify('image_raw', 'camera', 'cam') == '/camera/image_raw'
    assert _qualify('/odom', 'robot', 'x') == '/odom'


@pytest.mark.parametrize('param,topic', sorted(__import__('importlib').import_module(
    'xpi_llm.robot_resources').SENSOR_TOPIC_DEFAULTS.items()))
def test_mcp_server_sensor_defaults_have_a_publisher(param, topic):
    assert _has(_endpoints('publisher'), topic), f'mcp_server_node {param}={topic}: nobody publishes it'


@pytest.mark.parametrize('launch,exe,name,ns', _launch_nodes(), ids=lambda v: str(v))
def test_launch_namespace_does_not_repeat_the_node_name(launch, exe, name, ns):
    """namespace='x' plus name='x' puts the private topics on /x/x/...: one of them is enough."""
    assert not (ns and ns.split('/')[-1] == name), (
        f'{launch}: {exe} in namespace /{ns} with name {name} publishes /{ns}/{name}/...; drop the namespace')
