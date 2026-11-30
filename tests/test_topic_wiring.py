"""Topics a node takes from other nodes of this repository exist under the default name.

A subscriber with a hard-coded or default topic like ``/bh1750/illuminance`` starts without
error and silently receives nothing when the publisher is really ``/illuminance`` or
``/bh1750_node/illuminance``. For each node and parameter listed in CHECKED, the default topic
must be published (or, for a tool output, subscribed) by a node of the repository, under its own
node name (``ros2 run``) or under the name a launch file of the repository gives it.
"""
import ast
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


def _node_names():
    """{module: {names it runs under}}: its own name plus names given by launch files."""
    exes, names = _executables(), {}
    for mod, path in _modules().items():
        m = re.search(r"super\(\).__init__\(\s*['\"](\w+)['\"]", path.read_text())
        names[mod] = {m.group(1)} if m else set()
    for launch in SRC.glob('*/launch/*.py'):
        text = launch.read_text()
        for exe, name in re.findall(
                r"executable\s*=\s*['\"]([\w-]+)['\"][^)]*?name\s*=\s*['\"](\w+)['\"]", text, re.S):
            if exe in exes:
                names.setdefault(exes[exe], set()).add(name)
    return names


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
            if not (isinstance(t, ast.Constant) and isinstance(t.value, str)):
                continue
            topic = t.value
            if topic.startswith('/'):
                out.add(topic)
            elif topic.startswith('~/'):
                out |= {f'/{n}/{topic[2:]}' for n in names.get(mod, ())}
            else:
                out.add('/' + topic)          # relative, root namespace
    return out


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
}

CASES = [(mod, p, 'publisher') for mod, (subs, _) in CHECKED.items() for p in subs] + \
        [(mod, p, 'subscription') for mod, (_, pubs) in CHECKED.items() for p in pubs]


@pytest.mark.parametrize('module,param,other_side', CASES, ids=lambda v: str(v))
def test_default_topic_has_a_peer(module, param, other_side):
    topic = _param_defaults(module)[param]
    peers = _endpoints(other_side)
    assert topic in peers, f'{module} {param}={topic}: no node of the repository has a {other_side} on it'
