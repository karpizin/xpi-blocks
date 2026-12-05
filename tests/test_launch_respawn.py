"""Every node started by a launch file is restarted after it exits (respawn:=false turns it off).

Static check (AST), like test_launch_params: no ROS needed. rviz2 is left alone: closing its
window is how the user stops it.
"""
import ast
import glob
import os

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCH_FILES = sorted(glob.glob(os.path.join(REPO, 'src', '*', 'launch', '*.py')))
NO_RESPAWN = {'rviz2'}


def _node_calls(tree):
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, 'id', getattr(call.func, 'attr', None)) == 'Node':
            yield call


def _kw(call, name):
    return next((k.value for k in call.keywords if k.arg == name), None)


def test_launch_files_found():
    assert len(LAUNCH_FILES) > 100


@pytest.mark.parametrize('path', LAUNCH_FILES, ids=lambda p: os.path.relpath(p, REPO))
def test_nodes_respawn(path):
    tree = ast.parse(open(path).read())
    calls = list(_node_calls(tree))
    if not calls:
        pytest.skip('no Node actions')
    for call in calls:
        exe = _kw(call, 'executable')
        exe = exe.value if isinstance(exe, ast.Constant) else None
        has = any(k.arg is None and getattr(k.value, 'id', '') == 'RESPAWN' for k in call.keywords)
        if exe in NO_RESPAWN:
            assert not has, f'{exe} should not respawn'
        else:
            assert has, f'Node(executable={exe!r}) at line {call.lineno} has no **RESPAWN'
    text = open(path).read()
    assert "RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}" in text
    assert "DeclareLaunchArgument('respawn', default_value='true'" in text
