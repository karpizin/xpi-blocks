"""Every parameter a Python node reads is declared.

rclpy raises ParameterNotDeclaredException for get_parameter('x') without
declare_parameter('x') first, so such a node dies at start. Smoke tests do not see it
when the node is skipped (a missing library, as audio_level_node was: it read
'sample_rate' without declaring it). This test reads the sources instead: every literal
name passed to get_parameter() (or to a local alias of it) must be declared in the same
file, directly or through a helper such as declare_llm_parameters().
"""
import ast
import pathlib

import pytest

REPO = pathlib.Path(__file__).resolve().parent.parent
SOURCES = sorted(
    [f for f in (REPO / 'src').rglob('*.py')
     if 'test' not in f.parts and f.name != 'setup.py' and 'launch' not in f.parts]
    + list((REPO / 'projects').rglob('nodes/*.py')))


def _const_str(node):
    return node.value if isinstance(node, ast.Constant) and isinstance(node.value, str) else None


def _declared_in(tree):
    """Names declared in a tree: declare_parameter('x', ...) and declare_parameters(ns, [('x', ...)])."""
    names = set()
    for c in ast.walk(tree):
        if not (isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute)):
            continue
        if c.func.attr == 'declare_parameter' and c.args and _const_str(c.args[0]):
            names.add(c.args[0].value)
        elif c.func.attr == 'declare_parameters' and len(c.args) >= 2 and isinstance(c.args[1], (ast.List, ast.Tuple)):
            for item in c.args[1].elts:
                if isinstance(item, (ast.Tuple, ast.List)) and item.elts and _const_str(item.elts[0]):
                    names.add(item.elts[0].value)
    return names


def _helpers():
    """Module-level functions that declare parameters on a node they are given."""
    helpers = {}
    for f in SOURCES:
        for fn in ast.parse(f.read_text()).body:
            if isinstance(fn, ast.FunctionDef):
                names = _declared_in(fn)
                if names:
                    helpers[fn.name] = names
    return helpers


HELPERS = _helpers()


def _reads(tree):
    """(name, line) for each literal parameter read, through get_parameter or an alias of it."""
    aliases = {
        t.id for a in ast.walk(tree) if isinstance(a, ast.Assign)
        and isinstance(a.value, ast.Attribute) and a.value.attr == 'get_parameter'
        for t in a.targets if isinstance(t, ast.Name)}
    for c in ast.walk(tree):
        if not (isinstance(c, ast.Call) and c.args and _const_str(c.args[0])):
            continue
        f = c.func
        if (isinstance(f, ast.Attribute) and f.attr in ('get_parameter', 'get_parameter_or')) or \
           (isinstance(f, ast.Name) and f.id in aliases):
            yield c.args[0].value, c.lineno


@pytest.mark.parametrize('path', SOURCES, ids=lambda p: str(p.relative_to(REPO)))
def test_read_parameters_are_declared(path):
    tree = ast.parse(path.read_text())
    declared = _declared_in(tree)
    for c in ast.walk(tree):
        if isinstance(c, ast.Call):
            name = c.func.id if isinstance(c.func, ast.Name) else getattr(c.func, 'attr', None)
            declared |= HELPERS.get(name, set())
    missing = [f'{name} (line {line})' for name, line in _reads(tree) if name not in declared]
    assert not missing, f'read but never declared (ParameterNotDeclaredException at start): {missing}'
