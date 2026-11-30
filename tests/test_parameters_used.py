"""Every declared ROS parameter must change something.

A parameter that is declared but never read (or read into an attribute nobody uses) is accepted
silently from YAML and launch files, so the user believes it works: wrong I2C address, ignored
current limit, ignored pins. This test finds them statically in every node module.

A parameter counts as read when its name appears in the module outside its declaration
(``get_parameter('x')``, ``p.name == 'x'``, a tuple of names looped over) or matches an f-string
(``get_parameter(f'{motor}_pwm')``). If it is read straight into ``self.attr = ...``, that
attribute must also be used somewhere.
"""
import ast
import pathlib
import re
from collections import Counter

import pytest

SRC = pathlib.Path(__file__).resolve().parent.parent / 'src'
MODULES = sorted(f for f in SRC.glob('*/*/**/*.py') if 'test' not in f.relative_to(SRC).parts[2:])


def _str_const(node):
    return node.value if isinstance(node, ast.Constant) and isinstance(node.value, str) else None


def _declared(tree):
    """{name: line} and the ids of the constants that declare them."""
    decl, nodes = {}, set()
    for n in ast.walk(tree):
        if not (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)):
            continue
        if n.func.attr == 'declare_parameter' and n.args and _str_const(n.args[0]):
            decl[n.args[0].value] = n.lineno
            nodes.add(id(n.args[0]))
        elif n.func.attr == 'declare_parameters':
            for e in ast.walk(n):
                if isinstance(e, ast.Tuple) and e.elts and _str_const(e.elts[0]):
                    decl[e.elts[0].value] = e.lineno
                    nodes.add(id(e.elts[0]))
    return decl, nodes


def _fstring_patterns(tree):
    pats = []
    for n in ast.walk(tree):
        if isinstance(n, ast.JoinedStr):
            parts = [re.escape(v.value) if isinstance(v, ast.Constant) else r'\w+' for v in n.values]
            pats.append(re.compile(''.join(parts)))
    return pats


def _param_of(value):
    """'x' for self.get_parameter('x').value (also wrapped in a call such as float(...))."""
    if isinstance(value, ast.Call) and value.args and not (
            isinstance(value.func, ast.Attribute) and value.func.attr == 'get_parameter'):
        return _param_of(value.args[0])
    if isinstance(value, ast.Attribute) and value.attr in ('value', 'get_parameter_value'):
        value = value.value
    if isinstance(value, ast.Call) and isinstance(value.func, ast.Attribute) \
            and value.func.attr == 'get_parameter' and value.args:
        return _str_const(value.args[0])
    return None


def unused_parameters(path):
    tree = ast.parse(path.read_text())
    decl, decl_nodes = _declared(tree)
    if not decl:
        return []
    mentions = Counter(n.value for n in ast.walk(tree)
                       if _str_const(n) is not None and id(n) not in decl_nodes)
    pats = _fstring_patterns(tree)

    # self.attr = self.get_parameter('x').value: the attribute must be used
    stored, loads = {}, Counter()
    for n in ast.walk(tree):
        if isinstance(n, ast.Assign) and len(n.targets) == 1:
            t = n.targets[0]
            if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) and t.value.id == 'self':
                name = _param_of(n.value)
                if name:
                    stored.setdefault(name, set()).add(t.attr)
        if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Load):
            loads[n.attr] += 1

    unused = []
    for name, line in decl.items():
        if not mentions[name] and not any(p.fullmatch(name) for p in pats):
            unused.append(f'{name} (line {line}): never read')
        elif name in stored and mentions[name] == 1 and not any(loads[a] for a in stored[name]):
            unused.append(f'{name} (line {line}): read into self.{"/".join(sorted(stored[name]))}, never used')
    return unused


@pytest.mark.parametrize('path', MODULES, ids=lambda p: str(p.relative_to(SRC)))
def test_declared_parameters_are_used(path):
    unused = unused_parameters(path)
    assert not unused, 'declared but without effect: ' + '; '.join(unused)
