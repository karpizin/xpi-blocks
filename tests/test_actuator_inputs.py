"""Every actuator node survives bad input and shuts down cleanly.

For each node class in xpi_actuators and xpi_hci (anything that drives hardware from topics):

1. it is created in mock mode (mock_hardware / use_mock / simulate);
2. every subscription callback gets the default message (zeros, empty strings and arrays) and
   hostile variants of it: NaN, +inf and -inf in every float field, float arrays holding NaN
   and inf, long strings and long arrays;
3. the timers run a few rounds (a NaN stored by a callback must not crash a timer later);
4. destroy_node() completes.

A callback that lets a programming error escape (ValueError, TypeError, ... raised in our code)
fails the test: in rclpy that exception stops the executor and the node with it. A node may
catch bad input and log it (ValueError, IndexError from a parser: that is input checking), but
a caught AttributeError, TypeError, NameError or AssertionError is a bug in the node and fails
the test too. Missing libraries and hardware errors skip the node, as in test_node_smoke.

Known, not yet fixed problems go in KNOWN_ISSUES (strict xfail).
"""
import importlib
import inspect
import math
import os
import re
import sys

import numpy as np
import pytest

from ros_stub import messages
from test_node_smoke import MOCK_OVERRIDES, MODULE_OVERRIDES, _describe, _is_bug, _missing_dependency

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(REPO, 'src')
PACKAGES = ('xpi_actuators', 'xpi_hci')
NAN, INF = float('nan'), float('inf')
LONG_STR = 'x' * 4096 + 'é€\U0001f600\n\t\x00'
LONG_ARRAY = 2048
# exceptions that are a bug in the node even when it catches and logs them
LOGGED_BUGS = (AttributeError, NameError, TypeError, AssertionError, RecursionError)
TICK_ROUNDS = 3

# Strings that parsers of "pin:state", "effect speed", numbers and colours meet in practice
ODD_STRINGS = ('nan', 'inf', '-1', '1e309', ':', '0:', ':1', '0:1:2', '99:1', ' ', 'red green')

# Other configurations to run besides the defaults: anything that changes which topics a node
# subscribes to or how it parses them.
CONFIGS = {
    'xpi_actuators.ht16k33_node': [dict(device=d) for d in (
        'bigseg7x4', 'seg14x4', 'matrix8x8', 'matrix16x8', 'matrix8x8x2', 'bargraph24')],
    'xpi_actuators.tm1637_node': [dict(display_type='decimal')],
    'xpi_actuators.ws2812_driver_node': [dict(led_count=64, matrix_width=8, matrix_height=8),
                                         dict(strip_type='sk6812_rgbw'),
                                         dict(strip_type='apa102')],
}

# (module, config label) -> reason
KNOWN_ISSUES = {
}


def _modules():
    out = []
    for pkg in PACKAGES:
        text = open(os.path.join(SRC, pkg, 'setup.py')).read()
        for module in re.findall(r"['\"]\s*[\w\-]+\s*=\s*([\w\.]+):main", text):
            if module not in out:
                out.append(module)
    return sorted(out)


def _node_classes(module):
    from rclpy.node import Node
    return [c for _, c in inspect.getmembers(module, inspect.isclass)
            if issubclass(c, Node) and c is not Node and c.__module__ == module.__name__]


# --- hostile messages -------------------------------------------------------------------------

def _fields(msg):
    return getattr(type(msg), '_fields_and_field_types', {})


def _field_type(msg, name):
    # the stub keeps the parsed FieldType in the property closure; rebuild it from the spec
    pkg = type(msg).__module__.split('.')[0]
    return messages.FieldType(_spec_of(msg)[name], pkg)


def _spec_of(msg):
    pkg, kind = type(msg).__module__.split('.')
    spec = messages._DEFS[pkg][kind][type(msg).__name__]
    return {n: t for t, n, _ in spec['fields']}


def _fill(msg, mode):
    """Set every field of ``msg`` (recursively) for ``mode``; returns False if nothing changed."""
    changed = False
    for name in _fields(msg):
        ft = _field_type(msg, name)
        py = ft.python_type() if ft.primitive else None
        try:
            if not ft.primitive and not ft.is_array:
                changed |= _fill(getattr(msg, name), mode)
                continue
            if not ft.primitive:
                if mode == 'long_arrays' and ft.fixed is None:
                    n = LONG_ARRAY if ft.bound is None else ft.bound
                    setattr(msg, name, [msg_type_default(ft) for _ in range(min(n, 64))])
                    changed = True
                continue
            if mode in ('nan', 'inf', '-inf') and py is float:
                v = {'nan': NAN, 'inf': INF, '-inf': -INF}[mode]
                if ft.is_array:
                    n = ft.fixed if ft.fixed is not None else 3
                    setattr(msg, name, [v] * n)
                else:
                    setattr(msg, name, v)
                changed = True
            elif mode == 'long_strings' and py is str and not ft.is_array:
                limit = ft.str_max if ft.str_max is not None else len(LONG_STR)
                setattr(msg, name, LONG_STR[:limit])
                changed = True
            elif mode == 'long_arrays' and ft.is_array and ft.fixed is None:
                n = LONG_ARRAY if ft.bound is None else ft.bound
                one = {bool: True, int: 1, float: 1.0, str: 'x', bytes: b'\x01'}[py]
                setattr(msg, name, [one] * n)
                changed = True
        except AssertionError:
            continue    # a value the field type cannot hold (e.g. a bounded string)
    return changed


def _non_finite_fields(msg, prefix=''):
    """[(field, value)] of NaN / inf floats in ``msg``, recursively."""
    out = []
    for name in _fields(msg):
        v = getattr(msg, name)
        path = f'{prefix}{name}'
        if hasattr(type(v), '_fields_and_field_types'):
            out += _non_finite_fields(v, path + '.')
        elif isinstance(v, float) and not math.isfinite(v):
            out.append((path, v))
        elif isinstance(v, (list, tuple)) or hasattr(v, 'typecode') or hasattr(v, 'dtype'):
            for x in v:
                if hasattr(type(x), '_fields_and_field_types'):
                    out += _non_finite_fields(x, path + '[].')
                elif isinstance(x, (float, np.floating)) and not math.isfinite(x):
                    out.append((path + '[]', float(x)))
                    break
    return out


def msg_type_default(ft):
    return ft.scalar_default()


def _set_strings(msg, value):
    changed = False
    for name in _fields(msg):
        ft = _field_type(msg, name)
        if not ft.primitive and not ft.is_array:
            changed |= _set_strings(getattr(msg, name), value)
        elif ft.primitive and ft.python_type() is str and not ft.is_array:
            try:
                setattr(msg, name, value)
                changed = True
            except AssertionError:
                pass
    return changed


def _variants(msg_type):
    yield 'default', msg_type()
    for mode in ('nan', 'inf', '-inf', 'long_strings', 'long_arrays'):
        m = msg_type()
        if _fill(m, mode):
            yield mode, m
    for text in ODD_STRINGS:
        m = msg_type()
        if not _set_strings(m, text):
            break
        yield f'string {text!r}', m


# --- the test ---------------------------------------------------------------------------------

def _config_label(config):
    return ','.join(f'{k}={v}' for k, v in config.items()) or 'default'


def _params():
    out = []
    for m in _modules():
        for config in [{}] + CONFIGS.get(m, []):
            label = _config_label(config)
            key = (m, label)
            marks = [pytest.mark.xfail(reason=KNOWN_ISSUES[key], strict=True)] \
                if key in KNOWN_ISSUES else []
            out.append(pytest.param(m, config, id=f"{m.split('.')[-1]}[{label}]", marks=marks))
    return out


def _skip_or_fail(e, what):
    if _is_bug(e):
        pytest.fail(f'{what}: {_describe(e)}', pytrace=False)
    missing = _missing_dependency(e)
    pytest.skip(f'dependency unavailable: {missing}' if missing
                else f'needs hardware/environment: {_describe(e)}')


def test_configs_name_known_modules():
    assert set(CONFIGS) <= set(_modules())


@pytest.mark.parametrize('module_name, config', _params())
def test_actuator_survives_bad_input(ros, module_name, config):
    ros.OVERRIDES.update(MOCK_OVERRIDES)
    ros.OVERRIDES.update(MODULE_OVERRIDES.get(module_name, {}))
    ros.OVERRIDES.update(config)
    sys.modules.pop(module_name, None)
    try:
        module = importlib.import_module(module_name)
    except BaseException as e:  # noqa: BLE001 - judged below
        _skip_or_fail(e, 'import failed')
    classes = _node_classes(module)
    if not classes:
        pytest.skip('no Node subclass in the module')

    problems = []
    for cls in classes:
        ros.LOG.clear()
        try:
            node = cls()
            if hasattr(node, 'xpi_autostart'):   # lifecycle actuator: active, as run_node makes it
                node.xpi_autostart()
        except BaseException as e:  # noqa: BLE001
            _skip_or_fail(e, f'{cls.__name__}() failed')
        for sub in list(node.subscriptions_):
            for label, msg in _variants(sub.msg_type):
                try:
                    sub.callback(msg)
                except BaseException as e:  # noqa: BLE001
                    if _is_bug(e):
                        problems.append(f'{sub.topic} <- {label}: {_describe(e)}')
        for pub in node.publishers_:
            for out in pub.messages:
                bad = _non_finite_fields(out)
                if bad:
                    problems.append(f'published {bad[0]} = {bad[1]} on {pub.topic} after bad input')
                    break
        try:
            node.tick(TICK_ROUNDS)
        except BaseException as e:  # noqa: BLE001
            if _is_bug(e):
                problems.append(f'timer after bad input: {_describe(e)}')
        for rec in ros.LOG:
            if rec['level'] in ('warn', 'error', 'fatal') and isinstance(rec['exc'], LOGGED_BUGS) \
                    and _is_bug(rec['exc']):
                problems.append(f'logged "{rec["msg"][:80]}" while handling {_describe(rec["exc"])}')
        try:
            node.destroy_node()
        except BaseException as e:  # noqa: BLE001
            if _is_bug(e):
                problems.append(f'destroy_node(): {_describe(e)}')
    assert not problems, '\n'.join(dict.fromkeys(problems))


def test_hostile_variants_cover_floats_strings_arrays():
    from std_msgs.msg import Float32, Float32MultiArray, String
    from geometry_msgs.msg import Twist
    labels = dict(_variants(Float32))
    assert math.isnan(labels['nan'].data) and labels['-inf'].data == -INF
    assert len(dict(_variants(String))['long_strings'].data) > 4096
    arr = dict(_variants(Float32MultiArray))
    assert math.isinf(arr['inf'].data[0]) and len(arr['long_arrays'].data) == LONG_ARRAY
    tw = dict(_variants(Twist))['nan']
    assert math.isnan(tw.linear.x) and math.isnan(tw.angular.z)
    assert ('linear.x', tw.linear.x) in [(f, v) for f, v in _non_finite_fields(tw) if f == 'linear.x']
    assert _non_finite_fields(arr['inf'])[0][0] == 'data[]'
    assert _non_finite_fields(Twist()) == []
