"""Every parameter a launch file passes to a node must be one the node declares.

ROS 2 silently ignores parameters a node never declares, and the node runs on its
defaults: smart_motor.launch.py once set the TB6612 pins as pin_ain1/pin_pwma, which the
driver does not know, so it drove its default GPIOs instead of the wired ones.
The check is static (AST of the launch files, declare_parameter calls in the node), so it
needs neither ROS nor launch_ros.
"""
import ast
import glob
import os
import re

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(REPO, 'src')

ENTRY_RE = re.compile(r"['\"]\s*([\w\-]+)\s*=\s*([\w\.]+):(\w+)")


def _entry_points():
    """(package, executable) -> path of the module that implements it."""
    eps = {}
    for setup in glob.glob(os.path.join(SRC, '*', 'setup.py')):
        pkg = os.path.basename(os.path.dirname(setup))
        for exe, module, _func in ENTRY_RE.findall(open(setup).read()):
            eps[(pkg, exe)] = os.path.join(SRC, pkg, *module.split('.')) + '.py'
    return eps


def _camel(name):
    return ''.join(p.capitalize() for p in name.split('_'))  # stepper_node_base -> StepperNodeBase


def _cpp_executables():
    """(package, executable) -> sources that declare its parameters, for ament_cmake packages.

    Convention (xpi_realtime): executable X is implemented in src/X.cpp, parameters of a base
    class FooBar live in src/foo_bar.cpp (used when src/X.cpp names FooBar), and parameters are declared with declare_*(*this, "name", ...).
    """
    eps = {}
    for cmake in glob.glob(os.path.join(SRC, '*', 'CMakeLists.txt')):
        pkg_dir = os.path.dirname(cmake)
        pkg = os.path.basename(pkg_dir)
        text = open(cmake).read()
        names = re.findall(r'set\(NODES ([\w ]+)\)', text)
        for exe in (names[0].split() if names else []):
            main = os.path.join(pkg_dir, 'src', exe + '.cpp')
            code = open(main).read()
            bases = [b for b in glob.glob(os.path.join(pkg_dir, 'src', '*_base.cpp'))
                     if _camel(os.path.basename(b)[:-4]) in code]
            eps[(pkg, exe)] = [main] + bases
    return eps


ENTRY_POINTS = {**_entry_points(), **_cpp_executables()}


BASE_CLASSES = {
    'xpi_commons.actuator': os.path.join(SRC, 'xpi_commons', 'xpi_commons', 'actuator.py'),
}


def _declared(module_path):
    if isinstance(module_path, list):  # C++ sources
        source = ''.join(open(f).read() for f in module_path)
        return set(re.findall(r'declare_\w+\(\s*\*this,\s*"([\w\.]+)"', source))
    source = open(module_path).read()
    names = set(re.findall(r"declare_parameter\(\s*['\"]([\w\.]+)['\"]", source))
    for base_module, base_path in BASE_CLASSES.items():   # parameters a base class declares
        if base_module in source:
            names |= _declared(base_path)
    if 'declare_llm_parameters' in source:
        from xpi_llm.llm_params import LLM_PARAMETERS
        names |= set(LLM_PARAMETERS)
    return names


def _const(node):
    return node.value if isinstance(node, ast.Constant) else None


def _launch_nodes():
    """(launch file, package, executable, {param: line}) for each Node(...) with a literal dict."""
    found = []
    for path in sorted(glob.glob(os.path.join(SRC, '*', 'launch', '*.py'))):
        tree = ast.parse(open(path).read(), path)
        for call in ast.walk(tree):
            if not (isinstance(call, ast.Call) and getattr(call.func, 'id', getattr(call.func, 'attr', None)) == 'Node'):
                continue
            kw = {k.arg: k.value for k in call.keywords}
            pkg, exe = _const(kw.get('package')), _const(kw.get('executable'))
            if not (isinstance(pkg, str) and isinstance(exe, str)):
                continue
            params = {}
            plist = kw.get('parameters')
            for item in getattr(plist, 'elts', []):
                if isinstance(item, ast.Dict):
                    for key in item.keys:
                        if isinstance(_const(key), str):
                            params[key.value] = key.lineno
            found.append((os.path.relpath(path, REPO), pkg, exe, params))
    return found


LAUNCH_NODES = _launch_nodes()


def test_launch_files_found():
    assert len(LAUNCH_NODES) > 80


@pytest.mark.parametrize('launch_file,pkg,exe,params', LAUNCH_NODES,
                         ids=[f'{os.path.basename(f)}:{e}' for f, _, e, _ in LAUNCH_NODES])
def test_launch_parameters_are_declared(launch_file, pkg, exe, params):
    if not pkg.startswith('xpi_'):
        pytest.skip(f'{pkg} is not part of this repository')
    module = ENTRY_POINTS.get((pkg, exe))
    assert module, f'{launch_file}: executable {pkg}/{exe} is not in setup.py entry_points or CMakeLists NODES'
    unknown = {name: line for name, line in params.items() if name not in _declared(module)}
    assert not unknown, (
        f'{launch_file}: {exe} does not declare ' +
        ', '.join(f'{n!r} (line {line})' for n, line in sorted(unknown.items())) +
        ' — ROS 2 would ignore them and use the defaults')
