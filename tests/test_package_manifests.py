"""Package metadata: every node module has a ros2 run entry point, manifests are filled in."""
import ast
import pathlib
import re
import xml.etree.ElementTree as ET

import pytest

SRC = pathlib.Path(__file__).resolve().parent.parent / 'src'
PACKAGES = sorted(p for p in SRC.iterdir() if (p / 'package.xml').exists())


def _entry_points(pkg):
    tree = ast.parse((pkg / 'setup.py').read_text())
    targets = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            m = re.fullmatch(r'\s*[\w.-]+\s*=\s*([\w.]+):\w+\s*', node.value)
            if m:
                targets.add(m.group(1))
    return targets


@pytest.mark.parametrize('pkg', PACKAGES, ids=lambda p: p.name)
def test_every_node_module_has_entry_point(pkg):
    if not (pkg / 'setup.py').exists():
        pytest.skip('ament_cmake package: executables are in CMakeLists.txt')
    registered = _entry_points(pkg)
    missing = []
    for f in sorted((pkg / pkg.name).rglob('*_node.py')):
        if 'def main(' not in f.read_text():
            continue
        module = '.'.join(f.relative_to(pkg).with_suffix('').parts)
        if module not in registered:
            missing.append(module)
    assert not missing, f'not runnable with ros2 run: {missing}'


@pytest.mark.parametrize('pkg', PACKAGES, ids=lambda p: p.name)
def test_manifest_filled_in(pkg):
    root = ET.parse(pkg / 'package.xml').getroot()
    emails = [m.get('email') for m in root.findall('maintainer')]
    assert emails and not any('example.com' in e for e in emails)
    deps = [d for tag in ('depend', 'exec_depend', 'build_depend') for d in root.findall(tag)]
    assert deps, 'package.xml declares no dependencies'
    for f in ('setup.py', 'CMakeLists.txt'):
        if (pkg / f).exists():
            assert 'example.com' not in (pkg / f).read_text()


# Python modules that come from ROS packages (rosdep keys of the same name).
ROS_MODULES = {'rclpy', 'cv_bridge', 'ament_index_python', 'launch', 'launch_ros',
               'tf_transformations', 'tf2_ros', 'message_filters', 'rosbag2_py'}
ROS_MODULE_RE = re.compile(r'\w+_(msgs|srvs|interfaces)$|xpi_\w+$')
LAUNCH_REF_RE = re.compile(
    r"""(?:package\s*=\s*|FindPackageShare\(\s*|get_package_share_directory\(\s*)['"]([a-z][\w]*)['"]""")
# Started only by an optional launch file and too heavy for the image (GUI, SLAM): install them
# yourself when you use that launch file.
OPTIONAL_LAUNCH_DEPS = {'xpi_navigation': {'slam_toolbox', 'rviz2'},
                        'xpi_sensors': {'v4l2_camera'},   # camera.launch.py: apt ros-humble-v4l2-camera
                        # rover_mcu.launch.py agent:=serial|udp; the default runs the agent's own image
                        'xpi_projects': {'micro_ros_agent'}}


def _declared(pkg):
    root = ET.parse(pkg / 'package.xml').getroot()
    return {d.text.strip() for tag in ('depend', 'exec_depend', 'build_depend', 'buildtool_depend')
            for d in root.findall(tag)}


def _used(pkg):
    """ROS packages imported by the package's code or started by its launch files."""
    used = {}
    for f in pkg.rglob('*.py'):
        if 'test' in f.relative_to(pkg).parts:
            continue
        text = f.read_text()
        for node in ast.walk(ast.parse(text)):
            if isinstance(node, ast.Import):
                mods = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
                mods = [node.module]
            else:
                continue
            for m in mods:
                top = m.split('.')[0]
                if top in ROS_MODULES or ROS_MODULE_RE.fullmatch(top):
                    used.setdefault(top, f.relative_to(pkg).as_posix())
        if 'launch' in f.relative_to(pkg).parts:
            for name in LAUNCH_REF_RE.findall(text):
                used.setdefault(name, f.relative_to(pkg).as_posix())
    used.pop(pkg.name, None)
    return used


@pytest.mark.parametrize('pkg', PACKAGES, ids=lambda p: p.name)
def test_ros_dependencies_declared(pkg):
    """rosdep installs only what package.xml lists: an undeclared msgs package or launch target
    fails on a clean machine with ModuleNotFoundError or 'package not found'."""
    used = _used(pkg)
    missing = {name: where for name, where in used.items()
               if name not in _declared(pkg) and name not in OPTIONAL_LAUNCH_DEPS.get(pkg.name, ())}
    assert not missing, f'add to package.xml: {missing}'


@pytest.mark.parametrize('pkg', PACKAGES, ids=lambda p: p.name)
def test_python_executables_land_in_libexec(pkg):
    """ros2 run / ros2 launch look in lib/<package>; without setup.cfg the scripts go to bin/
    and every node of the package is 'not found'."""
    if not (pkg / 'setup.py').exists():
        pytest.skip('ament_cmake package')
    cfg = pkg / 'setup.cfg'
    assert cfg.exists(), 'setup.cfg missing: the nodes cannot be started with ros2 run'
    text = cfg.read_text()
    assert f'install_scripts=$base/lib/{pkg.name}' in text.replace(' ', '')
    assert f'script_dir=$base/lib/{pkg.name}' in text.replace(' ', '')
