"""Checks of the computer the blocks run on: buses, permissions, Pi configuration, ROS, Python.

``root`` is prepended to every path, so the tests run the checks against a fake file tree.
"""
import glob
import grp
import importlib.util
import os
import re
from dataclasses import dataclass

from . import kb


@dataclass
class Check:
    name: str
    status: str          # 'ok', 'warn', 'fail' or 'info'
    detail: str
    hint: str = ''

    def as_dict(self):
        return dict(name=self.name, status=self.status, detail=self.detail, hint=self.hint)


def _read(root, path):
    try:
        with open(root + path, errors='replace') as f:
            return f.read().replace('\x00', '').strip()
    except OSError:
        return None


def _glob(root, pattern):
    return sorted(p[len(root):] for p in glob.glob(root + pattern))


def board(root=''):
    model = _read(root, '/proc/device-tree/model')
    container = os.path.exists(root + '/.dockerenv')
    detail = (model or 'not a Raspberry Pi (no device-tree model)') + (', in a container' if container else '')
    return Check('board', 'info', detail)


def config_txt(root=''):
    for path in ('/boot/firmware/config.txt', '/boot/config.txt'):
        text = _read(root, path)
        if text is not None:
            lines = [ln.split('#')[0].strip() for ln in text.splitlines()]
            lines = [ln for ln in lines if ln]
            on = {k: any(re.fullmatch(rf'{k}\s*=\s*(on|1|true)', ln) for ln in lines)
                  for k in ('dtparam=i2c_arm', 'dtparam=spi', 'enable_uart')}
            overlays = [ln.split('=', 1)[1] for ln in lines if ln.startswith('dtoverlay=')]
            return path, on, overlays
    return None, {}, []


def device_nodes(root='', container=False):
    checks = []
    path, on, overlays = config_txt(root)
    where = f' (in {path})' if path else ''
    in_docker = ' In Docker pass the device: --device {dev}.' if container else ''
    i2c = _glob(root, '/dev/i2c-*')
    if i2c:
        checks.append(Check('I2C', 'ok', ', '.join(i2c)))
    else:
        checks.append(Check('I2C', 'fail', 'no /dev/i2c-* device',
                            f'Enable it: dtparam=i2c_arm=on{where} or raspi-config, then reboot.'
                            + in_docker.format(dev='/dev/i2c-1')))
    spi = _glob(root, '/dev/spidev*')
    checks.append(Check('SPI', 'ok' if spi else 'warn', ', '.join(spi) or 'no /dev/spidev* device',
                        '' if spi else f'Only needed for SPI blocks (WS2812 over SPI, TFT, MI48, '
                        f'W25Qxx): dtparam=spi=on{where}.'))
    chips = _glob(root, '/dev/gpiochip*')
    checks.append(Check('GPIO', 'ok' if chips else 'fail', ', '.join(chips) or 'no /dev/gpiochip*',
                        '' if chips else 'The C++ blocks (xpi_realtime) and lgpio need it.'
                        + in_docker.format(dev='/dev/gpiochip0')))
    uart = [p for p in ('/dev/serial0', '/dev/ttyAMA0', '/dev/ttyS0') if os.path.exists(root + p)]
    cmdline = _read(root, '/proc/cmdline') or ''
    console = re.search(r'console=(serial0|ttyAMA0|ttyS0)', cmdline)
    if console:
        checks.append(Check('UART', 'warn', f'the Linux console uses {console.group(1)}',
                            'Serial devices on the GPIO UART will get console text: turn the serial '
                            'console off (raspi-config > Interface > Serial Port: login shell no, '
                            'hardware yes).'))
    elif uart:
        checks.append(Check('UART', 'ok', ', '.join(uart)))
    elif path:
        checks.append(Check('UART', 'warn', 'no GPIO UART', f'enable_uart=1{where} if a device is '
                            'wired to GPIO 14/15.'))
    if overlays:
        checks.append(Check('overlays', 'info', ', '.join(overlays)))
    return checks


def permissions(root='', nodes=None):
    """Device nodes the current user cannot open, with the group that would allow it."""
    nodes = nodes if nodes is not None else (
        _glob(root, '/dev/i2c-*') + _glob(root, '/dev/spidev*') + _glob(root, '/dev/gpiochip*')
        + _glob(root, '/dev/ttyAMA*') + _glob(root, '/dev/ttyUSB*') + _glob(root, '/dev/ttyACM*'))
    if os.geteuid() == 0:
        return [Check('permissions', 'ok', 'running as root')]
    missing = {}
    for n in nodes:
        if not os.access(root + n, os.R_OK | os.W_OK):
            try:
                group = grp.getgrgid(os.stat(root + n).st_gid).gr_name
            except (KeyError, OSError):
                group = '?'
            missing.setdefault(group, []).append(n)
    if not missing:
        return [Check('permissions', 'ok', f'{len(nodes)} device nodes readable and writable')]
    return [Check('permissions', 'fail', f'no access to {", ".join(v)}',
                  f'sudo usermod -aG {g} $USER, then log in again') for g, v in missing.items()]


def one_wire(root=''):
    found = []
    for d in _glob(root, '/sys/bus/w1/devices/*-*'):
        fam = os.path.basename(d).split('-')[0].lower()
        name, block = kb.ONE_WIRE.get(fam, (f'1-Wire family 0x{fam}', None))
        found.append({'id': os.path.basename(d), 'device': name,
                      'start': f'ros2 launch {block[0]} {block[1]}.launch.py' if block else None})
    return found


def ros(env=None):
    env = os.environ if env is None else env
    distro = env.get('ROS_DISTRO')
    if not distro:
        return Check('ROS 2', 'warn', 'not sourced', 'source /opt/ros/humble/setup.bash')
    prefixes = env.get('AMENT_PREFIX_PATH', '')
    if 'xpi_sensors' not in prefixes and 'xpi_' not in prefixes:
        return Check('ROS 2', 'warn', f'{distro}, xpi-blocks workspace not sourced',
                     'source install/setup.bash in the workspace (or use the Docker image)')
    return Check('ROS 2', 'ok', f'{distro}, workspace sourced')


MODULES = (('smbus2', 'I2C blocks'), ('serial', 'serial blocks (pyserial)'), ('spidev', 'SPI blocks'),
           ('lgpio', 'GPIO on a Pi 5'), ('gpiod', 'GPIO character device'), ('numpy', 'most nodes'))


def python_modules(find=importlib.util.find_spec):
    missing = [f'{m} ({why})' for m, why in MODULES if find(m) is None]
    if not missing:
        return Check('Python modules', 'ok', ', '.join(m for m, _ in MODULES))
    return Check('Python modules', 'warn', 'missing: ' + ', '.join(missing),
                 'pip install -r requirements.txt (the Docker image has them)')


def run_all(root='', env=None):
    b = board(root)
    checks = [b] + device_nodes(root, container=', in a container' in b.detail)
    checks += permissions(root) + [ros(env), python_modules()]
    return checks
