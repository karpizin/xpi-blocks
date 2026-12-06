"""mock_hardware is never on by itself: a node whose driver library is missing stops.

bno055, mpu9250, mcp23017 and optical_flow defaulted ``mock_hardware`` to ``not HAS_HARDWARE``:
without the library they ran on simulated data that looked real.
"""
import importlib

import pytest

from xpi_commons.hardware import HardwareUnavailableError

NODES = [('xpi_sensors.bno055_node', 'BNO055Node', 'adafruit-circuitpython-bno055'),
         ('xpi_sensors.mpu9250_node', 'MPU9250Node', 'mpu9250-jmdev'),
         ('xpi_actuators.mcp23017_node', 'MCP23017Node', 'adafruit-circuitpython-mcp230xx'),
         ('xpi_navigation.optical_flow_node', 'OpticalFlowNode', 'pmw3901')]


@pytest.mark.parametrize('module,cls,package', NODES, ids=[n[1] for n in NODES])
def test_missing_library_stops_the_node(ros, monkeypatch, module, cls, package):
    mod = importlib.import_module(module)
    monkeypatch.setattr(mod, 'HAS_HARDWARE', False)
    with pytest.raises(HardwareUnavailableError, match=f'{package} is not installed'):
        getattr(mod, cls)()
    assert any(r['level'] == 'fatal' for r in ros.LOG)


@pytest.mark.parametrize('module,cls,package', NODES, ids=[n[1] for n in NODES])
def test_mock_mode_still_works_without_the_library(ros, monkeypatch, module, cls, package):
    mod = importlib.import_module(module)
    monkeypatch.setattr(mod, 'HAS_HARDWARE', False)
    ros.OVERRIDES.update(mock_hardware=True)
    node = getattr(mod, cls)()
    assert node.mock_mode
