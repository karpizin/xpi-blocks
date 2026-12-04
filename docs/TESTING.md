# Testing in XPI-Blocks

This project uses `pytest` alongside standard ROS2 testing tools (`ament_cmake_pytest`).

## 🛠 Environment Setup

To run tests locally (even on macOS or Windows) without real hardware:

```bash
# Enable GPIO emulation
export GPIOZERO_PIN_FACTORY=mock
```

## 🧪 Running Tests

### Without ROS 2 (smoke tests)
Checks that every node starts in mock mode, that shipped parameter files are accepted and
that the hexapod math is right. Needs only Python 3.10+; also runs in CI:
```bash
pip install -r tests/requirements.txt
python -m pytest tests/ projects/hexapod_master/test -rs
```
See [tests/README.md](../tests/README.md) for what the ROS stub checks.
`tests/test_no_silent_mock.py` also starts every hardware node with `mock_hardware:=false` and no
hardware, and fails if a node switches to mock mode on its own or publishes anything.
`tests/test_actuator_inputs.py` feeds every subscription of every actuator node (xpi_actuators,
xpi_hci; in each configuration listed in `CONFIGS`) the default message and hostile ones: NaN and
inf in every float field, long strings and arrays, strings like `nan`, `:` or `0:1:2`. A callback
must not let a programming error escape, timers must keep running and `destroy_node()` must
complete. When you add an actuator node with a mode parameter, add its modes to `CONFIGS`.
`tests/test_led_catalog.py` keeps the [LED effects catalog](../blocks/actuators/leds/ws2812_effects/EFFECTS_CATALOG.md)
and the effect count in its README in step with the library.

### Via colcon (Recommended)
This command builds packages and runs all tests in the workspace:
```bash
colcon test --packages-select xpi_sensors
colcon test-result --verbose
```

### Directly via pytest
For rapid debugging of a specific file:
```bash
python -m pytest tests/test_lora.py -q                # one file
python -m pytest projects/hexapod_master/test -q     # hexapod math, gait, e-stop
python -m pytest tests/test_docs.py -q               # documentation vs. code
```

### What the suite checks besides the nodes
*   `test_parameters_declared.py` / `test_parameters_used.py`: every parameter a node reads is
    declared, and every declared parameter has an effect.
*   `test_package_manifests.py`: package.xml lists what the code imports and the launch files start.
*   `test_launch_params.py`, `test_config_params.py`: launch files and YAML only set declared parameters.
*   `test_docs.py`: `ros2 run` / `ros2 launch` commands, links, documented parameters (with their
    defaults) and topics match the code.
*   `src/xpi_realtime`: gtests for the C++ nodes (`colcon test --packages-select xpi_realtime`).

## 🧩 Testing Principles

1.  **Use MagicMock**: We replace `sensor` or `bus` objects to test ROS message publication logic independently of the hardware.
2.  **Context Isolation**: Each test must initialize and shutdown its own ROS2 node context.
3.  **Type Validation**: Always verify message types and value ranges for published `sensor_msgs`.

Example Mock for I2C:
```python
from unittest.mock import MagicMock
mock_bus = MagicMock()
mock_bus.read_byte_data.return_value = 0x42
```