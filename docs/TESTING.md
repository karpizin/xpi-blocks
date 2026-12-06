# Testing in XPI-Blocks

Three test suites, all in CI:

| Suite | Runs | Where |
| :--- | :--- | :--- |
| Python nodes, tools and docs | `pytest` against an rclpy stub: no ROS 2, no hardware, any OS with Python 3.10+ | `tests/`, `projects/hexapod_master/test` |
| C++ nodes (`xpi_realtime`) | gtest with a fake GPIO chip | `src/xpi_realtime/test` |
| micro-ROS firmware | host tests of the board-independent logic, then a build of every board | `firmware/xpi_mcu` |

Nothing in CI runs on real hardware or in a real ROS 2 graph: mock mode checks the ROS side, not
the wiring. Changes that depend on rclpy behaviour (lifecycle, launch files, QoS, logging) are
also tried by hand in a ROS 2 Humble container before they are merged.

## 🧪 Python (no ROS 2 needed)

```bash
pip install -r tests/requirements.txt -c requirements-amd64.lock
pip install -r tests/requirements-optional.txt   # optional: libraries of more nodes
python -m pytest tests/ projects/hexapod_master/test -rs
```
A node whose third-party library is missing is skipped, with the library in the reason (`-rs`).
The tests set `XPI_MOCK_I2C=1`, so they never touch a real I2C bus, even on a Pi.

One file, or with coverage:
```bash
python -m pytest tests/test_lora.py -q
python -m pytest tests/ --cov=src --cov-report=term-missing   # pip install pytest-cov
```

### What the suite checks
**Every node**
*   `test_node_smoke.py`: every node (all `console_scripts` and the hexapod nodes) starts in mock
    mode, runs a few timer rounds and shuts down; nodes with a mock mode and a timer publish.
*   `test_no_silent_mock.py`: every hardware node started with `mock_hardware:=false` and no
    hardware stops with an error; it never switches to simulated data or publishes.
*   `test_actuator_inputs.py`: every subscription of every actuator gets the default message and
    hostile ones (NaN, inf, long strings, `nan`, `0:1:2`): no exception escapes a callback, timers
    keep running. Add the modes of a new actuator with a mode parameter to `CONFIGS`.
*   `test_actuator_lifecycle.py`: lifecycle transitions of the motor, ESC and servo nodes, with a
    guaranteed stop on deactivate.

**Parameters, launch files and packages**
*   `test_parameters_declared.py` / `test_parameters_used.py`: every parameter a node reads is
    declared, and every declared parameter has an effect.
*   `test_launch_params.py`, `test_config_params.py`: launch files and YAML only set declared
    parameters; every `config/*.yaml` is accepted by its node.
*   `test_launch_respawn.py`: every node in a launch file restarts after it exits.
*   `test_package_manifests.py`: `package.xml` lists what the code imports and the launch files
    start.

**Documentation**
*   `test_docs.py`: `ros2 run` / `ros2 launch` commands, relative links, documented parameters
    (with their defaults) and topics match the code.
*   `test_blocks_index.py`: every block README is linked from the [Library Index](BLOCKS_INDEX.md).
*   `test_led_catalog.py`: the [LED effects catalog](../blocks/actuators/leds/ws2812_effects/EFFECTS_CATALOG.md)
    and the effect count in its README follow the library.

**Drivers and protocols:** one file per driver or protocol (`test_lm75a.py`, `test_hdc1080_ip5306.py`,
`test_serial_reconnect.py`, `test_crsf.py`, ...) with byte-level fakes of the chip or the port,
including values from the datasheets.

### The rclpy stub
`tests/ros_stub/` reproduces Humble where mistakes are easy to make, so a node that fails there
fails on the robot too: message field types (`Float32(data=5)` raises), statically typed
parameters, lifecycle transitions, read-only node properties, one severity per logging call site.
Details: [tests/README.md](../tests/README.md).

### Writing a test
*   Use the `ros` fixture: it clears the stub between tests and destroys the nodes afterwards;
    `ros.OVERRIDES.update(name=value)` sets parameters, `ros.LOG` holds the log records,
    `publisher.messages` the published messages.
*   Fake the hardware at the boundary the node uses: a class with the bus or port methods
    (`read_i2c_block_data`, `in_waiting`, `read`, `xfer2`), put in with `monkeypatch` where the
    node gets it (`get_smbus`, `serial.Serial`, `spidev.SpiDev`). A fake that answers like the
    chip (registers, commands, BUSY bits) finds more than a `MagicMock` that answers anything.
*   Check the physical values against the datasheet's examples, and check what happens without
    the hardware and on a read error: no message, a stop with an error.
*   Threads: wait for a condition with a timeout instead of a fixed sleep.

## 🔧 C++ (`xpi_realtime`)
```bash
colcon build --packages-select xpi_realtime
colcon test --packages-select xpi_realtime && colcon test-result --verbose
```
The decoding and timing parts (quadrature, stepper ramps, LD19 frames, HX711, sonar, frequency,
odometry) are tested without ROS; the nodes with a fake GPIO chip.

## 📟 Firmware (`firmware/xpi_mcu`)
```bash
cd firmware/xpi_mcu
pio test -e native         # host tests of lib/xpi_core
pio run -e esp32dev        # one board; CI builds all of them
```
