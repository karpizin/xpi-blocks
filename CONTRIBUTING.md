# Contributing to XPI-Blocks

Thank you for your interest in contributing to XPI-Blocks! This project aims to simplify robotics development by providing modular, well-documented ROS2 blocks for Raspberry Pi.

To maintain high quality and consistency, we ask all contributors to follow these guidelines.

## 🌿 Branching Strategy

We use a standard branching model:
*   **main**: The stable branch. Represents the latest production-ready state.
*   **develop**: The integration branch for new features. All Pull Requests should be targeted here.
*   **feature/name**: For new device drivers or major features. Created from `develop`.
*   **fix/name**: For bug fixes.
*   **docs/name**: For documentation improvements.

## 📝 Commit Guidelines

We recommend using [Conventional Commits](https://www.conventionalcommits.org/):
*   `feat: add driver for BME680 sensor`
*   `fix: resolve I2C timeout in IP5306 node`
*   `docs: update wiring diagram for INA219`
*   `refactor: clean up GPIO handling in sonar node`

## 💻 Code Standards

### Python (ROS2 Nodes)
*   Follow **PEP 8**; `ruff check src/ tests/` must pass (rules in `ruff.toml`).
*   Use `rclpy` best practices.
*   Avoid hardcoded values; use ROS2 parameters, and declare every parameter you read. A declared
    parameter must have an effect (`tests/test_parameters_used.py`).
*   Hardware nodes take `mock_hardware`; without it a missing device is an error
    (`xpi_commons.hardware.hardware_unavailable`), never silent simulated data.
*   `main()` is one line: `return run_node(MyNode, args)` (`xpi_commons.run`). It ends quietly on
    Ctrl-C and when `ros2 launch` stops the node, turns missing hardware and invalid parameters
    (raise `ValueError` in `__init__`) into one fatal log line and exit code 1, and runs an
    optional `cleanup=lambda node: ...` before the node is destroyed. Sensor nodes derive from
    `xpi_commons.sensor_node.SensorNode` (docs/SENSOR_DIAGNOSTICS.md).
*   Anything that moves the robot publishes `geometry_msgs/Twist` on its own `cmd_vel/<name>`
    input of `cmd_vel_mux`, never straight to a motor driver.
*   Launch files: every `Node(...)` gets `**RESPAWN` and the `respawn` launch argument (copy
    both from any launch file; `tests/test_launch_respawn.py` checks it).
*   Serial devices: open the port with `xpi_commons.serial_port.ReconnectingSerial` (same
    interface as `serial.Serial`), so the node survives the USB adapter being replugged.
*   Timing-critical GPIO (pulse trains, bit-banging, edge counting) belongs in `src/xpi_realtime` (C++).
*   New Python dependencies go into `requirements.txt`; regenerate the locks with
    `scripts/update-requirements-lock.sh`. CI fails on a package with a known vulnerability
    (`scripts/audit-python-deps.py`, needs `pip install pip-audit`); upgrade it, or if that is
    impossible, add it with the reason to `requirements-audit-exceptions.txt`. ROS dependencies
    go into the package's `package.xml`.
*   Always include clear logging (`self.get_logger().info(...)`).

### Documentation (The "Block" Standard)
Every new device driver must include a documentation folder in `blocks/<category>/<device_name>/` containing:
1.  **README.md**: Overview, wiring table, parameters, and topic interface. Use a parameter table
    (`| Parameter | Type | Default | Description |`) or `* \`name\` (type, default: \`value\`)`
    bullets under a "Parameters" heading: `tests/test_docs.py` checks them, the topics and the
    `ros2 run` / `ros2 launch` commands against the code.
2.  **Visuals**: Wiring diagrams or photos (if possible).

## 🚀 Pull Request Process

1.  **Fork the repository** and create your branch from `develop`.
2.  **Test**: `python -m pytest tests/ projects/hexapod_master/test` (no ROS needed) must pass.
3.  **Verify on Hardware**: If you are adding a driver, you *must* test it on a physical Raspberry Pi with the actual device.
4.  **Update Roadmap**: If adding a new device, move it from "Backlog" to "Implemented" in `ROADMAP.md`.
5.  **Submit PR**: Target your PR to the **develop** branch. Describe what you've added, provide a log of the node running successfully, and link any related issues.
6.  **Code Review**: At least one maintainer must review and approve your PR before merging into `develop`.
7.  **Changelog**: Add a line under "Unreleased" in `CHANGELOG.md`; mark changes in behaviour with ⚠️.
8.  **Release**: Periodically, `develop` will be merged into `main` for stable releases.

## 🛠 Development Environment

The easiest way to develop is using the provided **Dev Container** (VS Code) or the **Dockerfile**, which contains all ROS2 Humble dependencies.

```bash
# Build the dev image
docker compose build
```

## ⚖️ License

By contributing, you agree that your contributions will be licensed under the project's **Apache License 2.0**.
