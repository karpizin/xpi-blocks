# XPI-Blocks: Architecture

How the project is organised and the rules its code follows. Each rule names the helper that
implements it and, where there is one, the test that enforces it: a rule without either is a
wish, and this document lists only what the code does.

## 1. Repository & Package Organization
Packages are split by function, so a user who only needs GPIO does not install OpenCV or an
LLM client.

```text
src/
├── xpi_commons/          # Shared helpers (run_node, SensorNode, ActuatorNode, I2C, serial, e-stop), storage blocks
├── xpi_inputs/           # Joysticks, RC receivers, keyboard, mouse, web joystick, Telegram, gestures
├── xpi_sensors/          # Environment, IMU, range, LiDAR, GPS, power, audio-level and camera sensors
├── xpi_actuators/        # Motors, ESCs, servos, cmd_vel_mux, diff drive, LEDs, displays, relays
├── xpi_realtime/         # C++ (rclcpp + libgpiod): encoders, steppers, sonar, HX711, LD19, odometry
├── xpi_comms/            # Bridges: serial, Modbus, CAN, LoRa, Meshtastic, BLE, MQTT, LTE, HC-12
├── xpi_audio/            # Speech to text (Whisper), text to speech (Piper), beat detection
├── xpi_hci/              # Faces and expressions
├── xpi_llm/              # LLM clients, tool calling, MCP server and agent, VLM, analyzers
├── xpi_navigation/       # SLAM launch, UWB / BLE positioning, beacon SLAM
├── xpi_vision/           # ArUco marker tracking
├── xpi_tools/            # xpi_doctor (hardware check), xpi_top (terminal dashboard)
└── xpi_projects/         # Launch files that combine blocks (rovers, smart motor, weather station)
blocks/                   # One README per block: wiring, parameters, topics, launch commands
firmware/xpi_mcu/         # micro-ROS firmware for an ESP32 / Pico next to the Pi
projects/                 # Integrated robots (hexapod, weather station, swarm) with their own nodes
tests/                    # Tests without ROS 2 (rclpy stub), see tests/README.md
```

Only standard ROS message packages are used; a dedicated `xpi_interfaces` package can be added
when custom messages, services or actions become necessary.

## 2. Node Design
Every Python node is one of three kinds, and every one is started the same way.

*   **Start-up:** `main()` is `return run_node(NodeClass, args)` (`xpi_commons.run`). It gives all
    nodes the same behaviour: Ctrl-C ends cleanly, a configuration error (`ValueError`, a wrong
    parameter type) is one `invalid configuration: ...` line and exit code 1, missing hardware is
    one fatal line and exit code 1, and `destroy_node()` always runs.
*   **Plain nodes** derive from `rclpy.node.Node`: tools, bridges, LLM nodes.
*   **Sensor nodes** derive from `xpi_commons.sensor_node.SensorNode` (61 nodes). They get
    `/diagnostics` (OK / WARN / ERROR from what they publish and log) and a threshold alert on
    `~/alert` without code of their own ([guide](docs/SENSOR_DIAGNOSTICS.md)).
*   **Actuator nodes** (motors, ESC, servos) derive from `xpi_commons.actuator.ActuatorNode`, an
    rclpy `LifecycleNode`: the hardware is opened with every output stopped, commands count only
    while active, deactivate always stops first. `autostart` (default true) configures and
    activates them at start ([guide](docs/ACTUATOR_LIFECYCLE.md)). The C++ nodes in
    `xpi_realtime` are plain rclcpp nodes.

## 3. Configuration & Parameters
*   **No hardcoding:** GPIO pins, I2C addresses, ports, rates and limits are ROS parameters
    (`test_parameters_declared.py`: every parameter a node reads is declared;
    `test_parameters_used.py`: every declared parameter has an effect).
*   **Checked at start:** a value the node cannot work with (a rate of 0, an unknown mode, a
    pin list of the wrong length) raises `ValueError` in `__init__`, which run_node reports as an
    invalid configuration. It is not replaced by a default.
*   **Documented in the block README:** every block README has a parameter table (or list) with
    the defaults; `test_docs.py` checks that each documented parameter exists and its default
    matches the code. A `ParameterDescriptor` in code is used where rclpy needs one (dynamic
    typing of list parameters) rather than for descriptions.
*   **YAML:** blocks with many settings ship a parameter file in their package's `config/`
    (11 today); launch files and these files may only set declared parameters
    (`test_launch_params.py`, `test_config_params.py`).

## 4. Hardware Abstraction Layer (HAL)
*   **Libraries:** `gpiozero` 2.x on lgpio for GPIO in Python (every Pi including the Pi 5, through
    `/dev/gpiochip0`), libgpiod in C++, `smbus2` for I2C through `xpi_commons.i2c_helper.get_smbus`,
    Adafruit CircuitPython drivers through Blinka where they exist.
*   **Mock mode:** hardware nodes have `mock_hardware` (default false). With it they run on
    simulated data, for development without a Pi; `XPI_MOCK_I2C=1` makes `get_smbus` return a
    mock bus for every node (the tests set it).
*   **No silent fallback:** simulated data is published only when it is asked for with
    `mock_hardware:=true`. If the hardware cannot be initialized without it, the node fails with
    a clear error (`xpi_commons.hardware.hardware_unavailable()`), never switches to mock on its
    own: simulated readings look real, and everything downstream (an LLM agent included) would
    act on them. A runtime read error stops publishing until the device is back; it does not
    switch to mock either. `tests/test_no_silent_mock.py` checks this for every node that has a
    `mock_hardware` parameter or opens an I2C bus, a serial port, SPI or GPIO itself.
*   **Serial ports come back:** nodes open UART / USB-serial devices with
    `xpi_commons.serial_port.ReconnectingSerial` instead of `serial.Serial`. A missing port at
    start still stops the node; a port lost later (USB unplugged, a modem re-enumerating) is
    closed, logged once and reopened every second, and the node publishes again as soon as the
    device is back. Devices that restart with their defaults are configured again in
    `on_reconnect` (frame rate, passive mode, radar tracking mode, modem setup).
*   **Restart after a crash:** every node in a launch file is started with `**RESPAWN`
    (`respawn`, default `true`, and a 3 s `respawn_delay`): a node that exits (an exception, a
    lost device) comes back by itself. Safety does not depend on it (motor watchdogs stop the
    motors as soon as commands stop), but the function does. A node whose hardware is missing
    is retried every 3 s with its fatal line, so a device plugged in later is picked up;
    `respawn:=false` keeps it stopped. rviz2 is not restarted. `tests/test_launch_respawn.py`
    checks every launch file.

## 5. Motion & Safety
*   **One path to the motors:** every velocity source (RC, gamepad, web, BLE, gestures, LLM
    agent, MCP) publishes `geometry_msgs/Twist` on its own input of `cmd_vel_mux`
    (`cmd_vel/<name>`); only the mux output drives `diff_drive` or the hexapod gait. Sources have
    priorities and timeouts; a safety input (a Bool such as a sensor's `~/alert` or the mmWave
    radar's person-nearby signal) stops the output while it is true.
*   **Emergency stop:** latched in the mux, from a topic or a normally-closed GPIO button, released
    only by a service call. Nodes that move hardware without the mux follow its state through
    `xpi_commons.estop.EstopMonitor`: the LLM tools, the MCP server and agent, the hexapod gait
    and body nodes.
*   **Command timeouts everywhere:** diff_drive, every motor and ESC driver, the C++ steppers, and
    the PCA9685 and direct servo nodes when `cmd_timeout` is set: when commands stop, the output
    stops. NaN and infinities in a command stop the motor instead of reaching the hardware
    (`tests/test_actuator_inputs.py` feeds every actuator hostile values).
*   **Microcontroller:** the `xpi_mcu` firmware stops its motors by itself on a command timeout,
    a lost agent or its own stop button.

## 6. Topics & Interfaces
*   **Standard types:** `sensor_msgs`, `geometry_msgs`, `std_msgs`, `nav_msgs` and
    `diagnostic_msgs`; a distance sensor publishes `sensor_msgs/Range`, not a bare float.
*   **Names:** private topics (`~/range`, `~/scan`, `~/cmd`) under the node name, so two devices
    of the same kind run side by side with different node names; global names only where nodes
    are meant to meet (`/odom`, `/diagnostics`, `/tf`, the e-stop state). Every topic is
    remappable, e.g. a LiDAR's `~/scan` to `/scan` for slam_toolbox.
*   **Documented:** each block README lists its topics; `test_docs.py` checks that every
    documented topic is used by the node.

## 7. AI & LLM Integration
*   **One client interface:** Gemini, Ollama, llama.cpp, OpenAI-compatible servers, DashScope
    (Qwen) and OpenRouter behind `xpi_llm.llm_clients`, chosen with `llm_client_type`
    ([guide](docs/LOCAL_LLM.md)).
*   **Tools are checked in code:** a model's tool call is validated (`xpi_llm/tool_args.py`) before
    anything reaches the hardware; motion goes through the mux and tools refuse to act during an
    emergency stop. Through the MCP server a model can engage the e-stop but never release it.
*   **MCP:** `mcp_server_node` is a standard MCP server (stdio or Streamable HTTP) with a tool
    whitelist and an audit log; `mcp_agent_node` is a host with its own LLM client
    ([comparison](docs/MCP_INTEGRATION.md)).
*   **Context:** sensor values are put into the prompt as JSON (`robot://state` for MCP clients).
*   **One request at a time:** nodes that call a model on a timer skip a turn while the previous
    request is still running, so a slow local model cannot pile up requests.

## 8. Hexapod
`projects/hexapod_master`: analytical inverse kinematics for 3-DOF legs, body kinematics,
tripod / wave / ripple gaits with interpolation, an IMU auto-leveler and heading control, behind
the same mux and e-stop ([operations guide](projects/hexapod_master/docs/OPERATIONS_GUIDE.md)).
The stack ends at a foot target per leg: the bridge to the 18 joint angles and on to the servos
or the Gazebo controller is not written yet.

## 9. Swarm & Mesh (concept)
`projects/swarm_net`: robots exchange state and vote on mission changes over a Meshtastic LoRa
mesh, without a central server. The messages are not authenticated yet: any node on the mesh can
forge a vote (see [Next Key Tasks](docs/NEXT_KEY_TASKS.md)).

## 10. Status Indication (USIS)
`status_indicator_node` shows the most important active state on one WS2812 LED or strip and
cycles in the others briefly: an error is red SOS, a low battery orange, AI processing magenta
breathing, all fine green. States, priorities and topics: [USIS](docs/STATUS_INDICATION_SYSTEM.md).

## 11. Testing
The Python nodes are tested without ROS 2 against an rclpy stub that reproduces Humble's
checks (message field types, parameter typing, lifecycle transitions, logger rules); the C++
nodes with gtest and a fake GPIO chip; the firmware with host tests and a build of every board.
Nothing in CI runs on real hardware ([testing](docs/TESTING.md)).
