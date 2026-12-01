# MCP Server: the robot as a tool for any AI client, with safety rules

`mcp_server_node` is a standard [Model Context Protocol](https://modelcontextprotocol.io)
server. Any MCP client — Claude Desktop, Claude Code, IDE agents, your own agent built on an
MCP SDK — connects to it and gets the robot's tools: read its state, look through the camera,
drive, switch relays, set LEDs, speak.

General-purpose ROS bridges (e.g. ros-mcp-server) give a model any topic, service or action;
access control is left to you. This server gives it **only what you list, with the limits
enforced in code**, on top of the robot's existing safety layer:

| Rule | How |
| :--- | :--- |
| **Tool whitelist** | Only the tools in `tools` exist for the client (default: read-only `get_robot_state`, `look`). There is no generic "publish to a topic" tool. |
| **Always able to stop** | `stop` and `emergency_stop` are always offered and never rate-limited. |
| **Nobody but a person releases the e-stop** | There is no release tool. While the e-stop is active nothing moves, no relay is switched on and the DAC stays at 0 V. |
| **Motion through the mux** | `move` publishes on the `cmd_vel_mux` input `cmd_vel/agent` (priority 50): the e-stop latch, the RC transmitter, gamepad and web joystick all win over the model. |
| **Fail closed** | With `require_mux` (default) the robot does not move unless `cmd_vel_mux_node` is running and has reported the e-stop state. |
| **Bounded motion** | Speed, turn rate and duration are clamped; every move ends by itself; a new move replaces the current one; the e-stop cancels it. |
| **Relays by ID** | Only the IDs in `allowed_relays`; publishers exist for no other relay. |
| **Rate limit** | `max_calls_per_minute` actuating calls. |
| **Audit** | Every call — also the refused ones and those rejected by the schema — is logged and published as JSON on `~/audit`. |
| **Network** | stdio by default (no port). Over HTTP it binds to `127.0.0.1` unless you choose otherwise, and off the loopback a bearer token is mandatory. |

The client's own approval UI still applies on top: the tools carry MCP annotations
(read-only / destructive), so a client can ask before `move` but not before `get_robot_state`.

## 🧰 Tools

| Tool | Default | What it does |
| :--- | :--- | :--- |
| `get_robot_state` | on | JSON: e-stop state, drive input in control, sensors, last scene, limits, tools. Also the resource `robot://state`. |
| `look(question)` | on | Triggers the VLM observer and returns its answer (waits up to `look_timeout`). |
| `move(linear, angular, duration)` | off | m/s, rad/s, s; clamped, then stops. |
| `set_relay(relay_id, on)` | off | Relay `0` is `/relay_node/cmd`, relay `N` is `/relay_node_N/cmd`; only `allowed_relays`. |
| `set_led_effect(effect)` | off | WS2812 effect name (`led_effect_topic`). |
| `say(text)` | off | Piper TTS (`say_topic`), up to 300 characters. |
| `set_analog_voltage(voltage)` | off | MCP4725 DAC, 0 to `max_dac_voltage`. |
| `stop()` | always | Ends the current move. |
| `emergency_stop(reason)` | always | Engages the `cmd_vel_mux` e-stop latch (`/estop`). |

## 🚀 Usage

The server needs `cmd_vel_mux_node` for motion (e.g. `xpi_projects/rover_tb6612.launch.py`)
and, for `look`, `vlm_observer_node`.

### Claude Desktop / Claude Code on the robot's network (stdio over ssh)
The client starts the server; nothing listens on a port. In the client's MCP configuration
(`claude_desktop_config.json`, or `claude mcp add`):
```json
{
  "mcpServers": {
    "robot": {
      "command": "ssh",
      "args": ["pi@robot.local",
               "bash -lc 'source /opt/ros/humble/setup.bash && source ~/xpi_ws/install/setup.bash && exec ros2 run xpi_llm mcp_server_node --ros-args -p tools:=\"[get_robot_state, look, move, say]\"'"]
    }
  }
}
```
With the Docker image, replace the remote command with
`docker exec -i -u xpi xpi-blocks-container /entrypoint.sh ros2 run xpi_llm mcp_server_node --ros-args -p tools:="[get_robot_state, look, move, say]"`.

The ROS environment has to be sourced: MCP clients start servers with a minimal environment.

### Over the network (Streamable HTTP)
```bash
export XPI_MCP_TOKEN=$(openssl rand -hex 24)
ros2 launch xpi_llm mcp_server.launch.py host:=0.0.0.0 tools:="[get_robot_state, look, move]"
```
The client connects to `http://robot.local:8765/mcp` with the header
`Authorization: Bearer <token>`. Without a token of 16+ characters the node refuses to serve
anywhere but `127.0.0.1`. The token travels in clear text over plain HTTP: on an untrusted
network put the server behind a TLS reverse proxy or an SSH/WireGuard tunnel.

## 📡 Interface

### Publishers
*   `cmd_vel/agent` (`geometry_msgs/Twist`, parameter `cmd_vel_topic`): `move`, `stop`.
*   `/estop` (`std_msgs/Bool`, parameter `estop_command_topic`): `emergency_stop`.
*   `~/audit` (`std_msgs/String`): one JSON line per tool call: `time`, `tool`, `args`, `ok`, `result`.
*   The relay, LED, speech, DAC and VLM-trigger topics of the enabled tools.

### Subscribers
*   `/cmd_vel_mux_node/estop_active` (`std_msgs/Bool`, latched, parameter `estop_topic`) and
    `/cmd_vel_mux_node/active_input` (`std_msgs/String`, parameter `active_input_topic`).
*   The sensor, battery and scene topics, as in [mcp_agent](../mcp_agent/README.md) (same
    parameters and defaults: `co2_topic`, `temperature_topic`, ..., `battery_topic`,
    `scene_topic`; `''` turns one off).
*   The health reports of the sensor nodes on `/diagnostics` (`diagnostic_msgs/DiagnosticArray`,
    parameter `diagnostics_topic`) ([guide](../../../docs/SENSOR_DIAGNOSTICS.md)). `get_robot_state`
    has `sensor_health`: the number of nodes that are OK and, by name, those that warn, fail or
    stopped reporting for `diagnostics_stale` seconds.

### Parameters
*   `tools` (string[], default: `[get_robot_state, look]`): Tools offered to the client. `stop` and `emergency_stop` are always added. An unknown name stops the node.
*   `transport` (string, default: `stdio`): `stdio` or `http`.
*   `host` (string, default: `127.0.0.1`): HTTP address to bind.
*   `port` (int, default: `8765`): HTTP port; the endpoint is `/mcp`.
*   `auth_token` (string, default: `''`): Bearer token for HTTP; `''` = the `XPI_MCP_TOKEN` environment variable. Required (16+ characters) off the loopback.
*   `allowed_hosts` (string[], default: `['']`): Off the loopback, the `Host` headers accepted (DNS-rebinding protection); empty = any.
*   `cmd_vel_topic` (string, default: `cmd_vel/agent`): The `cmd_vel_mux` input for `move`.
*   `diagnostics_topic` (string, default: `/diagnostics`): Sensor health for `sensor_health`; `''` = off.
*   `diagnostics_stale` (float, default: `5.0`): s without a report before a node counts as gone.
*   `max_linear_speed` (float, default: `0.2`): m/s.
*   `max_angular_speed` (float, default: `1.0`): rad/s.
*   `max_move_duration` (float, default: `3.0`): Seconds per `move` call.
*   `move_keepalive_hz` (float, default: `10.0`): How often a move re-publishes its command (the mux input times out without it).
*   `require_mux` (bool, default: `true`): Refuse `move` unless `cmd_vel_mux_node` has reported the e-stop state.
*   `estop_topic` (string, default: `/cmd_vel_mux_node/estop_active`): E-stop state.
*   `estop_command_topic` (string, default: `/estop`): Where `emergency_stop` engages the latch.
*   `active_input_topic` (string, default: `/cmd_vel_mux_node/active_input`): Shown in the state.
*   `allowed_relays` (int[], default: `[-1]`): Relay IDs (0–15) the client may switch; `[-1]` = none.
*   `led_effect_topic` (string, default: `/ws2812_strip_driver/set_effect`): `set_led_effect`.
*   `say_topic` (string, default: `/piper_tts/say`): `say` (`piper.launch.py` names the node `piper_tts`).
*   `dac_topic` (string, default: `/mcp4725_node/cmd_voltage`): `set_analog_voltage`.
*   `max_dac_voltage` (float, default: `3.3`): Upper bound for `set_analog_voltage`.
*   `vlm_trigger_topic` (string, default: `/vlm_observer_node/trigger`): `look` triggers the VLM here.
*   `scene_topic` (string, default: `/vlm/scene_description`): `look` waits for the answer here.
*   `look_timeout` (float, default: `20.0`): Seconds `look` waits.
*   `max_calls_per_minute` (int, default: `30`): Actuating tool calls per minute; `0` = no limit. `stop` and `emergency_stop` are never limited.

## 🆚 mcp_server vs mcp_agent
[`mcp_agent_node`](../mcp_agent/README.md) has an LLM inside the robot: it takes a text
command on a topic and calls a model (Gemini, Ollama...) itself. `mcp_server_node` has no
model: the intelligence is in the client (Claude, an IDE agent, a local agent), which talks
the standard protocol. Use the server when an MCP client is available; the agent for a
robot that has to decide on its own, e.g. offline with a local model.

## ⚠️ Notes
*   ROS 2 itself has no authentication: the safety rules hold for MCP clients, not for
    someone who can `ros2 topic pub` on the robot's network. Keep `ROS_LOCALHOST_ONLY=1`
    (the Docker default) unless the network is trusted.
*   The limits protect against a confused model, not against a malicious operator of the
    client: whoever has the token (or ssh access) gets the whitelisted tools.
