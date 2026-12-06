# AI Agent: Model Context Protocol (MCP) Host

The MCP Agent is the "brain" of the robot. It implements the **Model Context Protocol**, serving as a bridge between high-level reasoning (LLM) and low-level hardware (ROS2).

> Using Claude Desktop, Claude Code or another MCP client? Use the standard
> [**MCP Server**](../mcp_server/README.md) instead: the model stays in the client, the robot
> exposes whitelisted tools. This agent is for a robot with its own model (e.g. offline, Ollama).

Unlike simple command executors, the MCP Agent is **context-aware**: it continuously monitors sensor data (Resources) and includes this information in every request to the LLM.

## 🧠 Features
*   **Real-time Context:** Injects current temperature, CO2 levels, noise, and battery status into the system prompt.
*   **Tool Orchestration:** Allows the LLM to autonomously decide when to use actuators (e.g., "It's too stuffy here, I'll turn on the fan").
*   **Any LLM backend:** `llm_client_type` = `gemini` (default; also Gemma 4 via `gemma-4-26b-a4b-it`), `ollama` (local Qwen 3.5, Gemma 4), `llamacpp`, `openai`, `qwen`, `openrouter`; `llm_model`, `api_key`, `llm_base_url`, `llm_think`. See [docs/LOCAL_LLM.md](../../../docs/LOCAL_LLM.md).

---

## 🛰️ Resources (Input Context)
The agent automatically subscribes to the following topics to build its understanding of the environment:

| Resource | Parameter | Default topic | Description |
| :--- | :--- | :--- | :--- |
| `co2_ppm` | `co2_topic` | `/scd4x/co2` | CO2 (ppm), `scd4x.launch.py`. |
| `noise_db` | `noise_topic` | `/audio_level_node/db` | Noise level (dB), `audio_level_node`. |
| `temp_c` | `temperature_topic` | `/aht20/temperature` | Temperature (°C), `aht20.launch.py`. |
| `hum_pct` | `humidity_topic` | `/aht20/humidity` | Relative humidity in % (the message carries 0-1). |
| `light_lux` | `light_topic` | `/bh1750/illuminance` | Light (lux), `bh1750.launch.py`. |
| `uv_risk` | `uv_topic` | `/veml6070/uv_index_level` | UV level, `veml6070.launch.py`. |
| `battery` | `battery_topic` | `/ina219/battery_state` | Voltage and current, `ina219.launch.py`. |
| `eco2_sgp30_ppm`, `tvoc_sgp30_ppb` | `eco2_topic`, `tvoc_topic` | `/sgp30_node/eco2`, `/sgp30_node/tvoc` | SGP30, `sgp30_node`. |
| `temp_c_precise`, `hum_pct_precise` | `temperature_precise_topic`, `humidity_precise_topic` | `/htu21d_node/temperature`, `/htu21d_node/humidity` | HTU21D, `htu21d_node`. |
| `scene` | `scene_topic` | `/vlm/scene_description` | Last VLM description. |

The defaults are where the repository's nodes publish when started with their launch files (which
name the node `aht20`, `scd4x`, ...) or with `ros2 run` (node name `<sensor>_node`). A sensor
started under another name: set its parameter. `''` turns a resource off. A resource with no
messages yet is simply absent from the context the model sees.

---

## 🛠️ Tools (Actuator Control)
The LLM can invoke these functions based on the user's request or the current context:

### 1. `control_relay`
Turns a physical relay ON or OFF. 
*   **Use case:** Controlling fans, lights, or pumps.
*   **Arguments:** `relay_id` (0-15), `state` (true/false).
*   Relay `0` is `/relay_node/cmd`, relay `N` is `/relay_node_N/cmd`.

### 2. `get_visual_update`
Asks the VLM observer to describe the camera image (`vlm_trigger_topic`, default `/vlm_observer_node/trigger`).
*   **Arguments:** `custom_prompt` (string, optional).

### 3. `set_led_effect`
Changes the animation of the WS2812B RGB LED strip (`led_effect_topic`, default
`/ws2812_strip_driver/set_effect` as started by `ws2812.launch.py`).
*   **Arguments:** `effect` (effect name, e.g. `rainbow_cycle`, `fire`, `breathe`; see the
    [effects list](../../actuators/leds/ws2812_effects/README.md)).

### 4. `set_analog_voltage`
Sets the MCP4725 DAC output (`dac_topic`, default `/mcp4725_node/cmd_voltage`).
*   **Arguments:** `voltage` (number, 0 to `max_dac_voltage`, default 3.3 V).

**Every argument is validated in code** before anything is published: integers must be whole
numbers in range (`3`, `3.0` and `"3"` are accepted), booleans must be `true`/`false`, numbers
finite and in range. A rejected call does nothing; the reason goes to `~/response`. Commands are
handled one at a time, in arrival order.

### 5. `move_robot`
Drives the robot for a limited time, **through `cmd_vel_mux`** like every other source: the
agent publishes `geometry_msgs/Twist` on `cmd_vel/agent`, the mux input `agent` (priority 50).
Higher-priority sources (RC, gamepad, web joystick) override it, and the emergency stop stops it.
*   **Arguments:** `speed` (-1.0..1.0; `0` stops), `turn` (-1.0 right .. 1.0 left, default `0`),
    `duration` (seconds, default `1.0`).
*   **Limits are enforced in code**, whatever the model asks for: speed is clamped to
    `max_move_speed`, turn to -1..1, duration to `0..max_move_duration`; non-finite numbers are
    rejected and the robot is stopped. A new `move_robot` call replaces the one in progress.
*   `speed` 1.0 = `max_linear_speed` m/s, `turn` 1.0 = `max_angular_speed` rad/s.
*   The agent re-publishes the command at `move_keepalive_hz` for the whole move and sends a
    zero Twist at the end; the mux input times out if commands stop arriving.
*   **Emergency stop:** the agent follows `/cmd_vel_mux_node/estop_active`. While it is active,
    `move_robot` and `control_relay` ON are refused (OFF still works), a move in progress is
    stopped, and the state is part of the model's context.
*   If nothing subscribes to `cmd_vel/agent` (no mux running), the agent does not move and says so.

**Motion parameters:**
*   `motion_output` (default: `twist`): `twist` = through the mux as above. `motors` = the former
    behaviour, speed straight to `motor_a_topic` / `motor_b_topic` (turn mixed in); **the mux and
    its emergency stop do not stop it**, the node warns at start.
*   `cmd_vel_topic` (default: `cmd_vel/agent`), `estop_topic` (default: `/cmd_vel_mux_node/estop_active`)
*   `max_linear_speed` (default: `0.2` m/s), `max_angular_speed` (default: `1.0` rad/s)
*   `max_move_speed` (default: `0.5`), `max_move_duration` (default: `5.0` s), `move_keepalive_hz` (default: `10.0`)
*   `motor_a_topic` / `motor_b_topic` (only with `motors`; default: `/motor_driver/motor_a/cmd_vel`, `/motor_driver/motor_b/cmd_vel`).

A complete rover with the mux, the e-stop button and diff_drive: `ros2 launch xpi_projects rover_tb6612.launch.py`,
then start the agent next to it.

---

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `command_topic` | string | `~/command` | Natural-language commands in (`std_msgs/String`). |
| `response_topic` | string | `~/response` | The agent's answers out. |

## 🚀 Usage

### 1. Launch the Agent
```bash
ros2 run xpi_llm mcp_agent_node --ros-args -p api_key:="YOUR_GEMINI_API_KEY"
```

### 2. Send Natural Language Commands
```bash
# General query (Agent will use CO2 resource to answer)
ros2 topic pub --once /mcp_agent_node/command std_msgs/String "data: 'How is the air quality here?'"

# Complex command involving tools
ros2 topic pub --once /mcp_agent_node/command std_msgs/String "data: 'If it is too loud, turn the LED strip to police and switch on the red light (relay 0)'"
```

---

## 📝 Example Interaction
**User:** "Is it comfortable in the room?"

**Agent Logic:**
1. Sees `temp: 28.5`, `hum: 65%`, `co2: 1200`.
2. Decides that it's too hot and stuffy.
3. Calls `control_relay(relay_id=1, state=true)` to start ventilation.
4. **Response:** "It's a bit stuffy (CO2 is 1200ppm). I've started the ventilation for you."
