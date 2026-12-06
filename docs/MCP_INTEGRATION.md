# XPI-Blocks: Model Context Protocol (MCP) Integration

How an LLM reads the robot's sensors and acts on its hardware through the
[Model Context Protocol](https://modelcontextprotocol.io), and what keeps it safe.

## 🛰️ Two ways to connect a model

| | [`mcp_server_node`](../blocks/llm/mcp_server/README.md) | [`mcp_agent_node`](../blocks/llm/mcp_agent/README.md) |
| :--- | :--- | :--- |
| Role in MCP | **Server** (the standard protocol, stdio or Streamable HTTP) | Host with its own LLM client |
| Where the model runs | In the client: Claude Desktop / Code, IDE agents, any MCP SDK | Called by the node (Gemini, Ollama, llama.cpp, ...) |
| How you talk to it | In the client's chat | `~/command` topic in, `~/response` out |
| Tools | Whitelist (`tools`); `stop` and `emergency_stop` always | Fixed set |
| Safety | Limits in code, motion via `cmd_vel_mux`, e-stop engage-only, rate limit, audit log (`~/audit`), token on HTTP | Limits in code, motion via `cmd_vel_mux`, refuses while the e-stop is active |

Use the server when a person works with the robot from an MCP client; use the agent for a robot
that takes commands from other ROS nodes (a voice pipeline, a Telegram bot) without a client.

## 📖 Resources (what the model sees)

*   **Server:** the resource `robot://state` and the tool `get_robot_state` return one JSON
    document: e-stop state, which drive input is in control, the latest sensor values, the last
    scene description, the limits and the enabled tools. Sensor health comes from `/diagnostics`.
*   **Agent:** the latest values of the topics in its parameters (CO2, noise, temperature,
    humidity, light, UV, eCO2/TVOC, precise temperature and humidity) are put into every request
    as JSON.

## 🔧 Tools (what the model can do)

| Server tool | Agent tool | Does |
| :--- | :--- | :--- |
| `get_robot_state` | (in every request) | Read the state |
| `look(question)` | `get_visual_update` | Ask the VLM observer about the camera image |
| `move(linear, angular, duration)` | `move_robot` | Drive through the `cmd_vel_mux` input `cmd_vel/agent`, clamped, then stop (the agent's legacy `motion_output:=motors` bypasses the mux and the e-stop: do not use it on a robot that moves) |
| `set_relay(relay_id, on)` | `control_relay` | Switch an allowed relay |
| `set_led_effect(effect)` | `set_led_effect` | WS2812 effect |
| `say(text)` | | Piper TTS |
| `set_analog_voltage(voltage)` | `set_analog_voltage` | MCP4725 DAC |
| `stop()`, `emergency_stop(reason)` | | Stop; engage the mux's latched e-stop |

Arguments are checked in code (`xpi_llm/tool_args.py`) before anything reaches a topic: a model
cannot exceed a speed limit, switch a relay that is not listed or release the emergency stop,
whatever it writes.

## 🧭 Prompts
The robot's capabilities are described by the tool schemas; mission prompts ("patrol the
room and report anything unusual") belong to the client or the agent's caller.

## 📈 What comes next
See the [MCP roadmap](MCP_ROADMAP.md).
