# XPI-Blocks: MCP Roadmap

What the MCP integration does today and what is planned. How it works: [MCP Integration](MCP_INTEGRATION.md).

## ✅ Done
*   **Standard MCP server** (`mcp_server_node`): stdio and Streamable HTTP, a tool whitelist,
    `robot://state`, an audit log, a rate limit, a bearer token off the loopback.
*   **Agent with its own model** (`mcp_agent_node`): Gemini, Ollama, llama.cpp, OpenAI-compatible
    servers, DashScope and OpenRouter through one client.
*   **Sensing:** environment values (CO2, temperature, humidity, light, UV, noise, eCO2/TVOC) in
    the agent's context; the server's state includes `/diagnostics`, so the model knows when a
    sensor is stale or failing.
*   **Vision:** `look(question)` / `get_visual_update` through the VLM observer.
*   **Actions:** drive through `cmd_vel_mux` with speed and duration limits, relays from an allowed
    list, WS2812 effects, speech (Piper, server only), the MCP4725 DAC.
*   **Safety:** every argument checked in code, the e-stop followed by every tool and engaged (never
    released) by the model.

## 🚧 Next
*   **Position and navigation in the state:** GPS / RTK fix, UWB or BLE position, odometry, the
    nearest obstacle (range sensors, LiDAR), so the model can reason about where the robot is.
*   **IMU in the state:** tilt and heading (BNO055, BMI323 + BMM350, MPU6050).
*   **Battery in the state:** INA219, MAX17048 and the power bank ICs, with a low-battery flag.
*   **Sound events:** the YAMNet classifier's latest event as a state field.
*   **Robot face:** a `set_expression` tool for `expression_engine_node`.
*   **Server tools for the hexapod:** body pose and gait mode, behind the same e-stop.

## 💡 Later
*   **Swarm context:** the state of other robots from the Meshtastic mesh, once swarm messages are
    authenticated (see [Next Key Tasks](NEXT_KEY_TASKS.md)).
*   **Monitoring loops:** periodic checks without a user ("sentry mode"), with a cap on how
    often the model may act.
*   **Fully local:** an MCP client with a local model on the Pi 5 itself, so no data leaves the
    robot; today a local model works through `mcp_agent_node` (Ollama, llama.cpp).
