# MQTT Gateway: Advanced IoT Integration

This block provides a smart gateway between **ROS2** and an **MQTT Broker**. It automatically packages multiple ROS topics into JSON messages and listens for remote MQTT commands.

Two nodes share the same connection settings (authentication, TLS, reconnects):
*   `mqtt_gateway_node` — several ROS topics to MQTT as JSON, commands from `<mqtt_prefix>cmd` to `~/mqtt_rx`.
*   `mqtt_bridge_node` — one pair: ROS `~/tx` → MQTT `mqtt_topic_pub`, MQTT `mqtt_topic_sub` → ROS `~/rx`
    (`ros2 launch xpi_comms mqtt_bridge.launch.py`).

## 📌 Features
*   **Multi-topic Forwarding:** Map a list of ROS topics to MQTT via YAML config.
*   **JSON Packaging:** Data is sent as structured JSON including timestamps.
*   **Custom Prefixing:** Organize your MQTT namespace (e.g. `robot/sensors/...`).
*   **Bidirectional:** Command the robot from MQTT via the `~/cmd` topic.

## 🚀 Quick Start

1.  **Configure your topics:**
    Edit `src/xpi_comms/config/mqtt_gateway_params.yaml` to include the topics you want to monitor.

2.  **Launch the Gateway:**
    ```bash
    ros2 run xpi_comms mqtt_gateway_node --ros-args --params-file src/xpi_comms/config/mqtt_gateway_params.yaml
    ```

## 🔒 Broker on another machine: TLS and the password

The password is **never a ROS parameter** (anyone on the robot can read parameters with
`ros2 param get`). It comes from a file or an environment variable, and a password is not sent
in clear text to a broker on another machine: without `tls: true` the node refuses to start.

```bash
# on the robot: the password in a file only you can read
mkdir -p ~/.config/xpi && printf '%s' 'the-password' > ~/.config/xpi/mqtt_password
chmod 600 ~/.config/xpi/mqtt_password
ros2 run xpi_comms mqtt_gateway_node --ros-args --params-file src/xpi_comms/config/mqtt_gateway_params.yaml \
  -p broker_address:=mqtt.example.com -p broker_port:=8883 -p tls:=true \
  -p username:=robot -p password_file:=~/.config/xpi/mqtt_password
```
Or pass it in the environment: `XPI_MQTT_PASSWORD=...` (in Docker: `env_file:` in
`docker-compose.yml`, not `environment:` in a committed file). A file wins over the variable.

The broker's certificate and host name are checked against the system CAs, or `ca_file` for
your own CA (e.g. a Mosquitto with a self-signed CA). `cert_file` / `key_file` add a client
certificate for brokers that authenticate devices that way (AWS IoT, HiveMQ, Mosquitto
`require_certificate`).

## ⚙️ ROS2 Parameters

Both nodes:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `broker_address` | string | `localhost` | MQTT broker host name or IP. |
| `broker_port` | int | `1883` | `8883` is the usual port for MQTT over TLS. |
| `client_id` | string | `xpi_robot` (gateway), `''` (bridge, random) | MQTT client ID. |
| `username` | string | `''` | MQTT user. |
| `password_env` | string | `XPI_MQTT_PASSWORD` | Environment variable with the password. |
| `password_file` | string | `''` | File with the password (wins over the variable); should be `chmod 600`. |
| `tls` | bool | `false` | Encrypt the connection and verify the broker. |
| `ca_file` | string | `''` | CA certificate for the broker; `''` = the system CAs. |
| `cert_file` | string | `''` | Client certificate (with `key_file`). |
| `key_file` | string | `''` | Client private key. |
| `tls_insecure` | bool | `false` | Do not check the broker certificate's host name (test brokers only). |
| `allow_insecure_password` | bool | `false` | Send the password without TLS to another machine (trusted network only). |

`mqtt_gateway_node`:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `topics_to_mqtt` | list | `[]` | List of ROS topics to push to MQTT (`std_msgs/String`). |
| `mqtt_prefix` | string | `xpi_robot/` | Prefix added to all MQTT topics. |

`mqtt_bridge_node`:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `mqtt_topic_sub` | string | `robot/rx` | MQTT topic forwarded to ROS `~/rx`. |
| `mqtt_topic_pub` | string | `robot/tx` | MQTT topic that ROS `~/tx` is published to. |

## 📐 Example MQTT Output
Topic: `xpi_robot/scd4x/co2`
```json
{
  "source": "ros2",
  "topic": "/scd4x/co2",
  "value": 450,
  "timestamp": 1703345120.5
}
```