# Meshtastic LoRa Mesh Bridge & Swarm Controller

Robots talk to each other over a [Meshtastic](https://meshtastic.org) LoRa mesh: kilometres of
range, no Wi-Fi, no server. `meshtastic_bridge` connects a Meshtastic radio to ROS: it shares
the robot's GPS position, passes commands and JSON between ROS and the mesh, and runs simple
majority votes between the robots. `swarm_controller_node` keeps robots apart: when a neighbour
comes closer than `safe_distance`, it backs away through `cmd_vel_mux`.

The design of the swarm (roles, consensus, power) is in [SwarmNet](../../../projects/swarm_net/README.md).

> **Security:** mesh messages are not authenticated. Any radio on the same channel and key can
> send a position, a command or a vote. Use a private channel with its own key, and do not let
> mesh commands move a robot where that matters (see [Next Key Tasks](../../../docs/NEXT_KEY_TASKS.md)).

## 📦 Hardware
*   A Meshtastic device (Heltec LoRa 32, LilyGO T-Beam, RAK WisBlock, ...) on USB, or on the
    network with `interface:=tcp`.
*   A GPS on the robot (`sensor_msgs/NavSatFix` on `/gps/fix`, e.g. the GPS or RTK GPS block) for
    positions and the swarm controller.
*   LoRa airtime is scarce (1 % duty cycle in the EU): positions go out at most every
    `telemetry_period` seconds.

## 🚀 Usage
```bash
ros2 launch xpi_comms meshtastic_swarm.launch.py    # edit the port and node_name in the launch file
ros2 topic echo /meshtastic_bridge/neighbors

# Propose a vote to the swarm; the result arrives on ~/consensus_reached when a majority agrees
ros2 topic pub --once /meshtastic_bridge/propose_decision std_msgs/msg/String \
  "{data: '{\"topic\": \"mode\", \"value\": \"SEARCH\"}'}"
```
The swarm controller publishes on the `cmd_vel_mux` input `cmd_vel/swarm` (priority 40), so the
emergency stop and the person's inputs win.

## ⚙️ Parameters

`meshtastic_bridge`:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `interface` | string | `serial` | `serial` (USB) or `tcp` (a device on the network). |
| `address` | string | `/dev/ttyUSB0` | Serial port, or host name / IP for `tcp`. |
| `node_name` | string | `robot_01` | This robot's ID in positions and votes. |
| `telemetry_period` | float | `30.0` | Seconds between position broadcasts. |
| `neighbor_timeout` | float | `600.0` | Robots heard within this many seconds count for the quorum of a vote. |

`swarm_controller_node`:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `safe_distance` | float | `5.0` | Metres; a neighbour closer than this makes the robot back away. |
| `gps_topic` | string | `/gps/fix` | Own position (`sensor_msgs/NavSatFix`). |
| `neighbors_topic` | string | `/meshtastic_bridge/neighbors` | Neighbour positions from the bridge. |

## 📡 Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/gps/fix` | `sensor_msgs/NavSatFix` | In (bridge) | Own position, sent to the mesh. |
| `~/outbound_broadcast` | `std_msgs/String` | In (bridge) | JSON sent to every robot. |
| `~/propose_decision` | `std_msgs/String` | In (bridge) | `{"topic": ..., "value": ...}`: start a vote. |
| `~/neighbors` | `std_msgs/String` | Out (bridge) | `{"node_id", "data"}` for each position or telemetry heard. |
| `~/inbound_commands` | `std_msgs/String` | Out (bridge) | `{"from", "cmd"}` for each command heard. |
| `~/consensus_reached` | `std_msgs/String` | Out (bridge) | `{"topic", "value"}` when a vote has a majority. |
| `cmd_vel/swarm` | `geometry_msgs/Twist` | Out (controller) | Backing away from a neighbour that is too close. |
