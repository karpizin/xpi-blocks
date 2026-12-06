# Hexapod Master Operations Guide

This document describes the architecture of the hexapod control system and instructions for running it.

## 🏗 Control Architecture (Node Hierarchy)

The system is built on a top-down principle:
1.  **Gait Node** (`cmd_vel_safe`, the output of `cmd_vel_mux_node`) -> Generates dynamic leg offsets (walking).
2.  **Auto-Leveler Node** (`/imu/data`) -> Generates body correction angles (leveling).
3.  **Body Node** (Hub) -> Aggregates data from Gait and Leveler, calculates final (X,Y,Z) coordinates for each of the 6 legs.
4.  **IK Bridge** -> Translates (X,Y,Z) for each leg into 3 servo angles (Coxa, Femur, Tibia).
    *Not written yet:* the body node publishes the foot targets on `/hexapod/<leg>/goal_point`
    (`leg_rf` ... `leg_lb`) and nothing consumes them.
5.  **Hardware Driver** -> Sends angles to physical servos or the simulator. *Not written yet*
    (servo channels on a PCA9685, `/hexapod_joint_controller/commands` in Gazebo).
6.  **Heading Controller** -> High-level pilot for turning to specific angles.
7.  **Circular Motion** -> High-level pilot for following circular paths.
8.  **Contact Bridge** -> (Simulation only) Translates physical ground contact in Gazebo into terrain adaptation feedback.

## 🚀 Running the System

### 1. Full Launch (Recommended)
Starts all math, logic, and high-level nodes with a single command:
```bash
ros2 launch projects/hexapod_master/scripts/hexapod_full.launch.py estop_gpio:=21   # stop button on GPIO 21, optional
```

### 2. Visualization (Rviz2)
```bash
ros2 launch projects/hexapod_master/scripts/view_hexapod.launch.py
```

### 3. Simulation (Gazebo)
Launches the robot in a custom **Hilly Terrain World** (`hexapod_terrain.world`) with simulated IMU
and contact sensors and its ros2_control joint controllers. Until the IK bridge exists the model
stands; joints can be set by hand ([simulation guide](../../../docs/SIMULATION_DESKTOP.md)).
```bash
ros2 launch projects/hexapod_master/scripts/gazebo.launch.py
```

## 🎮 Control (Topics)

### Walking (Velocity Control)
Velocity goes through `cmd_vel_mux_node` (started by `hexapod_full.launch.py`): publish on a mux
input, the gait node walks only on the mux output `cmd_vel_safe`. Inputs, highest priority
first: `cmd_vel/rc`, `cmd_vel/gamepad`, `cmd_vel/web`, `cmd_vel/ble`, `cmd_vel/agent`, then the
hexapod's own `cmd_vel/heading`, `cmd_vel/circle`, `cmd_vel/scenario`. The robot supports
**Omnidirectional movement** (walking sideways and backwards simultaneously) and **Rotation**.
```bash
# Move forward at 0.1 m/s (-r 10: commands must keep coming, see below)
ros2 topic pub -r 10 /cmd_vel/web geometry_msgs/msg/Twist "{linear: {x: 0.1}}"

# Walk sideways (Right)
ros2 topic pub -r 10 /cmd_vel/web geometry_msgs/msg/Twist "{linear: {y: -0.05}}"

# Rotate while moving
ros2 topic pub -r 10 /cmd_vel/web geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.2}}"
```
Without a moving command for `cmd_timeout` (0.5 s) the gait stops and all feet are lowered to
the neutral stance; it does not stand on three legs mid-step.

### 🛑 Emergency Stop
```bash
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"         # or the GPIO button
ros2 service call /cmd_vel_mux_node/release_estop std_srvs/srv/Trigger  # a person releases it
```
While the stop is active:
* the gait freezes and every foot moves down to the neutral stance at `settle_speed`
  (0.1 m/s) instead of hanging in the air mid-swing; velocity commands are ignored;
* the body node holds its current pose and the arm its joints: `/hexapod/body_pose` and
  `/hexapod/arm_target` are dropped (the auto-leveler and the demo scripts included).

After the release the feet move back to the gait's pose at the same speed before walking
resumes, so no leg jumps. The stop is latched: it stays on until it is released, also when the
button is let go. Both nodes read `/cmd_vel_mux_node/estop_active` (parameter `estop_topic`).

### Turning to a Specific Angle (Heading Control)
The robot can autonomously turn to a specific compass heading (Yaw) using IMU feedback. In simulation, the **Simulated IMU** provides this data automatically.
```bash
# Turn to 90 degrees (Left) - Target is in RADIANS
ros2 topic pub --once /hexapod/target_heading std_msgs/msg/Float32 "{data: 1.57}"

# Return to 0 (Facing forward)
ros2 topic pub --once /hexapod/target_heading std_msgs/msg/Float32 "{data: 0.0}"
```

### Circular Movement
The robot can follow a circular path by specifying a radius and speed.
```bash
# 1. Set the radius (e.g., 1 meter). Positive = Left turn, Negative = Right.
ros2 topic pub --once /hexapod/set_circle_radius std_msgs/msg/Float32 "{data: 1.0}"

# 2. Set the speed to start moving (e.g., 0.1 m/s)
ros2 topic pub --once /hexapod/set_circle_speed std_msgs/msg/Float32 "{data: 0.1}"

# 3. To stop, set speed to 0
ros2 topic pub --once /hexapod/set_circle_speed std_msgs/msg/Float32 "{data: 0.0}"
```

### Terrain Adaptation
The robot can adapt to uneven ground (hills, bricks). 
*   **Automatic (Simulation):** The `contact_bridge_node` detects ground contact in Gazebo and sends feedback.
*   **Manual (Test):** To manually test correction for a specific leg:
```bash
# Format: x=leg_index (0-5), z=offset in meters
# Lift Right Front (0) leg by 2cm to adapt to a bump
ros2 topic pub --once /hexapod/terrain_feedback geometry_msgs/msg/Point "{x: 0, z: 0.02}"
```

### Body Pose Control
Use the `/hexapod/body_pose` topic. If the **Auto-Leveler** node is active, it will use the IMU to automatically maintain a horizontal body pose even when standing on a hill in Gazebo.
```bash
# Squat (lower body by 5cm)
ros2 topic pub --once /hexapod/body_pose geometry_msgs/msg/Pose "{position: {z: -0.05}}"

# Tilt forward (Pitch) manually
ros2 topic pub --once /hexapod/body_pose geometry_msgs/msg/Pose "{orientation: {x: 0.0, y: 0.1, z: 0.0, w: 0.99}}"
```

## 🎭 Demos & Tricks
Ready-to-use scripts for rapid capability demonstration located in `scripts/demos/`:
1.  **Push-ups**: `bash scripts/demos/push_ups.sh`
2.  **Look around**: `bash scripts/demos/look_around.sh`
3.  **Body dance**: `bash scripts/demos/body_dance.sh`

## 🛠 Debugging
*   **Leg not moving:** Check if `ik_bridge` is running. It is the final link before the hardware.
*   **Jerky movements:** Adjust the `speed` parameter in `hexapod_body_kinematics_node.py` (interpolator).
*   **Robot "lagging":** Ensure publishing frequency in all topics is at least 30-50 Hz.