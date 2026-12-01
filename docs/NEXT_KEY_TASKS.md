# XPI-Blocks: Next Key Tasks

This document outlines important tasks that require further attention or clarification before implementation.

## 1. VLM Integration for Scene Understanding (COMPLETED)

**Task:** Develop examples demonstrating how to use Vision-Language Models (VLM) for scene understanding and intelligent actuator control.

**Details:**
*   **Scene Analysis:**
    *   Implemented `VLMObserverNode` with trigger support.
    *   Integrated VLM context into `MCPAgentNode`.
*   **Actuator Control:**
    *   Implemented "tool calling" mechanism where LLM can invoke ROS2 services/actions to control actuators.
    *   Added `get_visual_update` tool to `MCPAgentNode`.

## 2. RC Mapper / Interpreter Node (COMPLETED)

**Task:** Create a ROS2 node that maps raw `sensor_msgs/Joy` input from RC receivers (SBUS, CRSF, PPM) into more semantic or device-specific commands.

**Details:**
*   Implemented `RCInterpreterNode` in `xpi_inputs`.
*   Supports channel mapping, expo, deadzone, and switch bindings.

## 3. Motion Control & Kinematics Library (PARTLY DONE)

**Task:** Provide a ROS2-integrated library for high-level robot motion control.

**Done:** `diff_drive_node` (Twist to wheel speeds, acceleration limit, timeout), `cmd_vel_mux_node`
(priorities, emergency stop), hexapod IK and gaits, encoder and stepper nodes in C++.

**Open:**
*   Omni-drive bases (diff-drive wheel odometry: `diff_drive_odometry_node`).
*   Inverse kinematics for simple manipulators outside the hexapod.

## 4. Hardware Verification

**Task:** None of the nodes has been checked on hardware by the test suite (mock mode only).
A bench checklist and a script that starts a block and reports topic rates are the next step,
first for Pi 5 GPIO (lgpio), the C++ real-time nodes, LD19, HX711, PCA9685 and the rover with its stop button.
The drivers written from datasheets alone need it most: VL53L5CX/L8CX, STCC4, BMV080 (Gravity),
BMI323 + BMM350, the MI48 thermal camera (CRC byte order), APA102/SK6812 strips and HT16K33.

## 5. New Hardware from the 2026 Survey

**Task:** mmWave radars, Feetech bus servos, a 64x8 dToF LiDAR, HUSKYLENS 2 and LG290P RTK.
The list and the reasons are in the [Device Roadmap](../ROADMAP.md#-high-priority-next-up).