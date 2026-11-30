# Gesture Control (MediaPipe)

This block enables you to control your robot using hand gestures captured by a camera. It uses Google's MediaPipe Hand Landmarker (Tasks API) for robust, real-time skeleton tracking (CPU-optimized).

![Hand Gestures](https://mediapipe.dev/images/mobile/hand_tracking_3d_android_gpu.gif)

## 🎯 Features
*   **3 Modes:**
    *   **Proportional:** Virtual Joystick. Hand position controls speed/turn. (Safe Deadman Switch logic).
    *   **Discrete:** Static gestures trigger fixed commands (Stop, Forward, Left...).
    *   **Joy Publisher:** Publishes raw hand coordinates and gesture flags to `sensor_msgs/Joy` for custom mapping.
*   **Recognized Gestures:** FIST, OPEN (Palm), POINTING (Index), THUMB_UP.
*   **Dynamic Gestures:** SWIPE_LEFT, SWIPE_RIGHT (Fast horizontal movement).

## 🚀 Setup

### 1. Requirements
*   **Camera:** USB Webcam or CSI Camera running a ROS2 node (e.g., `v4l2_camera`, `usb_cam`).
*   **Dependencies:** `mediapipe` 0.10.9 or newer (the project pins 0.10.18, the last release with Raspberry Pi wheels for Python 3.10). The node uses the Tasks API (`HandLandmarker`), so it also works with MediaPipe 0.10.30+, which removed the legacy `mp.solutions` API.
*   **Model:** `hand_landmarker.task` (7.8 MB). The Docker image has it at `/opt/xpi/models/hand_landmarker.task` (the default `model_path`). Elsewhere, download it and pass the path:
    ```bash
    mkdir -p ~/models
    curl -fL -o ~/models/hand_landmarker.task \
      https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
    ros2 run xpi_inputs gesture_control_node --ros-args -p model_path:=$HOME/models/hand_landmarker.task
    ```
    Without the model the node exits with this download command in the error.
*   **Image:** `rgb8` or `bgr8` (other encodings are logged and ignored).

### 2. Launch
```bash
# First, start your camera (if not already running)
ros2 run v4l2_camera v4l2_camera_node

# Start Gesture Control
ros2 launch xpi_inputs gesture.launch.py
```

### 3. Usage (Default: Proportional Mode)
1.  Show your hand to the camera.
2.  Make a **FIST** ✊ to activate control ("Deadman Switch").
3.  Move your fist **UP** (in the image) to drive Forward.
4.  Move **LEFT/RIGHT** to Turn.
5.  Open your hand ✋ to **STOP** immediately.

Velocity goes to `cmd_vel/gesture`, an input of [cmd_vel_mux](../../actuators/cmd_vel_mux/README.md) (the e-stop and priorities apply). When the hand leaves the frame the node publishes one stop and then nothing, so the mux falls back to lower-priority inputs.

## ⚙️ Configuration

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `mode` | `proportional` | `proportional`, `discrete`, or `joy`. |
| `image_topic` | `/image_raw` | Topic to subscribe to. |
| `activation_gesture` | `FIST` | Gesture required to move in proportional mode. |
| `scale_linear` | `0.5` | Max speed (m/s). |
| `scale_angular` | `1.0` | Max turn rate (rad/s). |
| `model_path` | `/opt/xpi/models/hand_landmarker.task` | MediaPipe hand landmark model (see Setup). |
| `min_detection_confidence` | `0.7` | Minimum score to detect a hand. |
| `min_tracking_confidence` | `0.5` | Minimum score to keep tracking it between frames. |

Topics: `~/detected_gesture` (String: gesture name or `NONE`), `~/joy` (joy mode), `cmd_vel/gesture` (proportional and discrete modes).

## 🛠 Joy Mode Mapping
In `joy` mode, the node publishes to `~/joy` (`/gesture_ctl/joy` with the launch file):
*   **Axis 0:** Hand X (-1.0 Left ... 1.0 Right)
*   **Axis 1:** Hand Y (-1.0 Bottom ... 1.0 Top)
*   **Button 0:** FIST detected
*   **Button 1:** OPEN detected
*   **Button 2:** POINTING detected
*   **Button 3:** THUMB_UP detected
*   **Button 4:** SWIPE_LEFT detected
*   **Button 5:** SWIPE_RIGHT detected

You can use this with `joy_mapper_node` (`input_topic:=/gesture_ctl/joy`) to map gestures to arbitrary robot actions (e.g., Thumb Up -> Turn on Lights).

## 💡 Troubleshooting & Best Practices

### 1. Lighting & Environment
*   **Light:** Ensure the hand is well-lit. MediaPipe struggles in darkness or strong backlighting (silhouettes).
*   **Background:** Avoid backgrounds that match your skin tone. A plain wall works best.

### 2. Performance (Latency)
*   If the video feed lags, reduce the camera resolution in your camera node (e.g., `v4l2_camera`).
*   **Recommended:** 640x480 or 320x240. MediaPipe resizes images internally to ~256x256, so 1080p input just wastes CPU cycles resizing.

### 3. Coordinate System (Virtual Joystick)
Think of the camera frame as a joystick grid:

```text
       Top (+1.0) -> Fast Forward
           ^
           |
Left (-1.0) --+-- Right (+1.0) -> Turn Right
           |
           v
    Bottom (-1.0) -> Backward
```

*   **Deadman Switch:** The robot ONLY moves while you hold the **Activation Gesture** (Default: **FIST**).
*   **Emergency Stop:** Open your hand (✋) to stop immediately.
