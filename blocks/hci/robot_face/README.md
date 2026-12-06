# Robot Face: Multi-Display Facial Expressions

This block provides a versatile system for rendering robot facial expressions (primarily "eyes"). It supports 20+ emotional states and scales from 16x16 LED matrices to high-resolution LCDs.

## 🎭 Features
*   **Procedural Rendering:** Eyes are drawn using geometry, allowing smooth transitions and infinite scaling.
*   **20+ Emotions:** Defined via compact parameter vectors (eye shape, lid tilt, pupil size, brows, mouth).
*   **Animation Support:** Smooth interpolation between states (e.g., Neutral -> Happy -> Blink).
*   **Display Pipeline:**
    *   **High-Res Render:** The engine publishes anti-aliased RGB face frames as `sensor_msgs/Image`.
    *   **LED Matrix Adapter:** The package includes a generic adapter that resizes the face image for 16x16 or 8x8 displays.
    *   **Other Displays:** OLED, TFT, or HDMI outputs can consume the published image stream directly or through a dedicated adapter node.

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `transition_speed` | float | `0.15` | `expression_engine_node`: how fast the face moves to a new expression (0..1 per frame). |
| `width` | int | `16` | `led_matrix_face_node`: matrix width in LEDs. |
| `height` | int | `16` | `led_matrix_face_node`: matrix height in LEDs. |
| `source_image_topic` | string | `/robot_face/eyes_image` | `led_matrix_face_node`: image of the face to scale onto the matrix. |

## 🚀 Usage

### 1. Launch the Engine and a Simulator
```bash
ros2 launch xpi_hci robot_face.launch.py
```

### 2. Trigger an Emotion
```bash
ros2 topic pub /robot_face/set_expression std_msgs/msg/String "{data: 'ANGRY'}" -1
```

### 3. Consume the Rendered Output
*   High-resolution face frames are published on `/robot_face/eyes_image`
*   The LED matrix adapter publishes resized grayscale values on `/robot_face_matrix/matrix_raw`

### 4. Show the Face on a WS2812 Matrix
A 16×16 WS2812B panel shows the face in color, straight from `/robot_face/eyes_image` (the
[strip driver](../../actuators/leds/README.md#-matrix-mode) scales it):
```bash
ros2 launch xpi_actuators ws2812.launch.py strip_type:=ws2812_spi \
    matrix_width:=16 matrix_height:=16 frame_topic:=/robot_face/eyes_image max_current_ma:=2000
```

## ⚙️ Supported Emotions (Excerpt)
`NEUTRAL`, `HAPPY`, `ANGRY`, `SAD`, `THINKING`, `SURPRISED`, `SLEEPY`, `WINK`, `EVIL`, `CURIOUS`, `CONFUSED`, and more.

## 🛠 Tech Stack
*   **Backend:** Python `Pillow` (PIL) for drawing.
*   **Interpolation:** `numpy` for smooth frame transitions.
*   **Standard:** Publishes `sensor_msgs/Image`.
