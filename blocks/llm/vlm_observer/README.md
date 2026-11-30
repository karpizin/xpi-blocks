# VLM Observer

This block integrates a **Vision-Language Model (VLM)** to give your robot "sight" and "understanding". It periodically captures an image from the robot's camera, sends it to an AI model (Gemini, GPT-4o, or local Llava), and publishes a semantic description of the scene.

## 🧠 Use Cases
*   **Scene Description:** "I see a living room with a sofa and a cat on the floor."
*   **Object Detection:** "List all tools visible on the table."
*   **Hazard Detection:** "Is there any water spilled on the floor?"
*   **Contextual Logic:** "Is the door open or closed?"

## ⚡ Prerequisites
1.  **Camera Block:** You must have a working camera publishing to `/camera/image_raw`. (See `blocks/sensors/camera`).
2.  **API Key:**
    *   **Google Gemini:** Get a free key from [Google AI Studio](https://aistudio.google.com/).
    *   **OpenRouter:** For access to GPT-4o/Claude/etc.
    *   **Ollama:** For local processing (requires powerful hardware/Jetson/NPU, might be slow on RPi CPU).

## 🚀 Usage

### 1. Export API Key
For security, use environment variables.
```bash
export GEMINI_API_KEY="your_key_here"
# or
export OPENROUTER_API_KEY="your_key_here"
```

### 2. Start a Camera (if not running)
Any node publishing `sensor_msgs/Image`, e.g. `v4l2_camera` (see [Camera](../../sensors/camera/README.md)):
```bash
ros2 launch xpi_sensors camera.launch.py    # v4l2_camera on /dev/video0 -> /camera/image_raw
```

### 3. Start the VLM Observer
```bash
ros2 launch xpi_llm vlm_observer.launch.py provider:=gemini interval:=10.0
```

### 4. View Results
```bash
ros2 topic echo /vlm/scene_description
# ask a question about the current frame (answered at once)
ros2 topic pub --once /vlm_observer_node/trigger std_msgs/msg/String "{data: 'Is the door open?'}"
```

## ⚙️ Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `image_topic` | `/camera/image_raw` | The ROS topic to listen to. |
| `analysis_interval` | `60.0` | How often (seconds) to send an image to the AI. |
| `provider` | `gemini` | `gemini`, `ollama`, `llamacpp`, `openai`, `qwen`, `openrouter` ([docs/LOCAL_LLM.md](../../../docs/LOCAL_LLM.md)). |
| `model` | `''` | Empty: the backend's default (`gemini-3.6-flash`, Ollama `qwen3.5:4b`). Vision models: Qwen 3.5, Gemma 4. |
| `base_url` | `''` | Server URL for local/compatible backends; llama-server needs the model's `--mmproj`. |
| `think` | `auto` | Ollama reasoning: `auto`, `on`, `off`. |
| `default_prompt` | *Describe the scene...* | The question asked about each periodic frame. |
| `api_key` | `''` | Empty: the provider's environment variable. |

## ⚠️ Considerations
*   **Latency:** Cloud APIs take 1-3 seconds to respond. This is not for real-time obstacle avoidance (use Lidar/Sonar for that).
*   **Cost:** Gemini Flash is currently free (within limits). GPT-4o costs money per image.
*   **Privacy:** Images are sent to the cloud. Be mindful of where you point the camera.
