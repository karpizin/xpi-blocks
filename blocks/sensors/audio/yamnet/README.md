# Local Audio Classifier: YAMNet (Edge AI)

YAMNet is a deep net that predicts 521 audio event classes based on the [AudioSet](https://research.google.com/audioset/index.html) ontology. It runs locally using TensorFlow Lite, making it ideal for real-time sound detection (e.g., siren, bark, glass break) without cloud latency.

## 📌 Features
*   **521 Classes:** Recognizes everything from "Police Siren" to "Cat Meowing".
*   **Zero Latency:** Runs entirely on the Raspberry Pi CPU.
*   **Privacy:** No audio data is sent to the cloud.

## 🔌 Hardware
Compatible with any microphone (USB or I2S) supported by `audio_level_node`.

## 🚀 Quick Start

1.  **Install Dependencies:**
    ```bash
    pip install tflite-runtime numpy resampy sounddevice
    ```
2.  **Model:** on the first run the node downloads Google's YAMNet classifier from the MediaPipe
    model zoo (version 1, 4.1 MB, Apache-2.0) into `~/.cache/xpi/yamnet.tflite` and checks its
    SHA-256; the 521 class names are packed inside the model. Offline robots: put the file there
    yourself (`model_path`).
3.  **Run the Node:**
    ```bash
    ros2 run xpi_sensors yamnet_node
    ```
4.  **Listen for Events:**
    ```bash
    ros2 topic echo /yamnet/detections
    ```

## ⚙️ Parameters
*   `model_path` (string, default: `~/.cache/xpi/yamnet.tflite`): downloaded if missing.
*   `model_url` (string, default: `https://storage.googleapis.com/mediapipe-models/audio_classifier/yamnet/float32/1/yamnet.tflite`).
*   `model_sha256` (string, default: the official file's hash): a file with another hash is not
    used — a download is discarded, a file already there stops the node with a message. `''`
    turns the check off for your own model; give its labels as `yamnet_class_map.csv`
    (`index,mid,display_name`) next to it if they are not packed in the model.
*   `threshold` (float, default: `0.3`): minimum score to report a class.
*   `device_index` (int, default: `-1`): sounddevice input, `-1` = default.

**Upgrading:** a model downloaded by an older version (from an unofficial copy) fails the check:
delete `~/.cache/xpi/yamnet.tflite` (and the old `yamnet_class_map.csv`) and start again.

## 📊 Topics
*   `~/detections` ([std_msgs/String](http://docs.ros.org/en/api/std_msgs/html/msg/String.html)): Top detected class name.
*   `~/raw_detections` ([std_msgs/String](http://docs.ros.org/en/api/std_msgs/html/msg/String.html)): JSON string with top-3 classes and confidence scores.
