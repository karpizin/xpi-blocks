# Audio Analyzer: Noise Level & Pattern Recognition

This block provides tools for monitoring environmental audio, calculating noise levels, and identifying sound patterns (speech, music, alarms, etc.) using AI.

## 📌 Features
*   **Real-time DB Meter:** Calculates sound pressure levels in decibels (dB).
*   **Pattern Recognition:** Identifies specific sounds using LLM/VLM integration (requires `xpi_llm`).
*   **Threshold Triggering:** Automatically starts analysis when noise exceeds a certain level.

## 🔌 Hardware
Works with any ALSA-compatible microphone. See the [Audio Hardware Guide](../../../../docs/AUDIO_HARDWARE_GUIDE.md) for recommended models including I2S and USB matrices.

## 🚀 Quick Start

1.  **Install Dependencies:**
    ```bash
    sudo apt-get install libportaudio2
    pip install sounddevice numpy scipy
    ```
2.  **Run Noise Level Monitor:**
    ```bash
    ros2 run xpi_sensors audio_level_node
    ```
3.  **Run Pattern Analyzer (LLM-based):**
    ```bash
    ros2 run xpi_llm audio_analyzer_node --ros-args -p llm_provider:=gemini
    ```
    It records `record_duration` s whenever `/audio_level_node/db` (parameter `db_topic`) rises
    above `db_threshold` (-30 dB), at most every `cooldown` s, and sends the clip to the LLM.
    Audio input works with the Gemini API only (`GEMINI_API_KEY` or `api_key`).

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `device_index` | int | `-1` | Input device (sounddevice index); `-1` = the default microphone. |
| `sample_rate` | int | `16000` | Sample rate (Hz). |
| `block_size` | int | `1600` | Samples per measurement (1600 = 100 ms at 16 kHz). |
| `mock_hardware` | bool | `false` | Run on simulated data without the device. |

## 📊 Topics
### Audio Level Monitor
*   `~/db` ([std_msgs/Float32](http://docs.ros.org/en/api/std_msgs/html/msg/Float32.html)): Sound level in Decibels.
*   `~/rms` ([std_msgs/Float32](http://docs.ros.org/en/api/std_msgs/html/msg/Float32.html)): Root Mean Square level.

### Pattern Analyzer
*   `~/classification` ([std_msgs/String](http://docs.ros.org/en/api/std_msgs/html/msg/String.html)): Detected sound type (e.g., "Music", "Siren", "Cat meowing").
*   `~/summary` ([std_msgs/String](http://docs.ros.org/en/api/std_msgs/html/msg/String.html)): Detailed AI description of the audio environment.
