# Text-to-Speech (Piper)

`piper_tts_node` speaks text with [Piper](https://github.com/rhasspy/piper), a fast local neural
TTS engine: no cloud, a Raspberry Pi 5 speaks in real time with "low" and "medium" voices.

Speech runs in its own thread: the node takes new messages while it talks, phrases queue up, and
a phrase can be interrupted.

## 📦 Setup
*   Piper binary in `PATH` (or `piper_bin`), a voice `.onnx` with its `.onnx.json` next to it
    ([voices](https://huggingface.co/rhasspy/piper-voices)).
*   `aplay` (alsa-utils) and a sound output: USB speaker, I2S DAC HAT, HDMI.

## 🚀 Usage
```bash
ros2 launch xpi_audio piper.launch.py model:=/opt/voices/en_US-amy-medium.onnx
ros2 topic pub --once /piper_tts/say std_msgs/msg/String "{data: 'Hello, I am online.'}"
ros2 topic pub --once /piper_tts/say_now std_msgs/msg/String "{data: 'Obstacle!'}"   # interrupts
ros2 topic pub --once /piper_tts/stop std_msgs/msg/Empty "{}"
```

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `model_path` | string | `/usr/share/piper/voices/en_US-amy-low.onnx` | Voice model. |
| `config_path` | string | `''` | Voice `.onnx.json`; empty = next to the model. Its sample rate is used for playback. |
| `piper_bin` | string | `piper` | Piper executable. |
| `speed` | float | `1.0` | Speaking speed (`length_scale` = 1 / speed). |
| `queue_size` | int | `5` | Phrases waiting to be spoken; beyond that the oldest is dropped. |

## 📊 Topics
*   `~/say` (`std_msgs/String`): queue a phrase.
*   `~/say_now` (`std_msgs/String`): stop the current phrase, drop the queue, speak this one.
*   `~/stop` (`std_msgs/Empty`): stop and drop the queue.
*   `~/speaking` (`std_msgs/Bool`): `true` when a phrase starts, `false` when the queue is empty
    again. Mute speech recognition with it so the robot does not hear itself.
