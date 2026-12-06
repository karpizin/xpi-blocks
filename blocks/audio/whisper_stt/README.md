# Speech-to-Text (Whisper)

`whisper_stt_node` listens to a microphone and publishes what was said as text, with
[faster-whisper](https://github.com/SYSTRAN/faster-whisper): local, no cloud, any language
Whisper knows (it detects the language itself).

It records while the sound level is above `energy_threshold` and transcribes the phrase after
`silence_duration` seconds of quiet. Recording and transcription run in a thread of their own.

## 📦 Setup
*   A microphone (USB, the ReSpeaker array, an I2S MEMS mic) as the default ALSA input; in Docker,
    pass `/dev/snd`.
*   `faster-whisper` and `pyaudio` (in the image). The model is downloaded on the first start
    and cached (`~/.cache/huggingface`): `tiny` ~75 MB, `base` ~145 MB, `small` ~480 MB.
*   On a Raspberry Pi, `tiny` and `base` are the practical sizes (`tiny` is faster and less
    accurate); `small` and larger are for a PC or a Jetson (`device:=cuda`).

## 🚀 Usage
```bash
ros2 launch xpi_audio whisper.launch.py model:=base threshold:=0.01
ros2 topic echo /whisper_stt/text
```
Remap `~/text` to the command topic of an LLM node to talk to the robot.

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `model_size` | string | `base` | Whisper model: `tiny`, `base`, `small` (or larger, on a PC). Launch argument `model`. |
| `device` | string | `cpu` | `cpu` or `cuda`. |
| `compute_type` | string | `int8` | Model precision; `int8` is the fastest on a CPU. |
| `energy_threshold` | float | `0.01` | RMS level (0..1) above which sound counts as speech. Launch argument `threshold`; raise it in a noisy room. |
| `silence_duration` | float | `1.0` | Seconds of quiet that end a phrase. |

## 📡 Topics
| Topic | Type | Description |
| :--- | :--- | :--- |
| `~/text` | `std_msgs/String` | One message per phrase. |

## 🔧 Troubleshooting
*   **Nothing is transcribed:** the level never passes `energy_threshold`; lower it, or check the
    input with `arecord -l` and the default device.
*   **Phrases are cut in the middle:** raise `silence_duration`.
*   **Audio capture errors:** no input device (in Docker: `/dev/snd` not passed).
