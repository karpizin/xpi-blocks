# Audio Scene Analyzer (LLM)

`audio_analyzer_node` records a short clip when it gets loud and asks a multimodal model what it
hears: the kind of sound, a description, how urgent it is and what the robot could do. Typical
uses: "is that glass breaking or music?", a description for a remote operator, a trigger for a
patrol.

The sound level comes from [`audio_level_node`](../../sensors/audio/analyzer/README.md); the clip
is recorded from the default microphone (sounddevice) and sent as WAV.

## 📦 Setup
*   A microphone; in Docker, pass `/dev/snd`.
*   The Gemini API (`GEMINI_API_KEY`): only it takes audio in this client. Local models through
    Ollama take no audio; for private, on-device sound events use
    [YAMNet](../../sensors/audio/yamnet/README.md).
*   Every recording goes to the cloud: mind privacy where people talk.

## 🚀 Usage
```bash
ros2 run xpi_sensors audio_level_node
ros2 run xpi_llm audio_analyzer_node --ros-args -p db_threshold:=-25.0
ros2 topic echo /audio_pattern_analyzer/summary
```
A summary looks like
`Category: Domestic | Detail: A door slams twice | Urgency: Low | Action: No action needed`.

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `llm_provider` | string | `gemini` | LLM backend (audio needs `gemini`). |
| `llm_model` | string | `''` | Empty: the backend's default model. |
| `api_key` | string | `''` | Empty: the environment variable (`GEMINI_API_KEY`); prefer it. |
| `db_threshold` | float | `-30.0` | Level (dB from `audio_level_node`) that starts a recording. |
| `record_duration` | float | `4.0` | Seconds recorded per clip. |
| `cooldown` | float | `5.0` | Seconds after an analysis before the next recording. |
| `sample_rate` | int | `16000` | Recording sample rate (Hz). |
| `db_topic` | string | `/audio_level_node/db` | Topic with the sound level. |

## 📡 Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/audio_level_node/db` | `std_msgs/Float32` | In | Sound level (`db_topic`). |
| `~/classification` | `std_msgs/String` | Out | The main category (Speech, Music, Animal, Emergency, ...). |
| `~/summary` | `std_msgs/String` | Out | The model's whole answer. |

One clip at a time: while a recording or a request runs, louder moments do not start another.
