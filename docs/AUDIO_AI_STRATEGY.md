# XPI-Blocks: Audio AI Strategy

Which audio block to use depends on latency, privacy and how much understanding you need.

## 🧩 The audio blocks

| Task | Model / method | Block | Runs | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Speech to text** | Whisper (faster-whisper) | [`whisper_stt_node`](../blocks/audio/whisper_stt/README.md) | on the Pi | Private; `tiny` / `base` models on a Pi |
| **Text to speech** | Piper | [`piper_tts_node`](../blocks/audio/piper_tts/README.md) | on the Pi | Neural voices, real time on a Pi 5 |
| **Sound events** | YAMNet (TFLite, 521 classes) | [`yamnet_node`](../blocks/sensors/audio/yamnet/README.md) | on the Pi | Sirens, alarms, barking, glass; fixed classes |
| **Noise level** | RMS / dB | [`audio_level_node`](../blocks/sensors/audio/analyzer/README.md) | on the Pi | Cheap, always on |
| **Beats** | aubio | [`beat_detector_node`](../blocks/sensors/audio/beat_detector/README.md) | on the Pi | Music-reactive LEDs |
| **Direction of a sound** | ReSpeaker DOA | [`respeaker_node`](../blocks/sensors/audio/respeaker/README.md) | on the mic array | Angle and voice activity |
| **Scene understanding** | Gemini (audio input) | [`audio_analyzer_node`](../blocks/llm/audio_analyzer/README.md) | cloud | Describes a clip in words; seconds of latency; needs the Gemini API |

## 🛠 Integration patterns

### 1. Hybrid analysis (edge first, cloud when it matters)
*   **Edge:** `audio_level_node` and `yamnet_node` listen all the time.
*   **Cloud:** when YAMNet reports an event worth a closer look (glass breaking, a scream), send
    the clip to `audio_analyzer_node` for a description and an action plan.

### 2. Private voice assistant
*   `whisper_stt_node` on the Pi, its text into `tool_calling_node` or `mcp_agent_node` with a
    local model (Ollama or llama.cpp, see [LLM backends](LOCAL_LLM.md)), answers through
    `piper_tts_node`.
*   No audio or text leaves the robot.

### 3. Safety monitor
*   `yamnet_node` for specific sounds (smoke alarm, siren, crying), its event into a relay, the
    status LED or a Telegram notification (`~/notify`).
