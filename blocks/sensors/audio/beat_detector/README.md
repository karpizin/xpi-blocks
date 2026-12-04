# Audio Beat Detector

The Audio Beat Detector block performs real-time beat and rhythm detection from
an incoming microphone stream. It is intended for music-reactive robots, LED
effects, kinetic installations, and event-driven audio interaction.

## Typical Use

Use this block when you need low-latency beat information to trigger lighting,
motion accents, or rhythm-aware behaviors on-device.

## Key Capabilities

* Detect percussive beats from live audio
* Publish rhythm events for downstream ROS2 nodes
* Drive WS2812 effects, movement cues, or audio-reactive automation

## Topics

| Topic | Type | Meaning |
|---|---|---|
| `/audio/beat` | `std_msgs/Float32` | Confidence / intensity of each detected beat. |
| `/audio/is_beat` | `std_msgs/Bool` | `true` on each beat. |
| `/audio/spectrum` | `std_msgs/Float32MultiArray` | `spectrum_bands` levels 0..1, low to high (60 Hz - 16 kHz, log-spaced), for the LED [equalizer](../../../actuators/leds/ws2812_effects/EFFECTS_CATALOG.md). Auto-gain: the loudest band of the last seconds is 1, 45 dB below it 0, so the bars use the display at any volume; silence stays dark. |

## Parameters

* `device_index` (int, default `-1`): audio input; `-1` = default.
* `sample_rate` (int, default `44100`), `buffer_size` (int, default `512`), `hop_size` (int, default `256`).
* `spectrum_bands` (int, default `16`): bands of `/audio/spectrum`; `0` = no spectrum.
* `spectrum_rate` (float, default `30.0`): Hz.
* `spectrum_window` (int, default `2048`): samples of each FFT (more = finer low bands, slower response).

## Implementation

The current implementation lives in:

* `src/xpi_audio/xpi_audio/beat_detector_node.py`
* `src/xpi_audio/xpi_audio/spectrum.py` (bands and auto-gain)

## Related Blocks

* `blocks/sensors/audio/analyzer/README.md`
* `blocks/sensors/audio/respeaker/README.md`
* `blocks/actuators/leds/ws2812_effects/README.md`
