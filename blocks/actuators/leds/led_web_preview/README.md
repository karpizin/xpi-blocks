# LED Simulator (web preview)

`led_web_preview_node` shows in the browser what [`ws2812_driver`](../README.md) puts on the LEDs —
as a strip, a ring or a matrix — and works as a remote for it: effect, speed, colour, brightness,
text and level. With the driver in `mock_hardware` mode it is a complete simulator: every effect of
the [effect library](../ws2812_effects/README.md) can be tried without a strip, on a laptop or from
a phone. With real hardware it mirrors the strip.

## 🎯 Features
*   **Shapes:** strip (one row, or rows back and forth when long), ring, matrix. The matrix uses the
    driver's own wiring (`matrix_start`, `matrix_serpentine`, `matrix_vertical`), so a wrong
    setting shows up here exactly as on the panel. *Show LED numbers* labels each LED with its
    index on the strip.
*   **As the eye sees it:** the driver sends the values after brightness, gamma and the current limit.
    LEDs are linear, a screen is not; *Show as the eye sees LEDs* converts for the screen.
*   **Remote:** effect list with a filter (`←` / `→` step through it), speed (−10…10, the driver takes
    ±100), colour, brightness, text for `text_scroll`, level for `battery_charge`. The page shows the
    driver's real state (`~/state`), also when another node changes it.
*   **Audio for the reactive effects** (`equalizer`, `reactive_*`, `rhythmic_*`, `beat_*`, `bass_kick`…):
    *   *Test song* — a synthetic beat (kick on every beat, hi-hat, a melody) at the chosen tempo;
    *   *Microphone* — the browser's microphone: the page computes the spectrum and the beats.
        Browsers allow the microphone only on `http://localhost` or over https;
    *   *Off* — nothing is published; use [`beat_detector_node`](../../../sensors/audio/beat_detector/README.md) with a
        real microphone instead.
*   **Power:** the estimated supply current from the driver (`~/current_ma`).

## 🚀 Quick Start
```bash
ros2 launch xpi_actuators led_simulator.launch.py                                 # 60-LED strip
ros2 launch xpi_actuators led_simulator.launch.py matrix_width:=16 matrix_height:=16
ros2 launch xpi_actuators led_simulator.launch.py audio_mode:=generator           # with music
```
Open the link that the node prints (the token is random unless `XPI_LED_PREVIEW_TOKEN` is set):
```
[led_web_preview]: LED preview: open http://127.0.0.1:8081/#token=Xk3...q9w
```
From a phone: `host:=0.0.0.0` and open `http://<ROBOT_IP>:8081/#token=...`.

Next to a real strip (the driver runs as usual):
```bash
ros2 run xpi_actuators led_web_preview --ros-args -p driver:=/ws2812_strip_driver
```

## 📡 Interface
The driver's topics, under its node name (`driver` parameter, default `/ws2812_driver_node`):

### Subscribers
*   `/ws2812_driver_node/pixels` (`std_msgs/UInt8MultiArray`): the frames.
*   `/ws2812_driver_node/layout` (`std_msgs/String`, latched): number of LEDs and the matrix wiring.
*   `/ws2812_driver_node/state` (`std_msgs/String`, latched): effect, speed, colour, brightness, level, text.
*   `/ws2812_driver_node/available_effects` (`std_msgs/String`, latched): the effect names.
*   `/ws2812_driver_node/current_ma` (`std_msgs/Float32`): estimated supply current.

### Publishers
*   `/ws2812_driver_node/set_effect`, `/ws2812_driver_node/set_text` (`std_msgs/String`),
    `/ws2812_driver_node/set_speed`, `/ws2812_driver_node/set_brightness`,
    `/ws2812_driver_node/set_level` (`std_msgs/Float32`), `/ws2812_driver_node/set_color`
    (`std_msgs/ColorRGBA`): what the page asks for.
*   `/audio/beat` (`std_msgs/Float32`), `/audio/spectrum` (`std_msgs/Float32MultiArray`): test song
    or microphone (parameters `beat_topic`, `spectrum_topic`; `''` = off).

### Parameters
*   `driver` (string, default: `/ws2812_driver_node`): the driver node.
*   `host` (string, default: `127.0.0.1`), `port` (int, default: `8081`): web server.
*   `token` (string, default: `''`): access token; `XPI_LED_PREVIEW_TOKEN` takes precedence, `''` = random.
*   `allowed_origins` (string, default: `''`): other browser origins allowed to connect, comma separated.
*   `shape` (string, default: `auto`): `auto` (matrix if the driver has one, else strip), `line`,
    `ring` or `matrix`; the page can change it.
*   `max_fps` (float, default: `30.0`): frames sent to each browser per second, at most. The driver
    sends `preview_rate` (default 15) frames per second.
*   `audio_mode` (string, default: `off`): `off`, `generator` (test song) or `client` (microphone).
*   `bpm` (float, default: `120.0`): tempo of the test song, 30–300.
*   `audio_bands` (int, default: `16`): spectrum bands of the test song and the microphone.
*   `beat_topic` (string, default: `/audio/beat`), `spectrum_topic` (string, default: `/audio/spectrum`).

### Launch arguments (`led_simulator.launch.py`)
`mock_hardware` (`true`), `led_count` (`60`), `matrix_width` / `matrix_height` (`0` = strip),
`matrix_start`, `matrix_serpentine`, `initial_effect` (`rainbow_cycle`), `strip_type`, `shape`,
`audio_mode`, `host`, `port` (`8081`).

## 🔒 Access
As the [web joystick](../../../inputs/web_joystick/README.md): the server listens on loopback
unless `host` says otherwise, every connection needs the token, and pages from other sites cannot
connect. Plain HTTP is not encrypted: open it to the network only on a trusted one. Someone with
the token can change the effects and feed audio data — nothing else.

## ⚠️ Troubleshooting
*   **"Cannot connect: wrong token…"** — open the exact link from the log, with `#token=...`.
*   **No frames** — the driver's `preview_topic` is `''`, or `driver` names another node:
    `ros2 topic list | grep pixels`.
*   **Microphone button does nothing** — the page is not on `localhost` or https; use *Test song*
    or `beat_detector_node`.
*   **The colours look darker than the strip** — keep *Show as the eye sees LEDs* on. A screen
    cannot show LED brightness; the colours and the motion are what to judge.
