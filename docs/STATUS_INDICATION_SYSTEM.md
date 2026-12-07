# Universal Status Indication System (USIS)

One RGB LED (or a WS2812 strip) tells what the robot is doing, from across the room. The
[`status_indicator_node`](../blocks/actuators/leds/status_indicator/README.md) keeps a set of
active states, shows the most important one and drives the WS2812 driver with the colour and
effect of that state.

## 🎨 1. States

| State | Priority | Colour | Pattern | Meaning |
| :--- | :--- | :--- | :--- | :--- |
| `ERROR_CRITICAL` | 100 | Red `#FF0000` | SOS | Hardware or software failure |
| `LOW_BATTERY` | 80 | Orange `#FF6400` | Double blink | Battery below its threshold |
| `GPS_SEARCH` | 60 | Cyan `#00FFFF` | Fast blink | Waiting for a GPS fix |
| `AI_THINKING` | 50 | Magenta `#FF00FF` | Breathe | An LLM / VLM request is running |
| `CONNECTED` | 40 | Blue `#0000FF` | Pulse | A link (BLE, LoRa, a client) is up |
| `GPS_FIXED` | 30 | Cyan `#00FFFF` | Solid | GPS has a fix |
| `SYSTEM_OK` | 10 | Green `#00FF00` | Solid | All normal; active from the start |
| `STANDBY` | 5 | Dim green `#003200` | Breathe | Idle |

The colours are chosen to be told apart at a glance: red is always an error, orange a warning,
magenta the AI, green normal.

## ⚡ 2. How the states combine

*   **The highest priority wins.** `ERROR_CRITICAL` hides everything else while it is active.
*   **Others flash in between:** every two seconds (every tenth update at 5 Hz) one of up to
    three lower active states is shown as a short flash, in turn, so a low battery is not lost
    behind `AI_THINKING`.
*   **A new state is highlighted:** when a state becomes active, the dominant state is shown
    steadily for one second before the cycle goes on.
*   States stay active until cleared; there is no timeout.

## 🚀 3. Interface

| Topic | Type | Direction |
| :--- | :--- | :--- |
| `/status/set` | `std_msgs/String` | Activate a state (case-insensitive name from the table) |
| `/status/clear` | `std_msgs/String` | Clear a state |
| `/ws2812_strip_driver/set_color`, `set_effect`, `set_speed` | `ColorRGBA`, `String`, `Float32` | Commands to the WS2812 driver (parameters `color_topic`, `effect_topic`, `speed_topic`) |

```bash
ros2 topic pub --once /status/set std_msgs/String "{data: 'AI_THINKING'}"
ros2 topic pub --once /status/clear std_msgs/String "{data: 'AI_THINKING'}"
```
An unknown name is logged as a warning and ignored.

## 🛰 4. Examples
*   **Start-up:** `SYSTEM_OK` (green) is active from the start; a node that fails sets
    `ERROR_CRITICAL`.
*   **A VLM question:** `AI_THINKING` while the request runs (magenta breathing), cleared with
    the answer.
*   **Outdoor rover:** `GPS_SEARCH` (fast cyan) until the fix, then `GPS_FIXED`; a low battery
    flashes orange between them.

## 🧭 5. Not implemented yet
Numbered error codes (a count of red flashes for power, I2C, communication, node and motor
errors) and states for calibration (yellow) and boot (white) are ideas, not part of the node.
