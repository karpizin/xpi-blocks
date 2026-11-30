# Status Indicator (USIS Manager)

This node implements the **Universal Status Indication System (USIS)**. It acts as a high-level manager that translates system states into specific LED patterns and colors.

## 🚀 How to Use
1.  Launch the WS2812 driver.
2.  Launch the Status Indicator:
    ```bash
    ros2 run xpi_actuators status_indicator_node
    ```
3.  Set a system status:
    ```bash
    ros2 topic pub /status/set std_msgs/String "{data: 'LOW_BATTERY'}"
    ros2 topic pub /status/set std_msgs/String "{data: 'ERROR_CRITICAL'}"
    ```

## 📋 Supported Statuses
Highest priority wins; up to three other active statuses flash in between.

| Status String | Priority | Visual Output | Meaning |
| :--- | :--- | :--- | :--- |
| `ERROR_CRITICAL` | 100 | Red SOS | Hardware or software failure. |
| `LOW_BATTERY` | 80 | Orange double blink | Battery is below threshold. |
| `GPS_SEARCH` | 60 | Cyan fast blink | Waiting for a GPS fix. |
| `AI_THINKING` | 50 | Purple breathe | Processing AI/VLM data. |
| `CONNECTED` | 40 | Blue pulse | Connection established. |
| `GPS_FIXED` | 30 | Cyan solid | GPS fix. |
| `SYSTEM_OK` | 10 | Green solid | All systems normal (active at start). |
| `STANDBY` | 5 | Dim green breathe | Idle. |

## 📡 Interface
### Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/status/set` | `std_msgs/String` | Input | Set the current system status. |
| `/status/clear` | `std_msgs/String` | Input | Clear a status. |
| `/ws2812_strip_driver/set_effect`, `/set_color`, `/set_speed` | `String`, `ColorRGBA`, `Float32` | Output | Commands to the WS2812 driver as `ws2812.launch.py` names it. |

### Parameters
*   `effect_topic` (string, default: `/ws2812_strip_driver/set_effect`): Effect command to the strip driver.
*   `color_topic` (string, default: `/ws2812_strip_driver/set_color`): Color command.
*   `speed_topic` (string, default: `/ws2812_strip_driver/set_speed`): Speed command.
