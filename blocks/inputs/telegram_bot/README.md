# Telegram Bot Control

This block allows you to control and monitor your robot via a Telegram Bot. It is ideal for remote operation over the internet, as Telegram works without port forwarding or static IPs.

## 🎯 Features
*   **Menu Interface:** Custom buttons (Keyboards) for one-tap actions.
*   **Photo Request:** Send `📷 Photo` to get a snapshot from the robot's camera.
*   **Command Mapping:** Map buttons to ROS2 topics (`Bool`, `String`, etc.) via YAML config.
*   **Notifications:** Text published on `~/notify` is sent to every user in `allowed_users`.
*   **Security:** Whitelist-based access control (User IDs).

## 🚀 Setup

### 1. Create a Bot
1.  Open **@BotFather** in Telegram.
2.  Send `/newbot`.
3.  Get your **HTTP API Token**.

### 2. Get your User ID
1.  Open **@userinfobot**.
2.  Get your numerical ID (e.g., `12345678`).

### 3. Configure
Edit `src/xpi_inputs/config/telegram_menu.yaml`:
```yaml
ros__parameters:
  token: "YOUR_TOKEN_HERE"
  allowed_users: [YOUR_ID]
```
IDs can be numbers or strings (`["12345678"]`); anything that is not a number stops the node.

### 4. Launch
```bash
ros2 launch xpi_inputs telegram.launch.py
```

## 📸 Camera Setup
To use the photo feature, you must have a camera node publishing to the bot's topic.
Example using standard `usb_cam` or our `camera` block:

```bash
ros2 run v4l2_camera v4l2_camera_node
ros2 run xpi_inputs telegram_bot_node --ros-args -r ~/image_raw:=/image_raw
```
*(Remap `~/image_raw` to your camera topic)*

## ⚙️ Logic
*   **Menu:** Defined in YAML as rows of strings.
*   **Actions:** Defined as `Trigger:topic:Type:Value`, with Type `Bool`, `String`, `Int32`,
    `Float32` or `Empty` (no value). An action of another type is skipped.
*   **Photo:** Triggering an action with `topic:internal` and type `photo` grabs the latest frame
    from `~/image_raw` (`rgb8`, `bgr8` or `mono8`, padded rows included) and sends it as a JPEG.

## 🔔 Notifications
```bash
ros2 topic pub --once /telegram_bot_node/notify std_msgs/msg/String "{data: 'Battery low: 10.8 V'}"
```
Each user in `allowed_users` gets the text in the private chat with the bot (the user must have
pressed *Start* once; a bot cannot open a chat). Longer than 4096 characters is cut. Before the
bot has connected, or with `allowed_users` empty, the message is dropped with a warning.

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `token` | string | `''` | Bot token from @BotFather; without it the bot does not connect. |
| `allowed_users` | list | `[]` | Telegram user IDs that may use the bot (numbers or strings); empty = nobody. |
| `menu_layout` | string list | `[]` | Keyboard rows; buttons in a row separated by a vertical bar, e.g. `["Light ON \| Light OFF", "Photo"]`. |
| `actions` | string list | `[]` | `Trigger:topic:Type:Value` per button, Type `Bool`, `String`, `Int32`, `Float32` or `Empty` (no value); `Trigger:internal:photo` sends a camera photo. |

