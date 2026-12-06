#!/usr/bin/env python3
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String, Bool, Float32, Int32, Empty
from sensor_msgs.msg import Image
import threading
import asyncio
import cv2
import numpy as np
from telegram import Update, ReplyKeyboardMarkup
from telegram.ext import ApplicationBuilder, CommandHandler, MessageHandler, ContextTypes, filters
from xpi_commons.run import run_node

class TelegramBotNode(Node):
    def __init__(self):
        super().__init__('telegram_bot_node')

        # Parameters
        self.declare_parameter('token', '')
        # A [] default is typed BYTE_ARRAY by rclpy, so a list from YAML/launch would be
        # rejected (InvalidParameterTypeException); dynamic typing accepts the real list.
        self.declare_parameter('allowed_users', [], ParameterDescriptor(dynamic_typing=True)) # List of user IDs
        self.declare_parameter('menu_layout', [], ParameterDescriptor(dynamic_typing=True))   # List of lists of strings
        self.declare_parameter('actions', [], ParameterDescriptor(dynamic_typing=True))       # List of strings "TRIGGER:TOPIC:TYPE:VALUE"

        self.token = self.get_parameter('token').value
        # IDs from YAML or a launch file may arrive as strings: compare as numbers, or every
        # user would be refused without a hint (Telegram's user ID is an int)
        self.allowed_users = []
        for u in self.get_parameter('allowed_users').value or []:
            try:
                self.allowed_users.append(int(str(u).strip()))
            except ValueError:
                raise ValueError(f'allowed_users: {u!r} is not a numeric Telegram user ID') from None
        self.menu_layout = self.get_parameter('menu_layout').value # This might need special parsing if passed as list of strings rep
        
        # Simple Actions Parsing
        # Format: "Button Text:topic_name:Type:Value"
        # Example: "Light ON:light:Bool:True"
        self.actions_config = self.get_parameter('actions').value
        self.action_map = {}
        self.pubs = {}

        self.parse_actions()

        # State
        self.last_image = None
        self.lock = threading.Lock()
        self.bot_app = None    # set by the bot thread once the application exists
        self.bot_loop = None   # the bot thread's asyncio loop; notifications are scheduled on it

        # Subscribers
        self.create_subscription(String, '~/notify', self.notify_callback, 10)
        self.create_subscription(Image, '~/image_raw', self.image_callback, 10) # Connect camera here

        if not self.token:
            self.get_logger().error("Telegram Token not provided! Set 'token' parameter.")
            return

        # Start Bot in separate thread (asyncio loop)
        self.bot_thread = threading.Thread(target=self.run_bot_loop, daemon=True)
        self.bot_thread.start()
        
        self.get_logger().info("Telegram Bot started.")

    def parse_actions(self):
        for act in self.actions_config:
            try:
                # Syntax: "Trigger Text:topic:Type:Value"
                # Value can be optional for Empty/Photo
                parts = act.split(':')
                trigger = parts[0]
                topic = parts[1]
                msg_type = parts[2]
                val = parts[3] if len(parts) > 3 else None

                # Special Actions
                if topic == 'internal' and msg_type == 'photo':
                    self.action_map[trigger] = {'type': 'photo'}
                    continue

                # Create Publisher
                if topic not in self.pubs:
                    if msg_type == 'Bool':
                        cls = Bool
                    elif msg_type == 'String':
                        cls = String
                    elif msg_type == 'Int32':
                        cls = Int32
                    elif msg_type == 'Float32':
                        cls = Float32
                    elif msg_type == 'Empty':
                        cls = Empty
                    else:
                        continue
                    self.pubs[topic] = self.create_publisher(cls, topic, 10)

                self.action_map[trigger] = {
                    'type': 'pub',
                    'topic': topic,
                    'msg_type': msg_type,
                    'value': val,
                    'pub': self.pubs[topic]
                }
            except Exception as e:
                self.get_logger().warn(f"Failed to parse action '{act}': {e}")

    def run_bot_loop(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        
        app = ApplicationBuilder().token(self.token).build()

        # Handlers
        app.add_handler(CommandHandler("start", self.cmd_start))
        app.add_handler(MessageHandler(filters.TEXT & ~filters.COMMAND, self.handle_message))

        self.bot_loop = loop
        self.bot_app = app  # notify_callback sends through it
        app.run_polling(stop_signals=None)  # blocks this thread, runs on `loop`

    async def check_auth(self, update: Update):
        user_id = update.effective_user.id
        # If allowed_users is empty, allow everyone (Dangerous!) -> Let's enforce non-empty or specific flag
        # For now: if list is empty, warn but allow? No, secure by default.
        if not self.allowed_users:
            await update.message.reply_text("⚠️ No allowed users configured. Access denied.")
            return False
            
        if user_id not in self.allowed_users:
            await update.message.reply_text("⛔ Access denied.")
            self.get_logger().warn(f"Unauthorized access attempt from ID: {user_id}")
            return False
        return True

    async def cmd_start(self, update: Update, context: ContextTypes.DEFAULT_TYPE):
        if not await self.check_auth(update):
            return

        # Build Keyboard
        # menu_layout param comes as list of strings? ROS params are tricky with nested lists.
        # Let's assume a simplified flattened list with separators or just hardcoded rows via a parser?
        # Better: Assume `menu_layout` is list of strings, each string is a ROW, items separated by '|'
        # Example: ["Btn1|Btn2", "Btn3"]
        
        keyboard = []
        if self.menu_layout:
            for row_str in self.menu_layout:
                btns = [b.strip() for b in row_str.split('|')]
                keyboard.append(btns)
        else:
            keyboard = [['ℹ️ Status']]

        reply_markup = ReplyKeyboardMarkup(keyboard, resize_keyboard=True)
        await update.message.reply_text("🤖 Bot Active. Control Panel:", reply_markup=reply_markup)

    async def handle_message(self, update: Update, context: ContextTypes.DEFAULT_TYPE):
        if not await self.check_auth(update):
            return

        text = update.message.text
        
        if text in self.action_map:
            action = self.action_map[text]
            
            if action['type'] == 'photo':
                await self.send_photo(update)
            elif action['type'] == 'pub':
                self.execute_pub(action)
                await update.message.reply_text(f"✅ Sent: {text}")
        else:
            await update.message.reply_text("❓ Unknown command.")

    def execute_pub(self, action):
        msg = None
        t = action['msg_type']
        v = action['value']
        
        if t == 'Bool':
            msg = Bool()
            msg.data = (v.lower() == 'true')
        elif t == 'String':
            msg = String()
            msg.data = v
        elif t == 'Empty':
            msg = Empty()
        elif t == 'Float32':
            msg = Float32()
            msg.data = float(v)
        elif t == 'Int32':
            msg = Int32()
            msg.data = int(v)

        if msg:
            action['pub'].publish(msg)

    async def send_photo(self, update):
        with self.lock:
            if self.last_image is None:
                img = None
            else:
                # a copy taken under the lock; rclpy gives uint8[] as array.array (no .copy())
                img = bytes(self.last_image)
                h, w, step, encoding = self.last_height, self.last_width, self.last_step, self.last_encoding

        if img is None:
            await update.message.reply_text("📷 No image available (camera not active?)")
            return

        channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(encoding)
        if channels is None:
            await update.message.reply_text(f"❌ Unsupported image encoding '{encoding}' (rgb8, bgr8, mono8).")
            return
        try:
            # rows can be padded: step bytes per row, of which w * channels are pixels
            rows = np.frombuffer(img, dtype=np.uint8).reshape((h, step))[:, :w * channels]
            np_arr = rows.reshape((h, w, channels)) if channels == 3 else rows.reshape((h, w))
            if encoding == 'rgb8':
                np_arr = cv2.cvtColor(np_arr, cv2.COLOR_RGB2BGR)   # OpenCV encodes BGR

            ret, jpeg = cv2.imencode('.jpg', np_arr)
            if ret:
                await update.message.reply_photo(jpeg.tobytes())
            else:
                await update.message.reply_text("❌ Failed to encode image.")

        except Exception as e:  # noqa: BLE001 - a malformed image must not break the handler
            self.get_logger().error(f"Image processing error: {e}")
            await update.message.reply_text("❌ Image processing error.")

    def image_callback(self, msg):
        with self.lock:
            self.last_image = msg.data
            self.last_width = msg.width
            self.last_height = msg.height
            self.last_step = msg.step or msg.width * (1 if msg.encoding == 'mono8' else 3)
            self.last_encoding = msg.encoding

    MAX_MESSAGE = 4096   # Telegram's limit for one text message

    def notify_callback(self, msg):
        """Send ~/notify text to every user in allowed_users (their private chats).

        ROS callbacks run outside the bot's asyncio loop: the sends are scheduled on that loop
        with run_coroutine_threadsafe, and a failed send is logged, not raised.
        """
        text = msg.data.strip()
        if not text:
            return
        if not self.allowed_users:
            self.get_logger().warning('~/notify: allowed_users is empty, nobody to notify',
                                      throttle_duration_sec=10.0)
            return
        loop, app = self.bot_loop, self.bot_app
        if app is None or loop is None or not loop.is_running():
            self.get_logger().warning('~/notify: bot not connected yet, message dropped',
                                      throttle_duration_sec=10.0)
            return
        text = text[:self.MAX_MESSAGE]
        for user_id in self.allowed_users:
            future = asyncio.run_coroutine_threadsafe(
                app.bot.send_message(chat_id=int(user_id), text=text), loop)
            future.add_done_callback(lambda f, u=user_id: self._notify_done(f, u))

    def _notify_done(self, future, user_id):
        exc = future.exception()
        if exc is not None:
            self.get_logger().error(f'~/notify to {user_id} failed: {exc}')

def main(args=None):
    return run_node(TelegramBotNode, args)

if __name__ == '__main__':
    main()
