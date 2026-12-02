#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
from PIL import Image as PILImage
from PIL import ImageDraw, ImageFont
import json

from xpi_commons.hardware import hardware_unavailable


class _SimulatedDisplay:
    """mock_hardware: keeps the last frame (``last_image``) instead of driving a panel."""
    last_image = None

    def image(self, img):
        self.last_image = img

class TFTDisplayNode(Node):
    """
    ROS2 Node for ST7789 / ST7735 SPI TFT Displays.
    - Subscribes to Image topics to show graphics.
    - Subscribes to String topics for quick status text.
    """
    def __init__(self):
        super().__init__('tft_display_node')

        # 1. Parameters
        self.declare_parameter('display_type', 'ST7789') # ST7789 or ST7735
        self.declare_parameter('width', 240)
        self.declare_parameter('height', 240)
        self.declare_parameter('rotation', 0)
        self.declare_parameter('baudrate', 24000000) # 24MHz
        
        # GPIO Pins (BCM)
        self.declare_parameter('cs_pin', 8)   # CE0
        self.declare_parameter('dc_pin', 25)
        self.declare_parameter('rst_pin', 27)
        self.declare_parameter('bl_pin', 24)  # Backlight
        self.declare_parameter('mock_hardware', False)

        self.display_type = self.get_parameter('display_type').value.upper()
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.rotation = self.get_parameter('rotation').value

        if self.display_type not in ('ST7789', 'ST7735'):
            raise ValueError(f"display_type must be ST7789 or ST7735, not '{self.display_type}'")

        # 2. Hardware Setup
        if self.get_parameter('mock_hardware').value:
            self.display = _SimulatedDisplay()
            self.get_logger().warning('TFT display: running in MOCK mode')
        else:
            try:
                import board
                import digitalio
                from adafruit_rgb_display import st7735, st7789

                def pin(name):
                    return digitalio.DigitalInOut(getattr(board, f"D{self.get_parameter(name).value}"))
                spi = board.SPI()
                cs, dc, rst = pin('cs_pin'), pin('dc_pin'), pin('rst_pin')
                bl = pin('bl_pin')                           # backlight on
                bl.direction = digitalio.Direction.OUTPUT
                bl.value = True
                driver = st7789.ST7789 if self.display_type == 'ST7789' else st7735.ST7735R
                self.display = driver(spi, cs=cs, dc=dc, rst=rst, width=self.width, height=self.height,
                                      rotation=self.rotation, baudrate=self.get_parameter('baudrate').value)
            except Exception as e:  # noqa: BLE001 - library missing, SPI off, pin busy
                hardware_unavailable(self, f'{self.display_type} TFT display on SPI0 '
                                     '(is SPI enabled?)', e)
        self.get_logger().info(f"Initialized {self.display_type} ({self.width}x{self.height})")

        # 3. ROS Interfaces
        self.bridge = CvBridge()
        self.create_subscription(Image, '~/image_in', self._image_callback, 10)
        self.create_subscription(String, '~/text_in', self._text_callback, 10)
        self.create_subscription(String, '~/cmd_in', self._cmd_callback, 10)

        # Buffer for drawing
        self.font = ImageFont.load_default()
        self.canvas = PILImage.new("RGB", (self.width, self.height), (0, 0, 0))
        self.get_logger().info("TFT Display Node Ready.")

    def _image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            # Resize if needed
            if cv_img.shape[0] != self.height or cv_img.shape[1] != self.width:
                cv_img = cv2.resize(cv_img, (self.width, self.height))
            
            # Convert to PIL and show
            self.canvas = PILImage.fromarray(cv_img)
            self.display.image(self.canvas)
        except Exception as e:
            self.get_logger().warn(f"Display Error: {e}")

    def _text_callback(self, msg):
        """Standard full-screen text output"""
        try:
            # Create black image
            self.canvas = PILImage.new("RGB", (self.width, self.height), (0, 0, 0))
            draw = ImageDraw.Draw(self.canvas)
            
            y = 10
            for line in msg.data.split('\n'):
                draw.text((10, y), line, font=self.font, fill=(255, 255, 255))
                y += 20
            
            self.display.image(self.canvas)
        except Exception as e:
            self.get_logger().warn(f"Text Display Error: {e}")

    def _cmd_callback(self, msg):
        """
        Supports JSON commands for advanced drawing:
        - {"command": "clear"}
        - {"command": "text", "text": "Hi", "x": 10, "y": 50, "color": [255,0,0]}
        """
        try:
            cmd = json.loads(msg.data)
            action = cmd.get('command')
            
            if action == 'clear':
                self.canvas = PILImage.new("RGB", (self.width, self.height), (0, 0, 0))
            
            elif action == 'text':
                draw = ImageDraw.Draw(self.canvas)
                text = cmd.get('text', '')
                x = cmd.get('x', 0)
                y = cmd.get('y', 0)
                color = tuple(cmd.get('color', [255, 255, 255]))
                
                draw.text((x, y), text, font=self.font, fill=color)
            
            self.display.image(self.canvas)
            
        except Exception as e:
            self.get_logger().warn(f"Command Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = TFTDisplayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
