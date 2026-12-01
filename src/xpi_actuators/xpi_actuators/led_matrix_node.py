"""MAX7219 8x8 LED matrices (cascaded): text that scrolls when it does not fit, and bitmaps.

Frames are drawn as PIL images and sent with luma's device.display(). Text uses luma's 8-pixel
CP437 font (proportional), so it fits the 8 rows; text wider than the display scrolls.
"""
import rclpy
from PIL import Image
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int8MultiArray, String

from xpi_commons.hardware import hardware_unavailable

try:
    from luma.core.legacy import text as legacy_text
    from luma.core.legacy import textsize
    from luma.core.legacy.font import CP437_FONT, proportional
except ImportError:   # mock mode still works without luma
    legacy_text = textsize = CP437_FONT = proportional = None

SCROLL_GAP = 8   # blank pixels between the end of a scrolling text and its start


class MockMatrix:
    """Stand-in for luma's max7219 device: keeps the last frame."""

    def __init__(self, width, height):
        self.width, self.height, self.mode = width, height, '1'
        self.frame = Image.new('1', (width, height))
        self.level = None

    def display(self, image):
        self.frame = image.copy()

    def contrast(self, level):
        self.level = level

    def clear(self):
        self.frame = Image.new('1', (self.width, self.height))


def render_text(txt, font=None):
    """1-bit image of the text, 8 pixels high, as wide as the text."""
    if legacy_text is None:      # no luma: PIL's default font, cropped to 8 rows
        from PIL import ImageDraw
        draw = ImageDraw.Draw(Image.new('1', (1, 1)))
        w = max(1, int(draw.textlength(txt)))
        img = Image.new('1', (w, 8))
        ImageDraw.Draw(img).text((0, -2), txt, fill=1)
        return img
    font = font or proportional(CP437_FONT)
    w, _ = textsize(txt, font=font)
    img = Image.new('1', (max(1, w), 8))
    from PIL import ImageDraw
    legacy_text(ImageDraw.Draw(img), (0, 0), txt, fill=1, font=font)
    return img


class LEDMatrixNode(Node):
    """Cascaded MAX7219 8x8 LED matrices: ~/display_text (scrolls if needed), ~/display_bitmap."""

    def __init__(self, device=None):
        super().__init__('led_matrix_node')

        self.declare_parameter('cascaded_devices', 1)    # Number of cascaded MAX7219 devices.
        self.declare_parameter('gpio_port', 0)           # SPI Port (0 or 1).
        self.declare_parameter('gpio_device', 0)         # SPI Device (CS0 or CS1).
        self.declare_parameter('block_orientation', 0)   # 0, 90, -90, or 180 degrees.
        self.declare_parameter('rotate', 0)              # Rotation of the whole display (0..3).
        self.declare_parameter('brightness', 50)         # 0 to 255 (MAX7219 intensity).
        self.declare_parameter('scroll_speed', 20.0)     # Pixels per second for text that does not fit.
        self.declare_parameter('mock_hardware', False)   # For testing without real hardware.

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.cascaded_devices = int(p('cascaded_devices'))
        if self.cascaded_devices < 1:
            raise ValueError(f'cascaded_devices must be 1 or more, not {self.cascaded_devices}')
        if p('block_orientation') not in (0, 90, -90, 180):
            raise ValueError(f"block_orientation must be 0, 90, -90 or 180, not {p('block_orientation')}")
        if p('rotate') not in (0, 1, 2, 3):
            raise ValueError(f"rotate must be 0, 1, 2 or 3, not {p('rotate')}")
        self.scroll_speed = max(1.0, float(p('scroll_speed')))
        self.mock_mode = bool(p('mock_hardware'))

        if device is None and self.mock_mode:
            w, h = 8 * self.cascaded_devices, 8
            device = MockMatrix(*((h, w) if p('rotate') in (1, 3) else (w, h)))
            self.get_logger().warn('LEDMatrix: Running in MOCK mode. No real LED matrix will be controlled.')
        elif device is None:
            try:
                from luma.core.interface.serial import spi
                from luma.led_matrix.device import max7219
                device = max7219(spi(port=p('gpio_port'), device=p('gpio_device'), bus_speed_hz=8000000),
                                 cascaded=self.cascaded_devices, block_orientation=p('block_orientation'),
                                 rotate=p('rotate'))
            except Exception as e:
                hardware_unavailable(self, f"MAX7219 LED matrix on SPI {p('gpio_port')}.{p('gpio_device')}", e)
            self.get_logger().info(f'LEDMatrix: {self.cascaded_devices} cascaded MAX7219 on SPI '
                                   f"{p('gpio_port')}.{p('gpio_device')} ({device.width}x{device.height}).")
        self.device = device
        self.set_brightness(p('brightness'))

        self.current_text = ''
        self.text_image = None      # rendered text wider than the display, while scrolling
        self.scroll_x = 0.0
        self.scroll_timer = None
        self.last_frame = None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(String, '~/display_text', self.display_text_callback, qos)
        self.create_subscription(Int8MultiArray, '~/display_bitmap', self.display_bitmap_callback, qos)
        self.show(Image.new('1', (self.device.width, self.device.height)))

    def set_brightness(self, level):
        level = max(0, min(255, int(level)))
        self.device.contrast(level)     # luma: contrast() sets the MAX7219 intensity

    def show(self, image):
        self.last_frame = image
        self.device.display(image)

    def _stop_scroll(self):
        if self.scroll_timer is not None:
            self.destroy_timer(self.scroll_timer)
            self.scroll_timer = None
        self.text_image = None

    def display_text_callback(self, msg: String):
        """Text that fits is shown still; longer text scrolls right to left, in a loop."""
        self._stop_scroll()
        self.current_text = msg.data
        img = render_text(msg.data)
        w, h = self.device.width, self.device.height
        if img.width <= w:
            frame = Image.new('1', (w, h))
            frame.paste(img, (0, (h - 8) // 2))
            self.show(frame)
            return
        self.text_image = img
        self.scroll_x = 0.0
        self.scroll_period = 1.0 / min(self.scroll_speed, 50.0)
        self.scroll_timer = self.create_timer(self.scroll_period, self._scroll_step)
        self._scroll_step(advance=False)

    def _scroll_step(self, advance=True):
        if self.text_image is None:
            return
        w, h = self.device.width, self.device.height
        span = self.text_image.width + SCROLL_GAP
        if advance:
            self.scroll_x = (self.scroll_x + self.scroll_speed * self.scroll_period) % span
        x = int(self.scroll_x)
        frame = Image.new('1', (w, h))
        y = (h - 8) // 2
        frame.paste(self.text_image, (-x, y))
        frame.paste(self.text_image, (span - x, y))      # the start again, after the gap
        self.show(frame)

    def display_bitmap_callback(self, msg: Int8MultiArray):
        """width x height values, row by row: 0 = off, anything else = on."""
        w, h = self.device.width, self.device.height
        if len(msg.data) != w * h:
            self.get_logger().warn(f'LEDMatrix: bitmap has {len(msg.data)} values, expected {w}x{h} = {w * h}.')
            return
        self._stop_scroll()
        frame = Image.new('1', (w, h))
        frame.putdata([1 if v else 0 for v in msg.data])
        self.show(frame)

    def destroy_node(self):
        self._stop_scroll()
        if self.device is not None:
            self.device.clear()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LEDMatrixNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
