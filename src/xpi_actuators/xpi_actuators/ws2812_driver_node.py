import atexit
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, String, Float32

from rcl_interfaces.msg import ParameterDescriptor  # not exported by rclpy.parameter
from xpi_actuators.lib.led_effects import LedEffects
from xpi_commons.hardware import hardware_unavailable

try:
    from rpi_ws281x import PixelStrip, Color
except ImportError:   # not installed, or not a Linux machine
    PixelStrip = Color = None


def discard_strip(strip):
    """Free a PixelStrip whose begin() failed, without crashing the interpreter.

    PixelStrip registers an atexit handler that calls ws2811_fini(). On a strip
    that was never initialized (begin() failed: not a Raspberry Pi, unsupported
    board, no access to /dev/mem) that call segfaults and takes the whole
    Python process down at exit. Unregister it and free only the struct.
    """
    atexit.unregister(strip._cleanup)
    leds, strip._leds, strip._channel = getattr(strip, '_leds', None), None, None
    if leds is not None:
        try:
            import _rpi_ws281x as ws
            ws.delete_ws2811_t(leds)
        except Exception:  # noqa: BLE001 - freeing is best effort, we are failing anyway
            pass


class WS2812DriverNode(Node):
    """
    ROS2 Node for controlling WS2812B/NeoPixel addressable LEDs with Effect Library support.
    """

    def __init__(self):
        super().__init__('ws2812_driver_node')

        # 1. Hardware Parameters
        self.declare_parameter('led_count', 30, ParameterDescriptor(description='Number of LED pixels'))
        self.declare_parameter('led_pin', 18, ParameterDescriptor(description='GPIO pin (PWM/PCM)'))
        self.declare_parameter('led_freq_hz', 800000)
        self.declare_parameter('led_dma', 10)
        self.declare_parameter('led_brightness', 255)
        self.declare_parameter('led_invert', False)
        self.declare_parameter('led_channel', 0)
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('update_rate', 30.0)
        self.declare_parameter('beat_topic', '/audio/beat')   # beat_detector_node; '' = no audio sync

        # 2. Effect Parameters (Initial State)
        self.declare_parameter('initial_effect', 'solid', ParameterDescriptor(description='Startup effect name'))
        self.declare_parameter('initial_speed', 1.0, ParameterDescriptor(description='Effect speed'))
        self.declare_parameter('initial_color', [0, 0, 0], ParameterDescriptor(description='Initial RGB color [0-255, 0-255, 0-255]'))

        # Read Params
        self.led_count = self.get_parameter('led_count').value
        self.led_pin = self.get_parameter('led_pin').value
        self.led_freq_hz = self.get_parameter('led_freq_hz').value
        self.led_dma = self.get_parameter('led_dma').value
        self.led_brightness = self.get_parameter('led_brightness').value
        self.led_invert = self.get_parameter('led_invert').value
        self.led_channel = self.get_parameter('led_channel').value
        self.mock_mode = self.get_parameter('mock_hardware').value
        self.update_rate = self.get_parameter('update_rate').value

        # Effect State
        self.current_effect = self.get_parameter('initial_effect').value
        if not LedEffects.has_effect(self.current_effect):
            raise ValueError(f"initial_effect '{self.current_effect}' does not exist; "
                             f"effects: {', '.join(LedEffects.effect_names())}")
        self.effect_speed = self.get_parameter('initial_speed').value
        ic = self.get_parameter('initial_color').value
        self.current_color = (ic[0], ic[1], ic[2])

        # Initialize Logic
        self.effects_lib = LedEffects(self.led_count)
        
        # Initialize Hardware
        self.strip = None
        if not self.mock_mode:
            if PixelStrip is None:
                hardware_unavailable(
                    self, 'WS2812 LED strip: the rpi_ws281x library is not installed '
                    '(pip install rpi_ws281x)')
            strip = PixelStrip(
                self.led_count,
                self.led_pin,
                self.led_freq_hz,
                self.led_dma,
                self.led_invert,
                self.led_brightness,
                self.led_channel
            )
            try:
                strip.begin()
            except Exception as e:
                discard_strip(strip)
                hardware_unavailable(self, f'WS2812 LED strip on GPIO {self.led_pin}', e)
            self.strip = strip
            self.get_logger().info(f'WS2812: Initialized {self.led_count} LEDs on GPIO {self.led_pin}.')

        if self.mock_mode:
            self.get_logger().warn('WS2812: Running in MOCK mode.')

        # 3. Interfaces
        # Topics
        self.create_subscription(String, '~/set_effect', self.cb_set_effect, 10)
        self.create_subscription(Float32, '~/set_speed', self.cb_set_speed, 10)
        self.create_subscription(ColorRGBA, '~/set_color', self.cb_set_color, 10)
        
        # Audio Sync
        beat_topic = self.get_parameter('beat_topic').value
        if beat_topic:
            self.create_subscription(Float32, beat_topic, self.cb_beat, 10)

        # The effect names, latched: what ~/set_effect accepts
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.effects_pub = self.create_publisher(String, '~/available_effects', latched)
        self.effects_pub.publish(String(data=json.dumps(LedEffects.effect_names())))
        
        # Timer
        self.timer = self.create_timer(1.0 / self.update_rate, self.update_loop)
        self.get_logger().info(f'WS2812: Ready. Effect: {self.current_effect}, Speed: {self.effect_speed}')

    def cb_beat(self, msg):
        """External trigger from audio analyzer."""
        # msg.data is the confidence or intensity
        if hasattr(self.effects_lib, 'trigger_beat'):
            self.effects_lib.trigger_beat(intensity=msg.data)

    def cb_set_effect(self, msg):
        if msg.data == self.current_effect:
            return  # same effect again: keep its animation running
        if not self.effects_lib.has_effect(msg.data):
            self.get_logger().warn(f"Unknown effect '{msg.data}', keeping '{self.current_effect}' "
                                   f"(the names are on {self.effects_pub.topic_name})")
            return
        self.current_effect = msg.data
        # Effects share counters (step grows every frame). Without a reset a long-running
        # effect left a huge step behind, and the next one (meteor_rain shifts the strip
        # `step` times per frame) froze the node for seconds.
        self.effects_lib.reset_state()
        self.get_logger().info(f"Switched effect to: {self.current_effect}")

    def cb_set_speed(self, msg):
        self.effect_speed = msg.data

    def cb_set_color(self, msg):
        # Setting a solid color implies switching to 'solid' effect or 'blink' etc base color
        # We update the stored color. If the current effect uses it, it will change.
        # If we want to force 'solid' mode on color set:
        self.current_color = (int(msg.r * 255), int(msg.g * 255), int(msg.b * 255))
        # Optional: Force solid effect if user sets color manually?
        # self.current_effect = 'solid' 

    def update_loop(self):
        # 1. Calculate next frame
        pixels = self.effects_lib.update(self.current_effect, self.current_color, self.effect_speed)
        
        # 2. Render
        if not self.mock_mode and self.strip:
            for i, (r, g, b) in enumerate(pixels):
                # Optimize: Check if changed? RPi_WS281x handles it reasonably well.
                # rpi_ws281x expects Color(r,g,b)
                self.strip.setPixelColor(i, Color(r, g, b))
            self.strip.show()
        
    def destroy_node(self):
        if not self.mock_mode and self.strip:
            for i in range(self.strip.numPixels()):
                self.strip.setPixelColor(i, Color(0,0,0))
            self.strip.show()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = WS2812DriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()