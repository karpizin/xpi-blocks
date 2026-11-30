import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, String, Float32

from rcl_interfaces.msg import ParameterDescriptor  # not exported by rclpy.parameter
from xpi_actuators.lib import led_strips
from xpi_actuators.lib.led_effects import LedEffects
from xpi_commons.hardware import hardware_unavailable

try:
    import rpi_ws281x
except ImportError:   # not installed, or not a Linux machine
    rpi_ws281x = None
try:
    import spidev
except ImportError:
    spidev = None

discard_strip = led_strips.discard_strip   # kept importable from here


class WS2812DriverNode(Node):
    """
    Addressable LED strips with the effect library: WS2812/SK6812 (RGB and RGBW, rpi_ws281x)
    and APA102/SK9822 (SPI). See lib/led_strips.py.
    """

    def __init__(self):
        super().__init__('ws2812_driver_node')

        # 1. Hardware Parameters
        self.declare_parameter('strip_type', 'ws2812', ParameterDescriptor(
            description='ws2812, sk6812_rgbw, apa102 or sk9822'))
        self.declare_parameter('color_order', '', ParameterDescriptor(
            description="Channel order of the chip, e.g. GRB, RGB, BGR; '' = usual for the type"))
        self.declare_parameter('white_mode', 'extract', ParameterDescriptor(
            description="RGBW: 'extract' lights the white LED with the grey part of a color, 'off' never"))
        self.declare_parameter('spi_bus', 0)                # APA102/SK9822: /dev/spidev<bus>.<device>
        self.declare_parameter('spi_device', 0)
        self.declare_parameter('spi_speed_hz', 4000000)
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
        self.strip_type = str(self.get_parameter('strip_type').value).lower()
        if self.strip_type not in led_strips.STRIP_TYPES:
            raise ValueError(f"strip_type must be one of {', '.join(led_strips.STRIP_TYPES)}, "
                             f"not '{self.strip_type}'")
        self.color_order = led_strips.check_color_order(
            self.get_parameter('color_order').value or led_strips.DEFAULT_ORDER[self.strip_type])
        self.white_mode = self.get_parameter('white_mode').value
        if self.white_mode not in led_strips.WHITE_MODES:
            raise ValueError(f"white_mode must be 'extract' or 'off', not '{self.white_mode}'")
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
        self.strip = self._open_strip()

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

    def _open_strip(self):
        rgbw = self.strip_type == 'sk6812_rgbw'
        if self.mock_mode:
            self.get_logger().warn(f'LED strip: Running in MOCK mode ({self.strip_type}).')
            return led_strips.MockStrip(self.led_count, rgbw=rgbw, white_mode=self.white_mode)
        if self.strip_type in ('apa102', 'sk9822'):
            bus, dev = self.get_parameter('spi_bus').value, self.get_parameter('spi_device').value
            what = f'{self.strip_type.upper()} strip on /dev/spidev{bus}.{dev}'
            if spidev is None:
                hardware_unavailable(self, f'{what}: the spidev library is not installed (pip install spidev)')
            try:
                spi = spidev.SpiDev()
                spi.open(bus, dev)
                spi.max_speed_hz = int(self.get_parameter('spi_speed_hz').value)
                spi.mode = 0
            except Exception as e:
                hardware_unavailable(self, what, e)
            strip = led_strips.Apa102Strip(self.led_count, bus, dev, None, self.color_order,
                                           self.led_brightness, spi=spi)
        else:
            what = f'{self.strip_type.upper()} strip on GPIO {self.led_pin}'
            if rpi_ws281x is None:
                hardware_unavailable(
                    self, f'{what}: the rpi_ws281x library is not installed (pip install rpi_ws281x)')
            try:
                strip = led_strips.Ws281xStrip(
                    self.led_count, self.led_pin, self.led_freq_hz, self.led_dma, self.led_invert,
                    self.led_brightness, self.led_channel, self.color_order, rgbw,
                    self.white_mode, lib=rpi_ws281x)
            except Exception as e:
                hardware_unavailable(self, what, e)
        self.get_logger().info(f'LED strip: {self.led_count} x {self.strip_type} ({self.color_order}) - {what}.')
        return strip

    def update_loop(self):
        pixels = self.effects_lib.update(self.current_effect, self.current_color, self.effect_speed)
        try:
            self.strip.show(pixels)
        except OSError as e:     # SPI write failed: report, keep animating
            self.get_logger().error(f'LED strip write failed: {e}', throttle_duration_sec=5.0)

    def destroy_node(self):
        try:
            self.strip.close()
        except Exception as e:  # noqa: BLE001 - the strip is gone already; we are shutting down
            self.get_logger().debug(f'LED strip close: {e}')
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