import json
import math
import time

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import ColorRGBA, Float32, Float32MultiArray, String, UInt8MultiArray

from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult  # not exported by rclpy.parameter
from xpi_actuators.lib import led_strips
from xpi_actuators.lib.led_effects import MAX_SPEED, LedEffects
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.run import run_node

try:
    import rpi_ws281x
except ImportError:   # not installed, or not a Linux machine
    rpi_ws281x = None
try:
    import spidev
except ImportError:
    spidev = None
try:
    import numpy as np
except ImportError:   # only needed for ~/set_frame
    np = None

FRAME_CHANNELS = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}

discard_strip = led_strips.discard_strip   # kept importable from here


class WS2812DriverNode(Node):
    """
    Addressable LED strips and matrices with the effect library: WS2812/SK6812 (RGB and RGBW,
    rpi_ws281x or SPI) and APA102/SK9822 (SPI). See lib/led_strips.py.

    Matrix mode (matrix_width x matrix_height): effects run in reading order, and ~/set_frame
    shows an image (scaled to the matrix) until frame_timeout passes without a new one.
    max_current_ma dims frames whose estimated supply current is above the limit.
    """

    def __init__(self):
        super().__init__('ws2812_driver_node')

        # 1. Hardware Parameters
        self.declare_parameter('strip_type', 'ws2812', ParameterDescriptor(
            description='ws2812, sk6812_rgbw, ws2812_spi, sk6812_rgbw_spi, apa102 or sk9822'))
        self.declare_parameter('color_order', '', ParameterDescriptor(
            description="Channel order of the chip, e.g. GRB, RGB, BGR; '' = usual for the type"))
        self.declare_parameter('white_mode', 'extract', ParameterDescriptor(
            description="RGBW: 'extract' lights the white LED with the grey part of a color, 'off' never"))
        self.declare_parameter('spi_bus', 0)                # SPI types: /dev/spidev<bus>.<device>
        self.declare_parameter('spi_device', 0)
        self.declare_parameter('spi_speed_hz', 0, ParameterDescriptor(
            description='SPI clock; 0 = usual for the type (APA102 4 MHz, WS2812 over SPI 2.4 MHz)'))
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
        self.declare_parameter('spectrum_topic', '/audio/spectrum', ParameterDescriptor(
            description="Float32MultiArray of bands 0..1 for the equalizer (beat_detector_node); '' = none"))
        self.declare_parameter('text', '', ParameterDescriptor(description='Start text of text_scroll'))
        self.declare_parameter('max_current_ma', 0.0, ParameterDescriptor(
            description='Supply current limit in mA (0 = none); frames above it are dimmed'))
        self.declare_parameter('led_current_ma', 20.0, ParameterDescriptor(
            description='Current of one color channel at full value (WS2812B: about 20 mA)'))
        self.declare_parameter('led_idle_current_ma', 1.0, ParameterDescriptor(
            description='Current of one dark LED (its controller)'))
        self.declare_parameter('matrix_width', 0, ParameterDescriptor(
            description='> 0: the strip is a matrix_width x matrix_height matrix (led_count follows)'))
        self.declare_parameter('matrix_height', 0)
        self.declare_parameter('matrix_start', 'top_left', ParameterDescriptor(
            description='Corner where the data enters: top_left, top_right, bottom_left, bottom_right'))
        self.declare_parameter('matrix_serpentine', True, ParameterDescriptor(
            description='Every second row (column) runs back, as on most panels'))
        self.declare_parameter('matrix_vertical', False, ParameterDescriptor(
            description='The strip runs in columns instead of rows'))
        self.declare_parameter('frame_topic', '~/set_frame', ParameterDescriptor(
            description='sensor_msgs/Image shown on the matrix (e.g. /robot_face/eyes_image)'))
        self.declare_parameter('frame_timeout', 2.0, ParameterDescriptor(
            description='s without a frame before the effect comes back (0 = keep the last frame)'))

        # 2. Effect Parameters (Initial State)
        self.declare_parameter('initial_effect', 'solid', ParameterDescriptor(description='Startup effect name'))
        self.declare_parameter('initial_speed', 1.0, ParameterDescriptor(
            description='Speed multiplier: 1.0 = the normal pace of the effect, 2.0 twice as fast'))
        self.declare_parameter('brightness', 1.0, ParameterDescriptor(
            description='0..1, perceived brightness (applied before gamma); ~/set_brightness at run time'))
        self.declare_parameter('gamma', 2.2, ParameterDescriptor(
            description='Gamma correction of the output (LEDs are linear, eyes are not); 1.0 = off'))
        self.declare_parameter('fire_cooling', 55, ParameterDescriptor(
            description='fire_2012: 0..255, how fast the flames cool (higher = shorter flames); '
                        'can be changed while running (ros2 param set)'))
        self.declare_parameter('fire_sparking', 120, ParameterDescriptor(
            description='fire_2012: 0..255, chance of a new spark per tick (higher = livelier)'))
        self.declare_parameter('transition_time', 0.3, ParameterDescriptor(
            description='s: cross-fade between effects and brightness ramp; 0 = switch at once'))
        self.declare_parameter('initial_color', [0, 0, 0], ParameterDescriptor(description='Initial RGB color [0-255, 0-255, 0-255]'))
        self.declare_parameter('preview_topic', '~/pixels', ParameterDescriptor(
            description='What the LEDs show (r, g, b bytes in strip order, after brightness, '
                        'gamma and the current limit), for led_web_preview; only while someone '
                        "subscribes. '' = off"))
        self.declare_parameter('preview_rate', 15.0, ParameterDescriptor(
            description='Frames per second on preview_topic (at most update_rate)'))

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
        mw = int(self.get_parameter('matrix_width').value)
        mh = int(self.get_parameter('matrix_height').value)
        self.matrix = None
        if mw > 0 or mh > 0:
            self.matrix = led_strips.MatrixLayout(
                mw, mh, self.get_parameter('matrix_start').value,
                bool(self.get_parameter('matrix_serpentine').value),
                bool(self.get_parameter('matrix_vertical').value))
            self.led_count = self.matrix.count
        self.max_current = float(self.get_parameter('max_current_ma').value)
        self.led_current = float(self.get_parameter('led_current_ma').value)
        self.idle_current = float(self.get_parameter('led_idle_current_ma').value)
        if self.max_current < 0 or self.led_current <= 0 or self.idle_current < 0:
            raise ValueError('max_current_ma must be >= 0, led_current_ma > 0, led_idle_current_ma >= 0')
        if 0 < self.max_current <= self.idle_current * self.led_count:
            raise ValueError(f'max_current_ma ({self.max_current}) is not above the idle current of '
                             f'{self.led_count} dark LEDs ({self.idle_current * self.led_count} mA)')
        self.frame_timeout = float(self.get_parameter('frame_timeout').value)
        self.preview_rate = float(self.get_parameter('preview_rate').value)
        if not (math.isfinite(self.preview_rate) and self.preview_rate > 0):
            raise ValueError(f'preview_rate must be > 0 frames/s, not {self.preview_rate}')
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
        self.effect_speed = float(self.get_parameter('initial_speed').value)
        if not math.isfinite(self.effect_speed):
            raise ValueError(f'initial_speed must be a finite number, not {self.effect_speed}')
        ic = list(self.get_parameter('initial_color').value)
        if len(ic) != 3 or not all(isinstance(c, (int, float)) and math.isfinite(c) and 0 <= c <= 255 for c in ic):
            raise ValueError(f'initial_color must be [r, g, b] with values 0..255, not {ic}')
        self.current_color = tuple(int(c) for c in ic)
        self.gamma = float(self.get_parameter('gamma').value)
        if not (math.isfinite(self.gamma) and 0.2 <= self.gamma <= 5.0):
            raise ValueError(f'gamma must be within 0.2..5 (1.0 = off), not {self.gamma}')
        self.transition_time = float(self.get_parameter('transition_time').value)
        if not (math.isfinite(self.transition_time) and self.transition_time >= 0):
            raise ValueError(f'transition_time must be >= 0 s, not {self.transition_time}')
        b = float(self.get_parameter('brightness').value)
        if not (math.isfinite(b) and 0.0 <= b <= 1.0):
            raise ValueError(f'brightness must be within 0..1, not {b}')
        self.brightness = self.brightness_target = b
        self._brightness_from, self._brightness_start = b, 0.0
        self._lut, self._lut_key = None, None
        self._fade_from, self._fade_start = None, 0.0     # cross-fade between effects
        self._effect_frame = None                         # last frame of the effect (before output stage)

        # Initialize Logic
        if self.matrix is not None:             # the 2D effects draw on the matrix
            self.effects_lib = LedEffects(self.led_count, self.matrix.width, self.matrix.height)
        else:
            self.effects_lib = LedEffects(self.led_count)
        self.effects_lib.text = str(self.get_parameter('text').value)[:MAX_TEXT]
        self.spectrum_time = None
        for name in ('fire_cooling', 'fire_sparking'):
            value = self.get_parameter(name).value
            if not _byte(value):
                raise ValueError(f'{name} must be an integer 0..255, not {value}')
            setattr(self.effects_lib, name, int(value))
        self.add_on_set_parameters_callback(self._on_set_parameters)
        
        # Initialize Hardware
        self.strip = self._open_strip()

        # 3. Interfaces
        # Topics
        self.create_subscription(String, '~/set_effect', self.cb_set_effect, 10)
        self.create_subscription(Float32, '~/set_speed', self.cb_set_speed, 10)
        self.create_subscription(ColorRGBA, '~/set_color', self.cb_set_color, 10)
        self.create_subscription(Float32, '~/set_brightness', self.cb_set_brightness, 10)
        self.create_subscription(Float32, '~/set_level', self.cb_set_level, 10)
        self.create_subscription(String, '~/set_text', self.cb_set_text, 10)
        spectrum_topic = self.get_parameter('spectrum_topic').value
        if spectrum_topic:
            self.create_subscription(Float32MultiArray, spectrum_topic, self.cb_spectrum, 5)
        
        # Matrix frames
        self.frame, self.frame_time = None, 0.0
        if self.matrix is not None:
            self.create_subscription(Image, self.get_parameter('frame_topic').value,
                                     self.cb_frame, 2)

        # Estimated supply current, about once per second
        self.current_pub = self.create_publisher(Float32, '~/current_ma', 10)
        self.frames_shown = 0

        # Audio Sync
        beat_topic = self.get_parameter('beat_topic').value
        if beat_topic:
            self.create_subscription(Float32, beat_topic, self.cb_beat, 10)

        # The effect names, latched: what ~/set_effect accepts
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.effects_pub = self.create_publisher(String, '~/available_effects', latched)
        self.effects_pub.publish(String(data=json.dumps(LedEffects.effect_names())))

        # What the strip shows, for led_web_preview: the layout (latched) and the frames
        self.layout_pub = self.create_publisher(String, '~/layout', latched)
        self.layout_pub.publish(String(data=json.dumps(self.layout())))
        self.state_pub = self.create_publisher(String, '~/state', latched)
        self._publish_state()
        preview_topic = self.get_parameter('preview_topic').value
        self.pixels_pub = self.create_publisher(UInt8MultiArray, preview_topic, 2) \
            if preview_topic else None
        self._preview_every = max(1, int(round(self.update_rate / self.preview_rate)))
        
        # Timer
        self.timer = self.create_timer(1.0 / self.update_rate, self.update_loop)
        shape = f'{self.matrix.width}x{self.matrix.height} matrix, ' if self.matrix else ''
        limit = f', limit {self.max_current:g} mA' if self.max_current else ''
        self.get_logger().info(f'WS2812: Ready. {shape}Effect: {self.current_effect}, '
                               f'Speed: {self.effect_speed}{limit}')

    def layout(self):
        """How the LEDs are arranged, for led_web_preview (JSON on ~/layout)."""
        m = self.matrix
        return {
            'count': self.led_count,
            'strip_type': self.strip_type,
            'rgbw': self.strip_type in led_strips.RGBW_TYPES,
            'matrix': None if m is None else {
                'width': m.width, 'height': m.height, 'start': m.start,
                'serpentine': m.serpentine, 'vertical': m.vertical},
            'update_rate': self.update_rate,
        }

    def state(self):
        """What the driver shows now (JSON on ~/state, latched, sent on every change)."""
        return {'effect': self.current_effect, 'speed': self.effect_speed,
                'color': list(self.current_color), 'brightness': self.brightness_target,
                'level': self.effects_lib.level, 'text': self.effects_lib.text}

    def _publish_state(self):
        self.state_pub.publish(String(data=json.dumps(self.state())))

    def _publish_preview(self, pixels):
        if self.pixels_pub is None or (self.frames_shown - 1) % self._preview_every:
            return
        if self.pixels_pub.get_subscription_count() == 0:
            return
        data = bytearray(3 * len(pixels))
        for i, (r, g, b) in enumerate(pixels):
            data[3 * i:3 * i + 3] = bytes((r, g, b))
        self.pixels_pub.publish(UInt8MultiArray(data=bytes(data)))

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
        if self.transition_time > 0 and self._effect_frame is not None:
            self._fade_from, self._fade_start = list(self._effect_frame), time.monotonic()
        # Effects share counters (step grows every frame). Without a reset a long-running
        # effect left a huge step behind, and the next one (meteor_rain shifts the strip
        # `step` times per frame) froze the node for seconds.
        self.effects_lib.reset_state()
        self.get_logger().info(f"Switched effect to: {self.current_effect}")
        self._publish_state()

    def cb_set_speed(self, msg):
        if not math.isfinite(msg.data):
            self.get_logger().warning(f'~/set_speed: {msg.data} ignored, keeping {self.effect_speed:g}',
                                      throttle_duration_sec=5.0)
            return
        if abs(msg.data) > MAX_SPEED:
            self.get_logger().warning(f'~/set_speed: {msg.data:g} limited to {MAX_SPEED:g}',
                                      throttle_duration_sec=5.0)
        self.effect_speed = max(-MAX_SPEED, min(MAX_SPEED, float(msg.data)))
        self._publish_state()

    def _on_set_parameters(self, params):
        """fire_cooling / fire_sparking while running; the rest only at start."""
        for p in params:
            if p.name in ('fire_cooling', 'fire_sparking'):
                if not _byte(p.value):
                    return SetParametersResult(successful=False, reason=f'{p.name}: an integer 0..255')
        for p in params:
            if p.name in ('fire_cooling', 'fire_sparking'):
                setattr(self.effects_lib, p.name, int(p.value))
        return SetParametersResult(successful=True)

    def cb_set_brightness(self, msg):
        """0..1 (perceived; clamped), ramped over transition_time."""
        if not math.isfinite(msg.data):
            self.get_logger().warning(f'~/set_brightness: {msg.data} ignored', throttle_duration_sec=5.0)
            return
        self._brightness_from, self._brightness_start = self.brightness, time.monotonic()
        self.brightness_target = max(0.0, min(1.0, float(msg.data)))
        self._publish_state()

    def cb_set_text(self, msg):
        """Text of text_scroll (Latin, Cyrillic, digits, punctuation; at most MAX_TEXT characters)."""
        self.effects_lib.text = msg.data[:MAX_TEXT]
        self._publish_state()

    def cb_spectrum(self, msg):
        """Bands 0..1 for the equalizer; older than SPECTRUM_TIMEOUT s counts as silence."""
        self.effects_lib.spectrum = [float(v) for v in msg.data[:MAX_BANDS]]
        self.spectrum_time = time.monotonic()

    def cb_set_level(self, msg):
        """0..1 for the level effects (battery_charge)."""
        if not math.isfinite(msg.data):
            self.get_logger().warning(f'~/set_level: {msg.data} ignored', throttle_duration_sec=5.0)
            return
        self.effects_lib.level = max(0.0, min(1.0, float(msg.data)))
        self._publish_state()

    def _ramp(self, now):
        """0..1 progress of a transition that started at `start` (smoothstep)."""
        def k(start):
            if self.transition_time <= 0:
                return 1.0
            x = min(1.0, max(0.0, (now - start) / self.transition_time))
            return x * x * (3 - 2 * x)
        return k

    def _output_stage(self, pixels, now):
        """Cross-fade from the previous effect, then brightness and gamma."""
        k = self._ramp(now)
        if self._fade_from is not None:
            a = k(self._fade_start)
            if a >= 1.0 or len(self._fade_from) != len(pixels):
                self._fade_from = None
            else:
                pixels = [tuple(int(round(p0 + (p1 - p0) * a)) for p0, p1 in zip(old, new))
                          for old, new in zip(self._fade_from, pixels)]
        if self.brightness != self.brightness_target:
            a = k(self._brightness_start)
            self.brightness = self.brightness_target if a >= 1.0 else \
                self._brightness_from + (self.brightness_target - self._brightness_from) * a
        key = (round(self.brightness, 4), self.gamma)
        if key != self._lut_key:
            self._lut_key = key
            self._lut = gamma_table(self.brightness, self.gamma)
        lut = self._lut
        return [(lut[r], lut[g], lut[b]) for r, g, b in pixels]

    def cb_set_color(self, msg):
        """The colour the effects use (r, g, b 0..1; outside that range is clamped). The effect
        stays: setting a colour does not switch to 'solid'."""
        rgb = (msg.r, msg.g, msg.b)
        if not all(math.isfinite(c) for c in rgb):
            self.get_logger().warning(f'~/set_color: ({msg.r}, {msg.g}, {msg.b}) is not a colour, ignored',
                                      throttle_duration_sec=5.0)
            return
        self.current_color = tuple(int(round(max(0.0, min(1.0, c)) * 255)) for c in rgb)
        self._publish_state()

    def _open_strip(self):
        rgbw = self.strip_type in led_strips.RGBW_TYPES
        if self.mock_mode:
            self.get_logger().warn(f'LED strip: Running in MOCK mode ({self.strip_type}).')
            return led_strips.MockStrip(self.led_count, rgbw=rgbw, white_mode=self.white_mode)
        if self.strip_type in led_strips.SPI_TYPES:
            bus, dev = self.get_parameter('spi_bus').value, self.get_parameter('spi_device').value
            speed = int(self.get_parameter('spi_speed_hz').value) or \
                led_strips.DEFAULT_SPI_SPEED[self.strip_type]
            what = f'{self.strip_type.upper()} strip on /dev/spidev{bus}.{dev}'
            onewire = self.strip_type in ('ws2812_spi', 'sk6812_rgbw_spi')
            if onewire:            # refuse before touching SPI: a split frame would latch half of it
                bufsiz = led_strips.spidev_bufsiz()
                size = led_strips.Ws2812SpiStrip.frame_size(self.led_count, rgbw, speed)
                if bufsiz is not None and size > bufsiz:
                    raise ValueError(
                        f'{self.led_count} LEDs need a {size}-byte SPI transfer, the spidev buffer is '
                        f'{bufsiz} bytes: add spidev.bufsiz={1 << (size - 1).bit_length()} to '
                        f'/boot/firmware/cmdline.txt and reboot')
            if spidev is None:
                hardware_unavailable(self, f'{what}: the spidev library is not installed (pip install spidev)')
            try:
                spi = spidev.SpiDev()
                spi.open(bus, dev)
                spi.max_speed_hz = speed
                spi.mode = 0
            except Exception as e:
                hardware_unavailable(self, what, e)
            if onewire:
                strip = led_strips.Ws2812SpiStrip(self.led_count, bus, dev, speed, self.color_order,
                                                  rgbw, self.white_mode, self.led_brightness, spi=spi)
            else:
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

    def cb_frame(self, msg):
        """An image for the matrix: rgb8, bgr8, rgba8, bgra8 or mono8, any size (scaled)."""
        try:
            self.frame = self.image_to_pixels(msg)
        except ValueError as e:
            self.get_logger().warning(f'frame ignored: {e}', throttle_duration_sec=5.0)
            return
        self.frame_time = time.monotonic()

    def image_to_pixels(self, msg):
        if np is None:
            raise ValueError('numpy is not installed')
        ch = FRAME_CHANNELS.get(msg.encoding)
        if ch is None:
            raise ValueError(f"encoding '{msg.encoding}' not supported "
                             f"({', '.join(FRAME_CHANNELS)})")
        h, w = msg.height, msg.width
        if h == 0 or w == 0 or msg.step < w * ch or len(msg.data) < h * msg.step:
            raise ValueError(f'{w}x{h} {msg.encoding} image with step {msg.step} and '
                             f'{len(msg.data)} bytes is inconsistent')
        img = np.frombuffer(bytes(msg.data[:h * msg.step]), np.uint8).reshape(h, msg.step)
        img = img[:, :w * ch].reshape(h, w, ch).astype(np.float32)
        if msg.encoding == 'mono8':
            img = np.repeat(img, 3, axis=2)
        elif msg.encoding.startswith('bgr'):
            img = img[:, :, 2::-1]
        else:
            img = img[:, :, :3]
        # box average onto the matrix (each LED gets the mean of its block; up-scaling repeats)
        mw, mh = self.matrix.width, self.matrix.height
        ys = np.minimum(np.arange(mh + 1) * h // mh, h)
        xs = np.minimum(np.arange(mw + 1) * w // mw, w)
        rows = []
        for j in range(mh):
            y0, y1 = ys[j], max(ys[j + 1], ys[j] + 1)
            row = []
            for i in range(mw):
                x0, x1 = xs[i], max(xs[i + 1], xs[i] + 1)
                r, g, b = img[y0:y1, x0:x1].reshape(-1, 3).mean(axis=0)
                row.append((int(r), int(g), int(b)))
            rows.append(row)
        return self.matrix.to_strip(rows)

    def _frame_active(self):
        if self.frame is None:
            return False
        if self.frame_timeout > 0 and time.monotonic() - self.frame_time > self.frame_timeout:
            self.frame = None
            return False
        return True

    def update_loop(self):
        now = time.monotonic()
        if self.spectrum_time is not None and now - self.spectrum_time > SPECTRUM_TIMEOUT:
            self.effects_lib.spectrum, self.spectrum_time = None, None
        if self.matrix is not None and self._frame_active():
            pixels = self.frame
        else:
            pixels = self.effects_lib.update(self.current_effect, self.current_color, self.effect_speed, now)
            if self.matrix is not None:      # effects run in reading order, not along the snake
                rows = [pixels[y * self.matrix.width:(y + 1) * self.matrix.width]
                        for y in range(self.matrix.height)]
                pixels = self.matrix.to_strip(rows)
            self._effect_frame = pixels
        pixels = self._output_stage(pixels, now)
        wanted = led_strips.estimate_current_ma(pixels, self.led_current, self.idle_current,
                                                 self.led_brightness)
        pixels, current = led_strips.limit_current(
            pixels, self.max_current, self.led_current, self.idle_current, self.led_brightness)
        if current < wanted:
            self.get_logger().info(f'LED frame dimmed: {wanted:.0f} mA estimated, limit '
                                   f'{self.max_current:g} mA', throttle_duration_sec=30.0)
        self.frames_shown += 1
        if self.frames_shown % max(1, int(round(self.update_rate))) == 0:
            self.current_pub.publish(Float32(data=float(current)))
        self._publish_preview(pixels)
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

MAX_TEXT = 500
MAX_BANDS = 128
SPECTRUM_TIMEOUT = 1.0


def _byte(v):
    return isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 255


def gamma_table(brightness, gamma):
    """256 output levels: value * brightness, then gamma (so brightness 0.5 looks half as bright
    and a fade looks even down to black). A non-zero input never maps to 0 at full brightness."""
    table = []
    for v in range(256):
        x = (v / 255.0) * brightness
        out = int(round(255.0 * x ** gamma)) if x > 0 else 0
        if v > 0 and brightness >= 1.0 and out == 0:
            out = 1
        table.append(out)
    return table


def main(args=None):
    return run_node(WS2812DriverNode, args)

if __name__ == '__main__':
    main()