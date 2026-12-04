#!/usr/bin/env python3
"""HT16K33 LED backpacks (Adafruit and compatible) on I2C: 7- and 14-segment displays,
8x8 / 16x8 / bicolor matrices, the 24-bar bicolor bargraph.

``device``:
  * ``seg7x4``     0.56" 4-digit 7-segment with colon (also chained: several ``addresses``)
  * ``bigseg7x4``  1.2" 4-digit 7-segment (colon, AM/PM dot)
  * ``seg14x4``    4-character 14-segment alphanumeric (chained: 8, 12, ... characters)
  * ``matrix8x8``, ``matrix16x8``, ``matrix8x8x2`` (bicolor) matrices
  * ``bargraph24`` 24-bar bicolor bargraph

Segment displays: ``~/display_text`` (scrolls when long; ``.`` and ``:`` as on the display),
``~/display_number``, ``~/show_clock``. Matrices and bargraph: ``~/display_bitmap``, plus
``~/display_image`` (matrices) and ``~/set_level`` (bargraph). All: ``~/set_brightness`` (0-15),
``~/set_blink`` (0 = off, 1 = 2 Hz, 2 = 1 Hz, 3 = 0.5 Hz).
"""
import datetime

import numpy as np
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, Float64, Int8MultiArray, String, UInt8

from xpi_actuators.lib import segment_text as st
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.numeric import clamp_finite
from xpi_commons.run import run_node

SEGMENT_DEVICES = ('seg7x4', 'bigseg7x4', 'seg14x4')
MATRIX_SIZES = {'matrix8x8': (8, 8), 'matrix16x8': (16, 8), 'matrix8x8x2': (8, 8)}
DEVICES = SEGMENT_DEVICES + tuple(MATRIX_SIZES) + ('bargraph24',)
LED_OFF, LED_RED, LED_GREEN, LED_YELLOW = 0, 1, 2, 3


def open_device(kind, i2c, addresses):
    """The adafruit_ht16k33 object for a device kind (auto_write off: one show() per frame)."""
    addr = addresses[0] if len(addresses) == 1 else list(addresses)
    if kind in SEGMENT_DEVICES:
        from adafruit_ht16k33 import segments
        cls = {'seg7x4': segments.Seg7x4, 'bigseg7x4': segments.BigSeg7x4, 'seg14x4': segments.Seg14x4}[kind]
    elif kind == 'bargraph24':
        from adafruit_ht16k33.bargraph import Bicolor24 as cls
    else:
        from adafruit_ht16k33 import matrix
        cls = {'matrix8x8': matrix.Matrix8x8, 'matrix16x8': matrix.Matrix16x8,
               'matrix8x8x2': matrix.Matrix8x8x2}[kind]
    return cls(i2c, address=addr, auto_write=False)


class MockHT16K33:
    """Records what the node draws: per-digit raw bits / characters, pixels, bars."""

    def __init__(self, kind, chars):
        self.kind, self.chars = kind, chars
        self.raw = [0] * chars
        self.text = [' '] * chars
        self.dots = [False] * chars
        self.colon = False
        self.colons = [False, False]
        self.pixels = {}
        self.bars = [0] * 24
        self.brightness, self.blink_rate, self.shows = 1.0, 0, 0

    def set_digit_raw(self, i, bits):
        self.raw[i] = bits

    def __setitem__(self, key, value):
        if isinstance(key, tuple):
            self.pixels[key] = value
        elif self.kind == 'bargraph24':
            self.bars[key] = value
        elif value == '.':
            self.dots[key] = True
        else:
            self.text[key] = value
            self.dots[key] = False

    def pixel(self, x, y, color=None):
        self.pixels[(x, y)] = color

    def fill(self, color):
        self.raw = [0] * self.chars
        self.text = [' '] * self.chars
        self.dots = [False] * self.chars
        self.pixels = {}
        self.bars = [color] * 24

    def show(self):
        self.shows += 1


class HT16K33Node(Node):
    def __init__(self, device=None):
        super().__init__('ht16k33_node')

        self.declare_parameter('device', 'seg7x4')
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('addresses', [0x70])      # several = chained displays, left to right
        self.declare_parameter('brightness', 15)          # 0..15
        self.declare_parameter('scroll_speed', 3.0)       # characters per second for long text
        self.declare_parameter('clock_24h', True)
        self.declare_parameter('clock_at_start', False)
        self.declare_parameter('default_text', '')
        self.declare_parameter('on_color', LED_GREEN)     # bicolor matrix: color of lit pixels (1-3)
        self.declare_parameter('mock_hardware', False)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.kind = p('device')
        if self.kind not in DEVICES:
            raise ValueError(f"device must be one of {', '.join(DEVICES)}, not '{self.kind}'")
        self.addresses = [int(a) for a in p('addresses')]
        if not self.addresses or any(not 0x70 <= a <= 0x77 for a in self.addresses):
            raise ValueError(f'addresses must be I2C addresses 0x70..0x77, not {self.addresses}')
        if self.kind not in SEGMENT_DEVICES and len(self.addresses) > 1:
            raise ValueError(f'only segment displays can be chained; {self.kind} takes one address')
        self.on_color = int(p('on_color'))
        if self.on_color not in (LED_RED, LED_GREEN, LED_YELLOW):
            raise ValueError('on_color must be 1 (red), 2 (green) or 3 (yellow)')
        self.chars = 4 * len(self.addresses)
        self.scroll_period = 1.0 / max(0.5, float(p('scroll_speed')))
        self.clock_24h = bool(p('clock_24h'))

        bus = int(p('i2c_bus'))
        where = ', '.join(f'0x{a:02X}' for a in self.addresses)
        if device is None and p('mock_hardware'):
            device = MockHT16K33(self.kind, self.chars)
            self.get_logger().warn(f'HT16K33: Running in MOCK mode ({self.kind}).')
        elif device is None:
            try:
                from xpi_commons.i2c_helper import blinka_i2c
                device = open_device(self.kind, blinka_i2c(bus), self.addresses)
            except Exception as e:
                hardware_unavailable(self, f'HT16K33 {self.kind} at {where} on I2C bus {bus}', e)
            self.get_logger().info(f'HT16K33: {self.kind} at {where} on I2C bus {bus}.')
        self.device = device
        self.set_brightness(p('brightness'))

        self.timer = None
        self.scroller = None
        self.clock_tick = False

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        sub = lambda t, topic, cb: self.create_subscription(t, topic, cb, qos)  # noqa: E731
        sub(UInt8, '~/set_brightness', lambda m: self.set_brightness(m.data))
        sub(UInt8, '~/set_blink', self.set_blink_callback)
        if self.kind in SEGMENT_DEVICES:
            sub(String, '~/display_text', self.display_text_callback)
            sub(Float64, '~/display_number', self.display_number_callback)
            sub(Bool, '~/show_clock', self.show_clock_callback)
            if p('clock_at_start'):
                self.show_clock_callback(Bool(data=True))
            else:
                self.display_text_callback(String(data=p('default_text')))
        else:
            sub(Int8MultiArray, '~/display_bitmap', self.display_bitmap_callback)
            if self.kind == 'bargraph24':
                sub(Float32, '~/set_level', self.set_level_callback)
            else:
                sub(Image, '~/display_image', self.display_image_callback)
            self.device.fill(0)
            self.device.show()

    # --- common ------------------------------------------------------------------------------

    def set_brightness(self, level):
        level = max(0, min(15, int(level)))
        self.device.brightness = level / 15.0      # the library takes 0.0-1.0 in 16 steps

    def set_blink_callback(self, msg):
        self.device.blink_rate = max(0, min(3, int(msg.data)))

    def _stop(self):
        if self.timer is not None:
            self.destroy_timer(self.timer)
            self.timer = None
        self.scroller = None

    # --- segment displays --------------------------------------------------------------------

    def _known(self, ch):
        if self.kind == 'seg14x4':
            return 32 <= ord(ch) <= 127
        return bool(st.seg7(ch)) or ch == ' '

    def show_cells(self, cs, align='left'):
        cs = st.fit(cs, self.chars, align)
        if self.kind == 'seg14x4':
            for i, c in enumerate(cs):
                self.device[i] = c.char if 32 <= ord(c.char) <= 127 else ' '
                if c.dp:
                    self.device[i] = '.'      # the library's way to light a decimal point
        else:
            for i, c in enumerate(cs):
                self.device.set_digit_raw(i, st.seg7(c.char) | (0x80 if c.dp else 0))
            # the colon sits between the 2nd and 3rd digit of the first display
            if self.kind == 'bigseg7x4':
                self.device.colons[0] = bool(cs[1].colon)     # BigSeg7x4: colons[0] is the centre
            else:
                self.device.colon = bool(cs[1].colon)
        self.device.show()

    def display_text_callback(self, msg):
        self._stop()
        bad = st.unknown_chars(msg.data, self._known)
        if bad:
            self.get_logger().warn(f"HT16K33: cannot show {''.join(bad)!r}; shown as blanks")
        cs = st.cells(msg.data)
        if len(cs) <= self.chars:
            self.show_cells(cs)
            return
        self.scroller = st.Scroller(cs, self.chars, gap=self.chars // 2 + 1)
        self.show_cells(self.scroller.window())
        self.timer = self.create_timer(self.scroll_period, lambda: self.show_cells(self.scroller.step()))

    def display_number_callback(self, msg):
        self._stop()
        text = st.format_number(msg.data, self.chars)
        if text is None:
            self.get_logger().warn(f'HT16K33: {msg.data} does not fit on {self.chars} digits')
            text = '-' * self.chars
        self.show_cells(st.cells(text), align='right')

    def show_clock_callback(self, msg):
        self._stop()
        if not msg.data:
            self.show_cells([])
            return
        self._clock_step()
        self.timer = self.create_timer(0.5, self._clock_step)

    def _clock_step(self):
        self.clock_tick = not self.clock_tick
        has_colon = self.kind != 'seg14x4'
        text = st.format_clock(datetime.datetime.now(), 4, self.clock_24h,
                               colon=has_colon and self.clock_tick,
                               decimal_point=not has_colon and self.clock_tick)
        self.show_cells(st.cells(text), align='right')

    # --- matrices and bargraph ---------------------------------------------------------------

    def _size(self):
        return MATRIX_SIZES.get(self.kind, (24, 1))

    def display_bitmap_callback(self, msg):
        """Matrices: width*height values row by row (0 off, bicolor 1 red 2 green 3 yellow,
        mono: non-zero = on). Bargraph: 24 values (0-3)."""
        w, h = self._size()
        if len(msg.data) != w * h:
            self.get_logger().warn(f'HT16K33: bitmap has {len(msg.data)} values, expected {w}x{h} = {w * h}')
            return
        if self.kind == 'bargraph24':
            for i, v in enumerate(msg.data):
                self.device[i] = max(0, min(3, int(v)))
        else:
            bicolor = self.kind == 'matrix8x8x2'
            for i, v in enumerate(msg.data):
                v = max(0, min(3, int(v))) if bicolor else bool(v)
                self.device.pixel(i % w, i // w, v)
        self.device.show()

    def display_image_callback(self, msg):
        """Any mono8/rgb8/bgr8 image, resized to the matrix, lit where brighter than half."""
        w, h = self._size()
        if msg.encoding not in ('mono8', 'rgb8', 'bgr8'):
            self.get_logger().warn(f"HT16K33: image encoding '{msg.encoding}' not supported (mono8, rgb8, bgr8)")
            return
        ch = 1 if msg.encoding == 'mono8' else 3
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
        img = img[:, :msg.width * ch].reshape(msg.height, msg.width, ch).mean(axis=2)
        # nearest-pixel area mean down to the matrix size
        ys = np.linspace(0, msg.height, h + 1).astype(int)
        xs = np.linspace(0, msg.width, w + 1).astype(int)
        lit = self.on_color if self.kind == 'matrix8x8x2' else True
        for y in range(h):
            for x in range(w):
                block = img[ys[y]:max(ys[y + 1], ys[y] + 1), xs[x]:max(xs[x + 1], xs[x] + 1)]
                self.device.pixel(x, y, lit if block.mean() >= 128 else (0 if self.kind == 'matrix8x8x2' else False))
        self.device.show()

    def set_level_callback(self, msg):
        """Bargraph 0.0-1.0: green, then yellow from 60 %, red from 85 %."""
        level = clamp_finite(msg.data, 0.0, 1.0)
        if level is None:
            self.get_logger().warning(f'HT16K33: ignoring non-finite ~/set_level value {msg.data}',
                                      throttle_duration_sec=5.0)
            return
        n = round(level * 24)
        for i in range(24):
            color = LED_GREEN if i < 15 else (LED_YELLOW if i < 20 else LED_RED)
            self.device[i] = color if i < n else LED_OFF
        self.device.show()

    def destroy_node(self):
        self._stop()
        if self.device is not None:
            try:
                self.device.fill(0)
                self.device.show()
            except OSError as e:
                self.get_logger().debug(f'HT16K33 clear at shutdown: {e}')
        super().destroy_node()


def main(args=None):
    return run_node(HT16K33Node, args)


if __name__ == '__main__':
    main()
