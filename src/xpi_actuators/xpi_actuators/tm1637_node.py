"""TM1637 4/6-digit 7-segment display: text (scrolling when long), numbers with a decimal point,
a clock, raw segments, brightness.

Formatting is done here (lib/segment_text.py); the tm1637 library only writes the segment bytes.
Most TM1637 modules come in two kinds (``display_type``):

* ``clock``: a colon between the 2nd and 3rd digit (bit 0x80 of the 2nd digit), no decimal points;
* ``decimal``: a decimal point after every digit (bit 0x80 of each digit), no colon.

Six-digit modules often wire the digits in another order; ``digit_map`` lists, for each position
from the left, the digit index the module uses (e.g. [2, 1, 0, 5, 4, 3]).
"""
import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, String, UInt8, UInt8MultiArray

from xpi_actuators.lib import segment_text as st
from xpi_commons.hardware import hardware_unavailable

try:
    import tm1637
except (ImportError, RuntimeError):
    # not installed, or RPi.GPIO refusing to load off a Pi: mock mode still works
    tm1637 = None


class MockTM1637:
    """Stand-in display: keeps the last segment bytes and brightness."""

    def __init__(self, clk, dio, brightness=7):
        self.clk, self.dio = clk, dio
        self._brightness = brightness
        self.segments = []

    def write(self, segments, pos=0):
        self.segments = list(segments)

    def brightness(self, val=None):
        if val is not None:
            self._brightness = val
        return self._brightness


class TM1637Node(Node):
    def __init__(self, display=None):
        super().__init__('tm1637_node')

        self.declare_parameter('clk_pin', 23)        # GPIO pin for CLK.
        self.declare_parameter('dio_pin', 24)        # GPIO pin for DIO.
        self.declare_parameter('brightness', 7)      # Brightness (0-7).
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('display_digits', 4)  # 4 or 6.
        self.declare_parameter('display_type', 'clock')   # clock (colon) or decimal (points)
        self.declare_parameter('digit_map', [-1])    # [-1] = left to right as wired
        self.declare_parameter('scroll_speed', 3.0)  # digits per second for long text
        self.declare_parameter('clock_24h', True)
        self.declare_parameter('clock_at_start', False)
        self.declare_parameter('default_text', '----')

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.digits = int(p('display_digits'))
        if self.digits not in (4, 6):
            raise ValueError(f'display_digits must be 4 or 6, got {self.digits}')
        self.display_type = p('display_type')
        if self.display_type not in ('clock', 'decimal'):
            raise ValueError(f"display_type must be 'clock' or 'decimal', not '{self.display_type}'")
        digit_map = [int(i) for i in p('digit_map')]
        self.digit_map = None if digit_map == [-1] else digit_map
        if self.digit_map is not None and sorted(self.digit_map) != list(range(self.digits)):
            raise ValueError(f'digit_map must be a permutation of 0..{self.digits - 1}, not {digit_map}')
        brightness = int(p('brightness'))
        if not 0 <= brightness <= 7:
            raise ValueError(f'brightness must be 0..7, not {brightness}')
        self.scroll_period = 1.0 / max(0.5, float(p('scroll_speed')))
        self.clock_24h = bool(p('clock_24h'))

        if display is None and p('mock_hardware'):
            display = MockTM1637(p('clk_pin'), p('dio_pin'), brightness)
            self.get_logger().warn('TM1637: Running in MOCK mode. No real display will be controlled.')
        elif display is None:
            try:
                if tm1637 is None:
                    raise ImportError('the tm1637 package is not installed (pip install raspberrypi-tm1637)')
                display = tm1637.TM1637(clk=p('clk_pin'), dio=p('dio_pin'), brightness=brightness)
            except Exception as e:
                hardware_unavailable(self, f"TM1637 display on CLK GPIO {p('clk_pin')}, DIO GPIO {p('dio_pin')}", e)
            self.get_logger().info(f"TM1637: {self.digits} digits on CLK:{p('clk_pin')}, DIO:{p('dio_pin')}.")
        self.display = display
        self.display.brightness(brightness)

        self.timer = None          # scrolling or clock
        self.scroller = None
        self.clock_tick = False

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(String, '~/display_text', self.display_text_callback, qos)
        self.create_subscription(Float64, '~/display_number', self.display_number_callback, qos)
        self.create_subscription(Bool, '~/show_clock', self.show_clock_callback, qos)
        self.create_subscription(UInt8MultiArray, '~/display_raw', self.display_raw_callback, qos)
        self.create_subscription(UInt8, '~/set_brightness', self.set_brightness_callback, qos)

        if p('clock_at_start'):
            self.show_clock_callback(Bool(data=True))
        else:
            self.display_text_callback(String(data=p('default_text')))

    # --- rendering ---------------------------------------------------------------------------

    def segment_bytes(self, cs):
        """Exactly `digits` cells -> the bytes for the module."""
        out = []
        for i, c in enumerate(cs):
            b = st.seg7(c.char)
            if self.display_type == 'decimal' and c.dp:
                b |= 0x80
            if self.display_type == 'clock' and i == 1 and c.colon:
                b |= 0x80
            out.append(b)
        if self.digit_map is not None:
            mapped = [0] * self.digits
            for pos, b in enumerate(out):
                mapped[self.digit_map[pos]] = b
            out = mapped
        return out

    def show_cells(self, cs, align='left'):
        self.display.write(self.segment_bytes(st.fit(cs, self.digits, align)))

    def _stop(self):
        if self.timer is not None:
            self.destroy_timer(self.timer)
            self.timer = None
        self.scroller = None

    # --- inputs ------------------------------------------------------------------------------

    def display_text_callback(self, msg: String):
        """Text that fits is shown left-aligned; longer text scrolls (scroll_speed)."""
        self._stop()
        bad = st.unknown_chars(msg.data, lambda ch: st.seg7(ch) or ch == ' ')
        if bad:
            self.get_logger().warn(f"TM1637: cannot show {''.join(bad)!r}; shown as blanks")
        cs = st.cells(msg.data)
        if len(cs) <= self.digits:
            self.show_cells(cs)
            return
        self.scroller = st.Scroller(cs, self.digits, gap=self.digits // 2 + 1)
        self.show_cells(self.scroller.window())
        self.timer = self.create_timer(self.scroll_period, lambda: self.show_cells(self.scroller.step()))

    def display_number_callback(self, msg: Float64):
        """A number, right-aligned, with as many decimals as fit ('----' when too large)."""
        self._stop()
        text = st.format_number(msg.data, self.digits, decimal_point=self.display_type == 'decimal')
        if text is None:
            self.get_logger().warn(f'TM1637: {msg.data} does not fit on {self.digits} digits')
            text = '-' * self.digits
        self.show_cells(st.cells(text), align='right')

    def show_clock_callback(self, msg: Bool):
        """Local time (the container's TZ), colon blinking each second."""
        self._stop()
        if not msg.data:
            self.show_cells([])
            return
        self._clock_step()
        self.timer = self.create_timer(0.5, self._clock_step)

    def _clock_step(self):
        self.clock_tick = not self.clock_tick
        now = datetime.datetime.now()
        sep_on = self.clock_tick     # the separator blinks: on half a second, off half
        text = st.format_clock(now, self.digits, self.clock_24h,
                               colon=self.display_type == 'clock' and sep_on,
                               decimal_point=self.display_type == 'decimal' and sep_on)
        self.show_cells(st.cells(text), align='right')

    def display_raw_callback(self, msg: UInt8MultiArray):
        """Segment bytes as the module takes them (bit 0x80: colon or decimal point)."""
        self._stop()
        data = list(msg.data)[:self.digits]
        self.display.write(data + [0] * (self.digits - len(data)))

    def set_brightness_callback(self, msg: UInt8):
        self.display.brightness(min(max(0, msg.data), 7))

    def destroy_node(self):
        self._stop()
        if self.display is not None:
            self.display.write([0] * self.digits)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TM1637Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
