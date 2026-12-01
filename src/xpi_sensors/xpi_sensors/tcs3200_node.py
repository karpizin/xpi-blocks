"""TCS3200 / GY-31 colour sensor: a light-to-frequency converter behind four colour filters.

The output frequency is counted on a GPIO for each filter in turn. Measuring takes about
4 x (settle_time + sample_duration) and runs in its own thread, so the node's executor
stays free. The chip's output divider (S0/S1) defaults to 2 %: at full scale the sensor
emits up to ~600 kHz, 20 % of that (120 kHz) is more than Python GPIO callbacks can count,
2 % (~12 kHz) is not.

Topics:
  ~/color             std_msgs/ColorRGBA        R, G, B relative to the clear channel
  ~/raw_frequencies   std_msgs/Int32MultiArray  [R, G, B, clear] in Hz (at the chip output)
"""
import random
import threading
import time

import rclpy
from gpiozero import Device, DigitalInputDevice, DigitalOutputDevice
from gpiozero.pins.mock import MockFactory, MockPWMPin
from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import ColorRGBA, Int32MultiArray

# S0, S1 for each output scaling (%)
SCALING = {2: (False, True), 20: (True, False), 100: (True, True)}
# S2, S3 per filter, in the order published: red, green, blue, clear
FILTERS = (('red', False, False), ('green', True, True), ('blue', False, True), ('clear', True, False))


class TCS3200Node(SensorNode):

    def __init__(self):
        super().__init__('tcs3200_node')
        self.declare_parameter('s0_pin', 23)
        self.declare_parameter('s1_pin', 24)
        self.declare_parameter('s2_pin', 25)
        self.declare_parameter('s3_pin', 8)
        self.declare_parameter('out_pin', 7)
        self.declare_parameter('led_pin', 12)
        self.declare_parameter('frequency_scaling', 2)    # % of the full output frequency: 2, 20 or 100
        self.declare_parameter('sample_duration', 0.1)    # s per filter
        self.declare_parameter('settle_time', 0.005)      # s after switching the filter
        self.declare_parameter('publish_rate', 2.0)       # Hz (at most 1 / (4 x (settle + sample)))
        self.declare_parameter('mock_hardware', False)

        g = self.get_parameter
        scaling = int(g('frequency_scaling').value)
        if scaling not in SCALING:
            raise ValueError(f'frequency_scaling must be 2, 20 or 100, not {scaling}')
        self.sample_duration = float(g('sample_duration').value)
        self.settle_time = float(g('settle_time').value)
        self.period = 1.0 / float(g('publish_rate').value)
        self.mock_mode = bool(g('mock_hardware').value)

        if self.mock_mode:
            Device.pin_factory = MockFactory(pin_class=MockPWMPin)
            self.get_logger().warn('TCS3200: MOCK mode, publishing simulated frequencies')

        self.s0 = DigitalOutputDevice(g('s0_pin').value)
        self.s1 = DigitalOutputDevice(g('s1_pin').value)
        self.s2 = DigitalOutputDevice(g('s2_pin').value)
        self.s3 = DigitalOutputDevice(g('s3_pin').value)
        self.led = DigitalOutputDevice(g('led_pin').value)
        self.out = DigitalInputDevice(g('out_pin').value)
        self.s0.value, self.s1.value = SCALING[scaling]
        self.led.on()

        # Only the GPIO callback thread writes the counter; the measuring thread takes the
        # difference over a window, so no reset races with an increment.
        self.pulse_count = 0
        self.out.when_activated = self._count_pulse

        self.color_pub = self.create_publisher(ColorRGBA, '~/color', 10)
        self.freq_pub = self.create_publisher(Int32MultiArray, '~/raw_frequencies', 10)

        self._running = True
        self._thread = threading.Thread(target=self._measure_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(
            f'TCS3200: {scaling} % output scaling, {self.sample_duration * 1000:.0f} ms per filter')

    def _count_pulse(self):
        self.pulse_count += 1

    def _measure(self, s2, s3):
        """Output frequency (Hz) with one filter selected."""
        self.s2.value, self.s3.value = s2, s3
        time.sleep(self.settle_time)
        start_count, start = self.pulse_count, time.monotonic()
        time.sleep(self.sample_duration)
        count, elapsed = self.pulse_count - start_count, time.monotonic() - start
        return int(round(count / elapsed)) if elapsed > 0 else 0

    def _simulated(self):
        base = {'red': 1200, 'green': 900, 'blue': 700, 'clear': 2600}
        return [int(base[name] * random.uniform(0.97, 1.03)) for name, _, _ in FILTERS]

    def _measure_loop(self):
        next_t = time.monotonic()
        while self._running:
            try:
                if self.mock_mode:
                    time.sleep(4 * (self.settle_time + self.sample_duration))
                    freqs = self._simulated()
                else:
                    freqs = [self._measure(s2, s3) for _, s2, s3 in FILTERS]
                self._publish(freqs)
            except Exception as e:  # noqa: BLE001 - keep measuring, report the error
                self.get_logger().error(f'TCS3200 error: {e}', throttle_duration_sec=5.0)
            next_t += self.period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()   # measuring takes longer than the period

    def _publish(self, freqs):
        r, g, b, c = freqs
        self.freq_pub.publish(Int32MultiArray(data=[r, g, b, c]))
        color = ColorRGBA()
        if c > 0:
            color.r = min(1.0, r / c)
            color.g = min(1.0, g / c)
            color.b = min(1.0, b / c)
            color.a = 1.0
        self.color_pub.publish(color)

    def destroy_node(self):
        self._running = False
        self._thread.join(timeout=2.0)
        self.led.off()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TCS3200Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
