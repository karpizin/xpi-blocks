import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
import serial
import time
import math
from xpi_commons.hardware import hardware_unavailable

SBUS_STARTBYTE = 0x0F
SBUS_FRAME_SIZE = 25   # start byte, 22 bytes of 16 x 11-bit channels, flags, end byte
SBUS_ENDBYTES = (0x00, 0x04, 0x14, 0x24, 0x34)   # SBUS, and SBUS2 telemetry slots
SBUS_NUM_CHANNELS = 16


def parse_sbus(buf):
    """Takes complete SBUS frames off the front of ``buf`` (a bytearray, modified in place).

    Returns the frames found, in order. Resynchronizes on garbage: a candidate frame must
    start with 0x0F and end with a valid end byte, otherwise the search goes on one byte later.
    Incomplete data stays in ``buf`` for the next call.
    """
    frames = []
    i = 0
    while True:
        start = buf.find(SBUS_STARTBYTE, i)
        if start < 0:
            i = len(buf)
            break
        if len(buf) - start < SBUS_FRAME_SIZE:
            i = start
            break
        frame = buf[start:start + SBUS_FRAME_SIZE]
        if frame[-1] in SBUS_ENDBYTES:
            frames.append(bytes(frame))
            i = start + SBUS_FRAME_SIZE
        else:
            i = start + 1   # 0x0F inside channel data, not a frame start
    del buf[:i]
    return frames


def decode_sbus(frame, invert=False):
    """(16 raw channel values, failsafe, frame_lost) from one 25-byte frame."""
    data = frame[1:23]
    if invert:
        data = bytes(~b & 0xFF for b in data)
    bits = int.from_bytes(data, 'little')
    channels = [(bits >> (11 * ch)) & 0x07FF for ch in range(SBUS_NUM_CHANNELS)]
    flags = frame[23]
    return channels, bool(flags & 0x08), bool(flags & 0x04)


class SbusReceiverNode(Node):
    """
    ROS2 Node for receiving SBUS data via UART and publishing it as sensor_msgs/Joy.
    """

    def __init__(self):
        super().__init__('sbus_receiver_node')

        # 1. Declare Parameters
        self.declare_parameter('uart_port', '/dev/ttyS0')
        self.declare_parameter('baud_rate', 100000) # SBUS standard baud rate
        self.declare_parameter('publish_rate', 50.0) # Hz, SBUS is ~10ms frame rate
        self.declare_parameter('mock_hardware', False) # For testing without real UART
        self.declare_parameter('invert_sbus', False) # Some SBUS inverters exist
        # In failsafe the receiver outputs its failsafe positions (often "hold last"):
        # by default nothing is published then, so motor watchdogs stop the robot.
        self.declare_parameter('publish_on_failsafe', False)

        # 2. Read Parameters
        self.uart_port = self.get_parameter('uart_port').value
        self.baud_rate = self.get_parameter('baud_rate').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.mock_mode = self.get_parameter('mock_hardware').value
        self.invert_sbus = self.get_parameter('invert_sbus').value
        self.publish_on_failsafe = self.get_parameter('publish_on_failsafe').value

        self.ser = None
        if not self.mock_mode:
            try:
                # Open serial port
                self.ser = serial.Serial(
                    port=self.uart_port,
                    baudrate=self.baud_rate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_EVEN, # SBUS uses EVEN parity
                    stopbits=serial.STOPBITS_TWO, # SBUS uses 2 stop bits
                    timeout=0.01 # Non-blocking read
                )
                self.get_logger().info(f'SBUS: Opened UART port {self.uart_port} at {self.baud_rate} baud.')
            except serial.SerialException as e:
                if not self.mock_mode:
                    hardware_unavailable(self, 'SBUS serial port', e)
                self.get_logger().error(f'SBUS: Failed to open serial port {self.uart_port}: {e}')

        if self.mock_mode:
            self.get_logger().warn('SBUS: Running in MOCK mode. No real SBUS data will be read.')

        # 3. Publisher
        self.joy_publisher = self.create_publisher(Joy, '~/joy', 10)
        
        # 4. Timer for publishing and reading
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

        self.rx_buf = bytearray()
        self.last_frame_time = time.monotonic()

    def timer_callback(self):
        if self.mock_mode:
            self.publish_mock_data()
            return
        
        if self.ser and not self.ser.is_open:
            self._try_reopen()
        if self.ser and self.ser.is_open:
            try:
                # One read for everything waiting (the former byte-by-byte loop made
                # ~1500 system calls per second), then the newest complete frame is published.
                waiting = self.ser.in_waiting
                if waiting:
                    self.rx_buf += self.ser.read(waiting)
                    if len(self.rx_buf) > 4 * SBUS_FRAME_SIZE:   # behind: keep the newest data
                        del self.rx_buf[:-2 * SBUS_FRAME_SIZE]
                    frames = parse_sbus(self.rx_buf)
                    if frames:
                        self.process_sbus_frame(frames[-1])
            except serial.SerialException as e:
                # Never switch to simulated sticks at runtime: stop publishing (motor
                # watchdogs then stop the robot) and try to reopen the port.
                self.get_logger().error(f'SBUS: Serial read error: {e}. No SBUS data is published until the port is back.')
                self.ser.close()

    def _try_reopen(self):
        now = time.monotonic()
        if now - getattr(self, '_last_reopen', 0.0) < 1.0:
            return
        self._last_reopen = now
        try:
            self.ser.open()
            self.get_logger().info(f'SBUS: Reopened UART port {self.uart_port}.')
        except serial.SerialException:
            pass

    def process_sbus_frame(self, frame):
        # The flags byte is frame[23]; the former code read it as data[22] of the 22 data
        # bytes, an IndexError on the first valid frame that stopped the node.
        channels, failsafe, frame_lost = decode_sbus(frame, self.invert_sbus)
        if failsafe and not self.publish_on_failsafe:
            self.get_logger().warn('SBUS: receiver in failsafe (no signal from the transmitter), '
                                   'not publishing', throttle_duration_sec=2.0)
            return

        # Normalize channels to -1.0 to 1.0 range (SBUS raw 172-1811)
        # 172 -> -1.0, 992 -> 0.0, 1811 -> 1.0 (approx)
        # Based on common values, 992 is center, range ~ +/- 820
        norm_channels = []
        for ch_val in channels:
            norm_channels.append((ch_val - 992.0) / 820.0) # Adjust based on actual receiver calibration
        
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = norm_channels
        joy_msg.buttons = [1 if failsafe else 0, 1 if frame_lost else 0] # Use buttons for status
        
        self.joy_publisher.publish(joy_msg)
        self.last_frame_time = time.monotonic()


    def publish_mock_data(self):
        """ Publishes dummy Joy messages for mock mode. """
        current_time = time.monotonic()
        if (current_time - self.last_frame_time) < (1.0 / self.publish_rate):
            return # Don't publish too fast
            
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        # Simulate moving stick
        t = current_time % 4.0
        joy_msg.axes = [
            math.sin(t * math.pi / 2.0),  # Channel 0 (left stick X)
            math.cos(t * math.pi / 2.0),  # Channel 1 (left stick Y)
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, # Other channels
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        ]
        joy_msg.buttons = [0, 0] # No failsafe/lost
        self.joy_publisher.publish(joy_msg)
        self.last_frame_time = current_time


    def destroy_node(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.get_logger().info('SBUS: Closed UART port.')
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SbusReceiverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
