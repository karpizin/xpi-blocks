#!/usr/bin/env python3
import time
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor  # not exported by rclpy.parameter
from std_msgs.msg import Float32
from gpiozero import Servo
from xpi_commons.numeric import clamp_finite, finite_or_none
from xpi_commons.run import run_node

class ESCDriverNode(Node):
    """
    ROS2 Driver for Electronic Speed Controllers (ESC) using standard PWM (Servo protocol).
    Supports both Unidirectional (Drone) and Bidirectional (Car) ESCs.
    """
    def __init__(self):
        super().__init__('esc_driver')
        
        # Parameters
        self.declare_parameter('pin', 12, ParameterDescriptor(description='GPIO pin connected to ESC signal'))
        self.declare_parameter('min_pulse', 0.0010, ParameterDescriptor(description='Min pulse width (s), usually 1ms'))
        self.declare_parameter('max_pulse', 0.0020, ParameterDescriptor(description='Max pulse width (s), usually 2ms'))
        self.declare_parameter('frame_width', 0.020, ParameterDescriptor(description='PWM Frame width (s), usually 20ms (50Hz)'))
        self.declare_parameter('stop_value', -1.0, ParameterDescriptor(description='Value to send on timeout/stop. -1.0 for unidirectional (min), 0.0 for bidirectional (center).'))
        self.declare_parameter('timeout', 0.5, ParameterDescriptor(description='Safety stop timeout (s)'))

        self.pin = self.get_parameter('pin').value
        self.min_pulse = self.get_parameter('min_pulse').value
        self.max_pulse = self.get_parameter('max_pulse').value
        self.frame_width = self.get_parameter('frame_width').value
        self.stop_value = self.get_parameter('stop_value').value
        self.timeout = self.get_parameter('timeout').value

        stop = finite_or_none(self.stop_value)
        if stop is None or not -1.0 <= stop <= 1.0:
            raise ValueError(f'stop_value must be in [-1.0, 1.0], got {self.stop_value}')
        self.stop_value = stop
        timeout = finite_or_none(self.timeout)
        if timeout is None or timeout <= 0:
            raise ValueError(f'timeout must be > 0 s, got {self.timeout}')
        self.timeout = timeout

        self.get_logger().info(f"Configuring ESC on GPIO {self.pin}...")
        
        # Initialize Hardware
        try:
            self.esc = Servo(
                self.pin, 
                min_pulse_width=self.min_pulse, 
                max_pulse_width=self.max_pulse, 
                frame_width=self.frame_width,
                initial_value=self.stop_value
            )
        except Exception as e:
            self.get_logger().error(f"Failed to initialize ESC: {e}")
            # We don't exit to keep node alive for diagnostics, but functionality is broken
            self.esc = None
            return

        # Monotonic: a wall-clock jump (NTP, RTC set) must not delay or skip the safety stop
        self.last_cmd_time = time.monotonic()
        
        # Subscription
        self.sub = self.create_subscription(Float32, '~/cmd', self.cmd_callback, 10)
        
        # Safety Timer
        self.create_timer(0.1, self.safety_loop)
        
        self.get_logger().info("ESC Driver initialized. Waiting for commands.")

    def cmd_callback(self, msg):
        if not self.esc:
            return
        # Clip value to [-1, 1] as expected by gpiozero.Servo
        val = clamp_finite(msg.data, -1.0, 1.0)
        if val is None:
            # NaN / inf: stop at once and do not count it as a live command
            self.get_logger().warning(f'ESC: non-finite command {msg.data}, stopping.',
                                      throttle_duration_sec=5.0)
            self.esc.value = self.stop_value
            return
        self.last_cmd_time = time.monotonic()
        self.esc.value = val

    def safety_loop(self):
        if self.esc:
            if time.monotonic() - self.last_cmd_time > self.timeout:
                if self.esc.value != self.stop_value:
                    self.get_logger().warn("Command timeout. Stopping ESC.")
                    self.esc.value = self.stop_value

    def destroy_node(self):
        if hasattr(self, 'esc') and self.esc:
            self.esc.close()
        super().destroy_node()

def main(args=None):
    return run_node(ESCDriverNode, args)

if __name__ == '__main__':
    main()
