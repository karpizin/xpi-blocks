from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Float32
from gpiozero import DigitalOutputDevice, PWMOutputDevice, Device
from gpiozero.pins.mock import MockFactory, MockPWMPin
import os

from xpi_actuators.motor_safety import DEFAULT_CMD_TIMEOUT_S, CommandWatchdog, sanitize_speed
from xpi_commons.actuator import ActuatorNode
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.run import run_node

STEPPER_MOVED = ("the L298 stepper mode is the C++ node l298_stepper_node (package xpi_realtime, "
                 "real-time step thread): ros2 launch xpi_actuators l298.launch.py driver_mode:=stepper")


def _optional_pin(value):
    """An optional pin parameter: None, '', 'None' (what launch files pass) or -1 mean not wired."""
    if value is None or (isinstance(value, str) and value.strip().lower() in ('', 'none')):
        return None
    pin = int(value)
    return None if pin < 0 else pin


class L298DriverNode(ActuatorNode):
    """
    Two DC motors on an L298 / L293 dual H-bridge: speed (PWM on ENA / ENB) and direction.

    A bipolar stepper on the same chip is driven by the C++ node l298_stepper_node
    (xpi_realtime); l298.launch.py starts the right one for driver_mode.

    A lifecycle node (xpi_commons.actuator): configure opens the GPIOs with both bridges off,
    activate accepts commands, deactivate stops both motors.
    """

    def __init__(self):
        super().__init__('l298_driver_node')

        # 1. Declare Parameters
        self.declare_parameter('driver_mode', 'dc_dual')   # 'stepper' is l298_stepper_node (C++)

        # DC Dual Motor mode pins
        self.declare_parameter('motor_a_in1_pin', 17)
        self.declare_parameter('motor_a_in2_pin', 27)
        self.declare_parameter('motor_a_pwm_pin', None, ParameterDescriptor(dynamic_typing=True)) # Optional, if using L298EN for speed
        
        self.declare_parameter('motor_b_in1_pin', 22)
        self.declare_parameter('motor_b_in2_pin', 23)
        self.declare_parameter('motor_b_pwm_pin', None, ParameterDescriptor(dynamic_typing=True)) # Optional
        self.declare_parameter('dc_pwm_frequency', 1000) # Hz for DC motor speed

        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('cmd_timeout', DEFAULT_CMD_TIMEOUT_S)  # s; stop a motor if no command arrives in time (0 = off)
        self.declare_parameter('max_speed', 1.0)  # absolute speed limit applied to every command (0..1)

        # 2. Read Parameters
        self.driver_mode = self.get_parameter('driver_mode').value
        self.mock_mode = self.get_parameter('mock_hardware').value

        self.pins = [] # Store all GPIO devices
        self.motor_a_in1 = self.motor_a_in2 = self.motor_a_pwm = None
        self.motor_b_in1 = self.motor_b_in2 = self.motor_b_pwm = None

        # Dead-man switch: publishers must stream commands; a silent channel is stopped.
        self.max_speed = sanitize_speed(self.get_parameter('max_speed').value)
        self.watchdog = CommandWatchdog(self.get_parameter('cmd_timeout').value)
        self._stop_channel = {
            'motor_a': lambda: self._set_dc_motor_speed(self.motor_a_in1, self.motor_a_in2, self.motor_a_pwm, 0.0),
            'motor_b': lambda: self._set_dc_motor_speed(self.motor_b_in1, self.motor_b_in2, self.motor_b_pwm, 0.0),
        }
        if self.watchdog.enabled:
            self.create_timer(self.watchdog.check_period(), self._watchdog_tick)
        else:
            self.get_logger().warn('L298: cmd_timeout <= 0, command watchdog DISABLED.')

        if self.driver_mode == 'stepper':
            raise ValueError(STEPPER_MOVED)
        if self.driver_mode != 'dc_dual':
            raise ValueError(f"driver_mode must be 'dc_dual' (or 'stepper' with l298_stepper_node), "
                             f"not '{self.driver_mode}'")
        self.motor_a_in1_pin = self.get_parameter('motor_a_in1_pin').value
        self.motor_a_in2_pin = self.get_parameter('motor_a_in2_pin').value
        self.motor_a_pwm_pin = _optional_pin(self.get_parameter('motor_a_pwm_pin').value)
        self.motor_b_in1_pin = self.get_parameter('motor_b_in1_pin').value
        self.motor_b_in2_pin = self.get_parameter('motor_b_in2_pin').value
        self.motor_b_pwm_pin = _optional_pin(self.get_parameter('motor_b_pwm_pin').value)
        self.dc_pwm_frequency = self.get_parameter('dc_pwm_frequency').value

        self.motor_a_sub = self.create_subscription(Float32, '~/motor_a/cmd_speed', self.cmd_motor_a_speed_callback, 10)
        self.motor_b_sub = self.create_subscription(Float32, '~/motor_b/cmd_speed', self.cmd_motor_b_speed_callback, 10)
        self.get_logger().info(f'L298: Subscribing to motor commands in {self.driver_mode} mode.')

    # ---- lifecycle hooks ----

    def open_hardware(self):
        if self.mock_mode or os.environ.get('GPIOZERO_PIN_FACTORY') == 'mock':
            self.get_logger().warn('L298: Running in MOCK mode. No real GPIO will be used.')
            Device.pin_factory = MockFactory(pin_class=MockPWMPin)  # PWM-capable mock pins
        try:
            self.motor_a_in1 = DigitalOutputDevice(self.motor_a_in1_pin, initial_value=False)
            self.motor_a_in2 = DigitalOutputDevice(self.motor_a_in2_pin, initial_value=False)
            self.pins.extend([self.motor_a_in1, self.motor_a_in2])
            if self.motor_a_pwm_pin is not None:
                self.motor_a_pwm = PWMOutputDevice(self.motor_a_pwm_pin, frequency=self.dc_pwm_frequency, initial_value=0)
                self.pins.append(self.motor_a_pwm)
            else:
                self.motor_a_pwm = None # Control speed by directly setting In1/In2

            self.motor_b_in1 = DigitalOutputDevice(self.motor_b_in1_pin, initial_value=False)
            self.motor_b_in2 = DigitalOutputDevice(self.motor_b_in2_pin, initial_value=False)
            self.pins.extend([self.motor_b_in1, self.motor_b_in2])
            if self.motor_b_pwm_pin is not None:
                self.motor_b_pwm = PWMOutputDevice(self.motor_b_pwm_pin, frequency=self.dc_pwm_frequency, initial_value=0)
                self.pins.append(self.motor_b_pwm)
            else:
                self.motor_b_pwm = None

            self.get_logger().info('L298 DC Dual: Initialized.')
        except Exception as e:
            self.close_hardware()
            if not self.mock_mode:
                hardware_unavailable(self, 'L298 GPIO', e)
            self.get_logger().error(f'L298 DC Dual: Failed to initialize GPIO: {e}.')
            self.motor_a_in1 = MockDigitalOutputDevice(self.motor_a_in1_pin)
            self.motor_a_in2 = MockDigitalOutputDevice(self.motor_a_in2_pin)
            self.motor_a_pwm = MockPWMOutputDevice(self.motor_a_pwm_pin) if self.motor_a_pwm_pin else None
            self.motor_b_in1 = MockDigitalOutputDevice(self.motor_b_in1_pin)
            self.motor_b_in2 = MockDigitalOutputDevice(self.motor_b_in2_pin)
            self.motor_b_pwm = MockPWMOutputDevice(self.motor_b_pwm_pin) if self.motor_b_pwm_pin else None
            self.pins.extend([self.motor_a_in1, self.motor_a_in2, self.motor_b_in1, self.motor_b_in2])
            if self.motor_a_pwm:
                self.pins.append(self.motor_a_pwm)
            if self.motor_b_pwm:
                self.pins.append(self.motor_b_pwm)

    def stop_outputs(self):
        for channel, stop in self._stop_channel.items():
            stop()
            self.watchdog.feed(channel, 0.0)

    def close_hardware(self):
        for pin_device in self.pins:
            pin_device.close()
        self.pins = []
        self.motor_a_in1 = self.motor_a_in2 = self.motor_a_pwm = None
        self.motor_b_in1 = self.motor_b_in2 = self.motor_b_pwm = None
        self.get_logger().info('L298: GPIOs released.')

    def _set_dc_motor_speed(self, in1_device, in2_device, pwm_device, speed: float):
        speed = sanitize_speed(speed, self.max_speed)  # clamp; NaN/inf -> stop
        if in1_device is None:
            return                                     # hardware not open
        # in mock mode these are gpiozero mock pins: the state is set (and visible to tests)

        if pwm_device: # If PWM pin is provided (L298EN for speed)
            if speed > 0: # Forward
                in1_device.on()
                in2_device.off()
                pwm_device.value = speed
            elif speed < 0: # Reverse
                in1_device.off()
                in2_device.on()
                pwm_device.value = abs(speed)
            else: # Stop
                in1_device.off()
                in2_device.off()
                pwm_device.value = 0
        else: # No PWM pin, control speed by direct on/off (less precise)
            if speed > 0: # Forward
                in1_device.on()
                in2_device.off()
            elif speed < 0: # Reverse
                in1_device.off()
                in2_device.on()
            else: # Stop
                in1_device.off()
                in2_device.off()

    def cmd_motor_a_speed_callback(self, msg: Float32):
        if not self.accept_command():
            return
        speed = sanitize_speed(msg.data, self.max_speed)
        self.watchdog.feed('motor_a', speed)
        self._set_dc_motor_speed(self.motor_a_in1, self.motor_a_in2, self.motor_a_pwm, speed)

    def cmd_motor_b_speed_callback(self, msg: Float32):
        if not self.accept_command():
            return
        speed = sanitize_speed(msg.data, self.max_speed)
        self.watchdog.feed('motor_b', speed)
        self._set_dc_motor_speed(self.motor_b_in1, self.motor_b_in2, self.motor_b_pwm, speed)

    def _watchdog_tick(self):
        if not self.active:
            return
        for channel in self.watchdog.expired():
            self.get_logger().warn(
                f'L298: no command on {channel} for {self.watchdog.timeout:.2f} s, stopping motor.')
            self._stop_channel[channel]()


# Simple MockDigitalOutputDevice and MockPWMOutputDevice for when GPIO initialization fails in mock mode
class MockDigitalOutputDevice:
    def __init__(self, pin, initial_value=False):
        self.pin = pin
        self.value = initial_value
        # logging.getLogger(__name__).debug(f'MockDigitalOutputDevice {pin} initialized')
    def on(self):
        self.value = True
        # logging.getLogger(__name__).debug(f'MockDigitalOutputDevice {self.pin} ON')
    def off(self):
        self.value = False
        # logging.getLogger(__name__).debug(f'MockDigitalOutputDevice {self.pin} OFF')
    def close(self):
        pass

class MockPWMOutputDevice:
    def __init__(self, pin, frequency=1000, initial_value=0):
        self.pin = pin
        self.frequency = frequency
        self.value = initial_value
        # logging.getLogger(__name__).debug(f'MockPWMOutputDevice {pin} initialized')
    def close(self):
        pass
    @property
    def value(self):
        return self._value
    @value.setter
    def value(self, val):
        self._value = val

def main(args=None):
    return run_node(L298DriverNode, args)

if __name__ == '__main__':
    main()
