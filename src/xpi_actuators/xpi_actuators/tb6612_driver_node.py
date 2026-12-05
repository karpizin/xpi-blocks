from std_msgs.msg import Float32
from gpiozero import PWMOutputDevice, DigitalOutputDevice, Device
from gpiozero.pins.mock import MockFactory, MockPWMPin
import os

from xpi_actuators.motor_safety import DEFAULT_CMD_TIMEOUT_S, CommandWatchdog, sanitize_speed
from xpi_commons.actuator import ActuatorNode
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.run import run_node


class TB6612DriverNode(ActuatorNode):
    """
    ROS2 Node for controlling two DC motors via the TB6612FNG motor driver.
    Each motor receives a Float32 message for speed (-1.0 to 1.0).

    A lifecycle node (xpi_commons.actuator): configure opens the GPIOs with the motors stopped
    and STBY low, activate raises STBY and accepts commands, deactivate stops the motors and
    puts the driver in standby again.
    """

    def __init__(self):
        super().__init__('tb6612_driver_node')

        # 1. Declare Parameters
        # Motor A
        self.declare_parameter('motor_a_pwm_pin', 12)  # GPIO BCM
        self.declare_parameter('motor_a_in1_pin', 5)   # GPIO BCM
        self.declare_parameter('motor_a_in2_pin', 6)   # GPIO BCM
        # Motor B
        self.declare_parameter('motor_b_pwm_pin', 13)  # GPIO BCM
        self.declare_parameter('motor_b_in1_pin', 26)  # GPIO BCM
        self.declare_parameter('motor_b_in2_pin', 19)  # GPIO BCM
        # A pin of -1 leaves that GPIO alone: motor_b_pwm_pin = -1 for a single-motor setup.
        # STBY: -1 = wired to VCC; otherwise HIGH while the node is active, LOW otherwise.
        self.declare_parameter('stby_pin', -1)          # GPIO BCM

        self.declare_parameter('pwm_frequency', 1000)  # Hz
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('cmd_timeout', DEFAULT_CMD_TIMEOUT_S)  # s; stop a motor if no command arrives in time (0 = off)
        self.declare_parameter('max_speed', 1.0)  # absolute speed limit applied to every command (0..1)

        # 2. Read Parameters
        self.pins_a = [self.get_parameter(f'motor_a_{n}_pin').value for n in ('pwm', 'in1', 'in2')]
        self.pins_b = [self.get_parameter(f'motor_b_{n}_pin').value for n in ('pwm', 'in1', 'in2')]
        self.stby_pin = self.get_parameter('stby_pin').value
        self.pwm_freq = self.get_parameter('pwm_frequency').value
        self.mock_mode = self.get_parameter('mock_hardware').value
        self.motor_a_enabled = self.pins_a[0] >= 0
        self.motor_b_enabled = self.pins_b[0] >= 0
        if not (self.motor_a_enabled or self.motor_b_enabled):
            raise ValueError('TB6612: both motor_a_pwm_pin and motor_b_pwm_pin are -1, nothing to drive')

        # Dead-man switch: publishers must stream commands; a silent channel is stopped.
        self.max_speed = sanitize_speed(self.get_parameter('max_speed').value)
        self.watchdog = CommandWatchdog(self.get_parameter('cmd_timeout').value)
        self._stop_channel = {
            'motor_a': lambda: self._set_motor_speed(self.motor_a_pwm, self.motor_a_in1, self.motor_a_in2, 0.0),
            'motor_b': lambda: self._set_motor_speed(self.motor_b_pwm, self.motor_b_in1, self.motor_b_in2, 0.0),
        }
        if self.watchdog.enabled:
            self.create_timer(self.watchdog.check_period(), self._watchdog_tick)
        else:
            self.get_logger().warn('TB6612: cmd_timeout <= 0, command watchdog DISABLED.')

        self.motor_a_pwm = self.motor_a_in1 = self.motor_a_in2 = None
        self.motor_b_pwm = self.motor_b_in1 = self.motor_b_in2 = None
        self.stby = None

        # 4. Subscribers
        self.sub_motor_a = self.create_subscription(Float32, '~/motor_a/cmd_vel', self.motor_a_callback, 10)
        self.sub_motor_b = self.create_subscription(Float32, '~/motor_b/cmd_vel', self.motor_b_callback, 10)

    # ---- lifecycle hooks ----

    def _open_motor(self, label, pins, enabled):
        if not enabled:
            self.get_logger().info(f'TB6612: Motor {label} disabled (motor_{label.lower()}_pwm_pin = -1)')
            return MockOutputDevice(), MockOutputDevice(), MockOutputDevice()
        pwm, in1, in2 = pins
        devices = (PWMOutputDevice(pwm, frequency=self.pwm_freq, initial_value=0),
                   DigitalOutputDevice(in1, initial_value=False),
                   DigitalOutputDevice(in2, initial_value=False))
        self.get_logger().info(f'TB6612: Motor {label} initialized (PWM:{pwm}, IN1:{in1}, IN2:{in2})')
        return devices

    def open_hardware(self):
        if self.mock_mode or os.environ.get('GPIOZERO_PIN_FACTORY') == 'mock':
            self.get_logger().warn('TB6612: Running in MOCK mode. No real GPIO will be used.')
            Device.pin_factory = MockFactory(pin_class=MockPWMPin)  # PWM-capable mock pins
        try:
            self.motor_a_pwm, self.motor_a_in1, self.motor_a_in2 = self._open_motor('A', self.pins_a, self.motor_a_enabled)
            self.motor_b_pwm, self.motor_b_in1, self.motor_b_in2 = self._open_motor('B', self.pins_b, self.motor_b_enabled)
            if self.stby_pin >= 0:
                # standby (outputs off) until activate
                self.stby = DigitalOutputDevice(self.stby_pin, initial_value=False)
                self.get_logger().info(f'TB6612: STBY on GPIO {self.stby_pin} (HIGH while active)')
        except Exception as e:
            if not self.mock_mode:
                self.close_hardware()
                hardware_unavailable(self, 'TB6612 motor GPIO', e)
            self.get_logger().error(f'TB6612: Failed to initialize GPIO for motors: {e}')
            self.close_hardware()
            self.motor_a_pwm, self.motor_a_in1, self.motor_a_in2 = MockOutputDevice(), MockOutputDevice(), MockOutputDevice()
            self.motor_b_pwm, self.motor_b_in1, self.motor_b_in2 = MockOutputDevice(), MockOutputDevice(), MockOutputDevice()

    def stop_outputs(self):
        for channel, stop in self._stop_channel.items():
            stop()
            self.watchdog.feed(channel, 0.0)

    def enable_outputs(self):
        if self.stby is not None:
            self.stby.on()       # driver enabled; the inputs are low, so the motors stay stopped

    def disable_outputs(self):
        if self.stby is not None:
            self.stby.off()      # standby: outputs high-impedance

    def close_hardware(self):
        for name in ('motor_a_pwm', 'motor_a_in1', 'motor_a_in2', 'motor_b_pwm', 'motor_b_in1',
                     'motor_b_in2', 'stby'):
            dev = getattr(self, name, None)
            if dev is not None:
                dev.close()
            setattr(self, name, None)
        self.get_logger().info('TB6612: GPIO closed.')

    # ---- motors ----

    def _set_motor_speed(self, pwm_device, in1_device, in2_device, speed: float):
        """
        Sets the speed and direction of a single motor.
        speed: -1.0 (full reverse) to 1.0 (full forward), 0.0 (stop)
        """
        speed = sanitize_speed(speed, self.max_speed)  # clamp; NaN/inf -> stop
        if pwm_device is None:
            return                                   # hardware not open

        if self.mock_mode:
            self.get_logger().debug(f'TB6612 Mock: Setting motor speed to {speed}')
            pwm_device.value = abs(speed) # MockOutputDevice will just log
            in1_device.value = (speed > 0)
            in2_device.value = (speed < 0)
            return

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

    def motor_a_callback(self, msg: Float32):
        if not self.accept_command():
            return
        speed = sanitize_speed(msg.data, self.max_speed)
        self.watchdog.feed('motor_a', speed)
        self._set_motor_speed(self.motor_a_pwm, self.motor_a_in1, self.motor_a_in2, speed)

    def motor_b_callback(self, msg: Float32):
        if not self.accept_command():
            return
        speed = sanitize_speed(msg.data, self.max_speed)
        self.watchdog.feed('motor_b', speed)
        self._set_motor_speed(self.motor_b_pwm, self.motor_b_in1, self.motor_b_in2, speed)

    def _watchdog_tick(self):
        if not self.active:
            return
        for channel in self.watchdog.expired():
            self.get_logger().warn(
                f'TB6612: no command on {channel} for {self.watchdog.timeout:.2f} s, stopping motor.')
            self._stop_channel[channel]()


# Simple MockOutputDevice for when GPIO initialization fails in mock mode
class MockOutputDevice:
    def __init__(self, pin=None, initial_value=False, frequency=None):
        self.value = initial_value
        self.pin = pin
        self.frequency = frequency
        # logging.getLogger(__name__).debug(f'MockOutputDevice {pin} initialized with value {initial_value}')
    def on(self):
        self.value = True
        # logging.getLogger(__name__).debug(f'MockOutputDevice {self.pin} ON')
    def off(self):
        self.value = False
        # logging.getLogger(__name__).debug(f'MockOutputDevice {self.pin} OFF')
    def close(self):
        # logging.getLogger(__name__).debug(f'MockOutputDevice {self.pin} CLOSED')
        pass

def main(args=None):
    return run_node(TB6612DriverNode, args)

if __name__ == '__main__':
    main()
