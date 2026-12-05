#!/usr/bin/env python3
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Float32
from gpiozero import PWMOutputDevice, DigitalOutputDevice, Device
from gpiozero.pins.mock import MockFactory, MockPWMPin
import os
from xpi_commons.actuator import ActuatorNode
from xpi_commons.hardware import hardware_unavailable

from xpi_actuators.motor_safety import DEFAULT_CMD_TIMEOUT_S, CommandWatchdog, sanitize_speed
from xpi_commons.run import run_node

class VNH2SP30Node(ActuatorNode):
    """
    ROS2 Node for the VNH2SP30 High-Power Motor Driver.
    Supports dual motor configuration (Monster Moto Shield style).
    Logic: 1 PWM pin for speed, 2 IN pins for direction, 1 EN pin for status/enable.

    A lifecycle node (xpi_commons.actuator): configure opens the GPIOs with the motors stopped
    and the EN pins low, activate raises EN and accepts commands, deactivate stops the motors
    and lowers EN.
    """

    def __init__(self):
        super().__init__('vnh2sp30_node')

        # 1. Parameters
        # Motor A
        self.declare_parameter('motor_a_pwm_pin', 12)
        self.declare_parameter('motor_a_in1_pin', 5)
        self.declare_parameter('motor_a_in2_pin', 6)
        # Optional pins default to None; dynamic typing lets get_parameter() return None
        # (a statically typed None parameter raises ParameterUninitializedException).
        self.declare_parameter('motor_a_en_pin', None, ParameterDescriptor(dynamic_typing=True)) # Optional Enable/DIAG pin
        
        # Motor B
        self.declare_parameter('motor_b_pwm_pin', 13)
        self.declare_parameter('motor_b_in1_pin', 26)
        self.declare_parameter('motor_b_in2_pin', 19)
        self.declare_parameter('motor_b_en_pin', None, ParameterDescriptor(dynamic_typing=True))

        self.declare_parameter('pwm_frequency', 20000) # VNH2SP30 supports up to 20kHz (ultrasonic)
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('cmd_timeout', DEFAULT_CMD_TIMEOUT_S)  # s; stop a motor if no command arrives in time (0 = off)
        self.declare_parameter('max_speed', 1.0)  # absolute speed limit applied to every command (0..1)

        # 2. Config
        self.mock_mode = self.get_parameter('mock_hardware').value
        self.pwm_frequency = self.get_parameter('pwm_frequency').value
        self.mot_a_pwm = self.mot_a_in1 = self.mot_a_in2 = self.mot_a_en = None
        self.mot_b_pwm = self.mot_b_in1 = self.mot_b_in2 = self.mot_b_en = None

        # Dead-man switch: publishers must stream commands; a silent channel is stopped.
        self.max_speed = sanitize_speed(self.get_parameter('max_speed').value)
        self.watchdog = CommandWatchdog(self.get_parameter('cmd_timeout').value)
        self._stop_channel = {
            'motor_a': lambda: self._set_motor(self.mot_a_pwm, self.mot_a_in1, self.mot_a_in2, 0.0),
            'motor_b': lambda: self._set_motor(self.mot_b_pwm, self.mot_b_in1, self.mot_b_in2, 0.0),
        }
        if self.watchdog.enabled:
            self.create_timer(self.watchdog.check_period(), self._watchdog_tick)
        else:
            self.get_logger().warn('VNH2SP30: cmd_timeout <= 0, command watchdog DISABLED.')

        # 4. Subscribers
        self.create_subscription(Float32, '~/motor_a/cmd_speed', self.motor_a_callback, 10)
        self.create_subscription(Float32, '~/motor_b/cmd_speed', self.motor_b_callback, 10)

    # ---- lifecycle hooks ----

    def open_hardware(self):
        if self.mock_mode or os.environ.get('GPIOZERO_PIN_FACTORY') == 'mock':
            self.get_logger().warn('VNH2SP30: Running in MOCK mode.')
            Device.pin_factory = MockFactory(pin_class=MockPWMPin)  # PWM-capable mock pins
        try:
            pin = lambda name: self.get_parameter(name).value  # noqa: E731
            # Motor A
            self.mot_a_pwm = PWMOutputDevice(pin('motor_a_pwm_pin'), frequency=self.pwm_frequency, initial_value=0)
            self.mot_a_in1 = DigitalOutputDevice(pin('motor_a_in1_pin'), initial_value=False)
            self.mot_a_in2 = DigitalOutputDevice(pin('motor_a_in2_pin'), initial_value=False)
            # Motor B
            self.mot_b_pwm = PWMOutputDevice(pin('motor_b_pwm_pin'), frequency=self.pwm_frequency, initial_value=0)
            self.mot_b_in1 = DigitalOutputDevice(pin('motor_b_in1_pin'), initial_value=False)
            self.mot_b_in2 = DigitalOutputDevice(pin('motor_b_in2_pin'), initial_value=False)
            # Optional Enable Pins: low (driver off) until activate
            self.mot_a_en = self._init_en_pin('motor_a_en_pin')
            self.mot_b_en = self._init_en_pin('motor_b_en_pin')
            self.get_logger().info('VNH2SP30 High-Power Driver Initialized.')
        except Exception as e:
            self.close_hardware()
            if not self.mock_mode:
                hardware_unavailable(self, 'VNH2SP30 motor GPIO', e)
            raise

    def stop_outputs(self):
        for channel, stop in self._stop_channel.items():
            stop()
            self.watchdog.feed(channel, 0.0)

    def enable_outputs(self):
        for en in (self.mot_a_en, self.mot_b_en):
            if en is not None:
                en.on()          # usually active high to enable

    def disable_outputs(self):
        for en in (self.mot_a_en, self.mot_b_en):
            if en is not None:
                en.off()

    def close_hardware(self):
        for name in ('mot_a_pwm', 'mot_a_in1', 'mot_a_in2', 'mot_a_en',
                     'mot_b_pwm', 'mot_b_in1', 'mot_b_in2', 'mot_b_en'):
            dev = getattr(self, name, None)
            if dev is not None:
                dev.close()
            setattr(self, name, None)

    def _init_en_pin(self, param_name):
        pin = self.get_parameter(param_name).value
        if pin is not None:
            return DigitalOutputDevice(pin, initial_value=False)
        return None

    def _set_motor(self, pwm_dev, in1_dev, in2_dev, speed):
        speed = sanitize_speed(speed, self.max_speed)  # clamp; NaN/inf -> stop
        if pwm_dev is None:
            return                                     # hardware not open

        if speed > 0: # Forward
            in1_dev.on()
            in2_dev.off()
            pwm_dev.value = speed
        elif speed < 0: # Reverse
            in1_dev.off()
            in2_dev.on()
            pwm_dev.value = abs(speed)
        else: # Stop
            in1_dev.off()
            in2_dev.off()
            pwm_dev.value = 0

    def motor_a_callback(self, msg):
        if not self.accept_command():
            return
        speed = sanitize_speed(msg.data, self.max_speed)
        self.watchdog.feed('motor_a', speed)
        self._set_motor(self.mot_a_pwm, self.mot_a_in1, self.mot_a_in2, speed)

    def motor_b_callback(self, msg):
        if not self.accept_command():
            return
        speed = sanitize_speed(msg.data, self.max_speed)
        self.watchdog.feed('motor_b', speed)
        self._set_motor(self.mot_b_pwm, self.mot_b_in1, self.mot_b_in2, speed)

    def _watchdog_tick(self):
        if not self.active:
            return
        for channel in self.watchdog.expired():
            self.get_logger().warn(
                f'VNH2SP30: no command on {channel} for {self.watchdog.timeout:.2f} s, stopping motor.')
            self._stop_channel[channel]()


def main(args=None):
    return run_node(VNH2SP30Node, args)

if __name__ == '__main__':
    main()
