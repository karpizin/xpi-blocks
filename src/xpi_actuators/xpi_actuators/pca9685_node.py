from std_msgs.msg import Float32MultiArray
from xpi_commons.i2c_helper import get_smbus
import math
import time
from xpi_actuators.motor_safety import CommandWatchdog
from xpi_commons.actuator import ActuatorNode
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.run import run_node

class PCA9685Node(ActuatorNode):
    """
    Driver for PCA9685 16-Channel PWM Driver.
    Supports Servo mode (50Hz) and Generic PWM mode.

    A lifecycle node (xpi_commons.actuator): configure sets the frequency with every channel
    off (the chip keeps its last pulses across restarts otherwise), activate accepts commands,
    deactivate turns every channel off (servos go limp) unless hold_on_deactivate keeps the
    pulses (an arm under load), cleanup and shutdown turn them off in any case.

    Command watchdog (cmd_timeout > 0): a channel whose commands stop for cmd_timeout seconds
    goes to failsafe_value (NaN: off, no pulses; an ESC without signal stops). Off by default,
    because a servo is often set once and left there; required for an ESC or a motor on a
    channel. watched_channels limits it to those channels (empty: every channel).
    """
    # Registers
    MODE1 = 0x00
    PRESCALE = 0xFE
    LED0_ON_L = 0x06
    ALL_LED_OFF_H = 0xFD      # bit 4: every channel full off (takes precedence over full on)

    def __init__(self):
        super().__init__('pca9685_node')

        # 1. Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x40)
        self.declare_parameter('frequency', 50.0)  # 50Hz for Servos
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('hold_on_deactivate', False)  # keep the pulses when deactivated

        # 2. Config
        self.bus_id = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('i2c_address').value
        self.freq = self.get_parameter('frequency').value
        self.mock_mode = self.get_parameter('mock_hardware').value
        self.hold_on_deactivate = bool(self.get_parameter('hold_on_deactivate').value)

        # Command watchdog for channels that drive something that moves (ESC, motor)
        self.declare_parameter('cmd_timeout', 0.0)           # s; 0 = off
        self.declare_parameter('watched_channels', [-1])     # [-1] = every channel
        self.declare_parameter('failsafe_value', math.nan)   # duty on timeout; NaN = off
        timeout = float(self.get_parameter('cmd_timeout').value)
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError(f'cmd_timeout must be >= 0 s, got {timeout}')
        watched = [int(c) for c in self.get_parameter('watched_channels').value]
        if watched == [-1] or not watched:
            self.watched = set(range(16))
        elif all(0 <= c <= 15 for c in watched):
            self.watched = set(watched)
        else:
            raise ValueError(f'watched_channels must be channels 0..15 (or [-1] for all), got {watched}')
        failsafe = float(self.get_parameter('failsafe_value').value)
        if not (math.isnan(failsafe) or 0.0 <= failsafe <= 1.0):
            raise ValueError(f'failsafe_value must be a duty 0..1 or NaN (off), got {failsafe}')
        self.failsafe = failsafe
        self.watchdog = CommandWatchdog(timeout)
        if self.watchdog.enabled:
            self.create_timer(self.watchdog.check_period(), self._watchdog_tick)
            self.get_logger().info(
                f'PCA9685: channels {sorted(self.watched)} go to '
                f'{"off" if math.isnan(failsafe) else f"duty {failsafe}"} after {timeout} s without a command')
        self.bus = None

        # 4. Subscriber
        # Expects array of values. Index 0 -> Channel 0.
        # Values: 0.0 to 1.0 (PWM duty cycle). NaN, or a shorter array, leaves a channel
        # unchanged, so one channel can be set without touching the others.
        self.sub = self.create_subscription(
            Float32MultiArray,
            '~/cmd',
            self.cmd_callback,
            10
        )

    # ---- lifecycle hooks ----

    def open_hardware(self):
        self.bus = get_smbus(self.bus_id, mock=self.mock_mode)
        self.init_pca9685()
        self.get_logger().info(f'PCA9685 initialized at 0x{self.address:02X} on bus {self.bus_id} ({self.freq}Hz)')

    def stop_outputs(self):
        if self.stop_reason == 'deactivate' and self.hold_on_deactivate:
            # servos keep their position; watched channels (an ESC, a motor) still stop
            if self.watchdog.enabled:
                for ch in sorted(self.watched):
                    self.set_duty(ch, 0.0 if math.isnan(self.failsafe) else self.failsafe)
                    self.watchdog.feed(ch, 0.0)
            return
        self.all_off()
        for ch in range(16):
            self.watchdog.feed(ch, 0.0)  # off: nothing left to watch

    def close_hardware(self):
        if self.bus is None:
            return
        try:
            self.all_off()
        finally:
            close = getattr(self.bus, 'close', None)
            if close is not None:
                close()
            self.bus = None

    def all_off(self):
        """Every channel full off in one write."""
        if self.bus is not None:
            self.bus.write_byte_data(self.address, self.ALL_LED_OFF_H, 0x10)

    def init_pca9685(self):
        """Reset and set frequency."""
        try:
            # 1. Reset (Sleep mode)
            self.bus.write_byte_data(self.address, self.MODE1, 0x00)
            
            # 2. Set Frequency
            # Formula: prescale = round(osc_clock / (4096 * update_rate)) - 1
            # osc_clock = 25MHz
            prescale_val = int(25000000.0 / (4096.0 * self.freq) - 1 + 0.5)
            
            # Go to sleep to set prescale
            old_mode = self.bus.read_byte_data(self.address, self.MODE1)
            new_mode = (old_mode & 0x7F) | 0x10  # Sleep bit
            self.bus.write_byte_data(self.address, self.MODE1, new_mode)
            self.bus.write_byte_data(self.address, self.PRESCALE, prescale_val)
            self.bus.write_byte_data(self.address, self.MODE1, old_mode)
            
            time.sleep(0.005)
            # Enable auto-increment
            self.bus.write_byte_data(self.address, self.MODE1, old_mode | 0xA0)
        except Exception as e:
            hardware_unavailable(self, f'PCA9685 at 0x{self.address:02X} on I2C bus {self.bus_id}', e)

    def set_pwm(self, channel, on, off):
        """Write to LEDn registers."""
        # 4 registers per channel: ON_L, ON_H, OFF_L, OFF_H
        reg_base = self.LED0_ON_L + (4 * channel)
        try:
            # One transaction (MODE1 auto-increment is on): the output never sees a
            # half-updated ON/OFF pair, which made servos twitch.
            self.bus.write_i2c_block_data(
                self.address, reg_base,
                [on & 0xFF, (on >> 8) & 0x1F, off & 0xFF, (off >> 8) & 0x1F])
        except Exception as e:
            self.get_logger().error(f'I2C Error ch{channel}: {e}')

    def cmd_callback(self, msg):
        """
        Expects normalized input [0.0 ... 1.0] for each channel.
        For servos: 0.0 -> 0% duty (Off), 0.1 -> ~2ms? No.
        Let's stick to pure PWM duty cycle (0.0-1.0) for this base driver.
        Servo math (angle -> duty) should be done by the sender or a helper.
        """
        if not self.accept_command():
            return
        for i, val in enumerate(msg.data):
            if i > 15:
                break
            if math.isnan(val):
                continue   # leave this channel as it is

            # Clamp 0.0 - 1.0 (+/-inf clamp to full on/off)
            val = max(0.0, min(1.0, val))
            self.set_duty(i, val)
            if i in self.watched:
                # a channel at its failsafe state needs no watching
                # (within one PWM tick: commands arrive as float32, 0.075 is 0.07500000298)
                idle = (val == 0.0 if math.isnan(self.failsafe)
                        else abs(val - self.failsafe) < 1.0 / 4096)
                self.watchdog.feed(i, 0.0 if idle else val)

    def set_duty(self, channel, val):
        """Duty 0..1 on a channel; 0 is full off, 1 full on."""
        if val == 0.0:
            self.set_pwm(channel, 0, 4096)  # Full OFF
        elif val == 1.0:
            self.set_pwm(channel, 4096, 0)  # Full ON
        else:
            self.set_pwm(channel, 0, int(val * 4095))

    def _watchdog_tick(self):
        if not self.active:
            return
        for ch in self.watchdog.expired():
            self.get_logger().warning(
                f'PCA9685: no command for channel {ch} in {self.watchdog.timeout:.2f} s, '
                f'{"turning it off" if math.isnan(self.failsafe) else f"setting duty {self.failsafe}"}.')
            self.set_duty(ch, 0.0 if math.isnan(self.failsafe) else self.failsafe)


def main(args=None):
    return run_node(PCA9685Node, args)

if __name__ == '__main__':
    main()
