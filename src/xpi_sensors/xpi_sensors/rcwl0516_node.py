#!/usr/bin/env python3
"""RCWL-0516 Doppler radar motion sensor on a GPIO: ~/motion on change and ~/presence with a hold time.

The module holds OUT high for about 2 s after each detection and reacts to anything moving,
also behind thin walls, fans and curtains included; ``trigger_count`` > 1 filters single
false triggers.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_sensors.pir_node import SimulatedMotion
from xpi_sensors.presence import PresenceOutput


class RCWL0516Node(SensorNode):
    DIAGNOSTICS_EVENT_DRIVEN = True   # publishes only on change / detection

    def __init__(self):
        super().__init__('rcwl0516_node')

        self.declare_parameter('gpio_pin', 17)
        self.declare_parameter('pull_up', False)
        self.declare_parameter('hold_time', 30.0)       # s without motion before presence ends
        self.declare_parameter('trigger_count', 1)      # motion onsets needed to start presence
        self.declare_parameter('trigger_window', 10.0)  # s
        self.declare_parameter('mock_hardware', False)

        pin = int(self.get_parameter('gpio_pin').value)
        if self.get_parameter('mock_hardware').value:
            self.sensor = SimulatedMotion()
            self.get_logger().warning('RCWL-0516: running in MOCK mode')
        else:
            try:
                from gpiozero import DigitalInputDevice
                self.sensor = DigitalInputDevice(pin, pull_up=bool(self.get_parameter('pull_up').value))
            except Exception as e:  # noqa: BLE001 - no GPIO, pin busy
                hardware_unavailable(self, f'RCWL-0516 on GPIO {pin}', e)
            self.get_logger().info(f'RCWL-0516 on GPIO {pin}')

        self.pub = self.create_publisher(Bool, '~/motion', 10)
        self.presence = PresenceOutput(self, '~/presence', float(self.get_parameter('hold_time').value),
                                       int(self.get_parameter('trigger_count').value),
                                       float(self.get_parameter('trigger_window').value))
        self.last_state = None
        self.create_timer(0.01, self.check_sensor)      # 100 Hz: the module's pulses are >= 2 s

    def check_state(self):
        return bool(self.sensor.is_active)

    def check_sensor(self):
        try:
            state = self.check_state()
        except Exception as e:  # noqa: BLE001 - GPIO error
            self.get_logger().warning(f'Error reading RCWL-0516: {e}', throttle_duration_sec=10.0)
            return
        if state != self.last_state:
            self.pub.publish(Bool(data=state))
            self.last_state = state
            self.get_logger().debug(f'motion {"detected" if state else "cleared"}')
        self.presence.update(state)

    def destroy_node(self):
        sensor = getattr(self, 'sensor', None)
        if sensor is not None:
            sensor.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RCWL0516Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
