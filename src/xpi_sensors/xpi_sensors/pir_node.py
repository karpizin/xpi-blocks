"""PIR motion sensor (HC-SR501, AM312, ...) on a GPIO: ~/motion and ~/presence with a hold time."""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_sensors.presence import PresenceOutput


class SimulatedMotion:
    """mock_hardware: someone walks by for a few seconds every 40 s, a short twitch in between."""

    def __init__(self):
        self.t0 = time.monotonic()

    @property
    def motion_detected(self):
        t = (time.monotonic() - self.t0) % 40.0
        return t < 6.0 or 20.0 <= t < 20.5

    is_active = motion_detected

    def close(self):
        pass


class PIRNode(SensorNode):
    def __init__(self):
        super().__init__('pir_node')

        self.declare_parameter('gpio_pin', 26)
        self.declare_parameter('publish_rate', 10.0)    # Hz for ~/motion
        self.declare_parameter('hold_time', 30.0)       # s without motion before presence ends
        self.declare_parameter('trigger_count', 1)      # motion onsets needed to start presence
        self.declare_parameter('trigger_window', 10.0)  # s
        self.declare_parameter('mock_hardware', False)

        pin = int(self.get_parameter('gpio_pin').value)
        rate = float(self.get_parameter('publish_rate').value)
        if rate <= 0:
            raise ValueError('publish_rate must be > 0')
        if self.get_parameter('mock_hardware').value:
            self.pir = SimulatedMotion()
            self.get_logger().warning('PIR: running in MOCK mode')
        else:
            try:
                from gpiozero import MotionSensor
                self.pir = MotionSensor(pin)
            except Exception as e:  # noqa: BLE001 - no GPIO, pin busy
                hardware_unavailable(self, f'PIR sensor on GPIO {pin}', e)
            self.get_logger().info(f'PIR sensor on GPIO {pin}')

        self.motion_pub = self.create_publisher(Bool, '~/motion', 10)
        self.presence = PresenceOutput(self, '~/presence', float(self.get_parameter('hold_time').value),
                                       int(self.get_parameter('trigger_count').value),
                                       float(self.get_parameter('trigger_window').value))
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

    def timer_callback(self):
        try:
            motion = bool(self.pir.motion_detected)
        except Exception as e:  # noqa: BLE001 - GPIO error
            self.get_logger().warning(f'Error reading PIR sensor: {e}', throttle_duration_sec=10.0)
            return
        self.motion_pub.publish(Bool(data=motion))
        self.presence.update(motion)

    def destroy_node(self):
        pir = getattr(self, 'pir', None)
        if pir is not None:
            pir.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PIRNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
