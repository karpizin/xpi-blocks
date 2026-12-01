import rclpy
from rclpy.executors import ExternalShutdownException

from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Range, RelativeHumidity, Temperature
from gpiozero import DistanceSensor, Device
from gpiozero.pins.mock import MockFactory, MockPWMPin
import math
import os
import time
from xpi_commons.hardware import hardware_unavailable


GPIOZERO_SPEED_OF_SOUND = 343.26   # m/s, what gpiozero assumes (dry air at about 20 degC)


def speed_of_sound(temperature_c, relative_humidity=0.0):
    """m/s in air: 331.4 + 0.606 T + 0.0124 RH[%]. Sound is ~0.17 %/degC faster, so a sonar
    calibrated at 20 degC reads 2 m as 2.05 m at 5 degC and as 1.96 m at 35 degC."""
    return 331.4 + 0.606 * temperature_c + 0.0124 * 100.0 * relative_humidity


class _SimulatedDistanceSensor:
    """Mock-mode stand-in for gpiozero.DistanceSensor: a slowly sweeping distance.

    gpiozero's DistanceSensor on mock pins never sees an echo and blocks forever.
    """

    def __init__(self, max_distance):
        self.max_distance = max_distance
        self.speed_of_sound = GPIOZERO_SPEED_OF_SOUND

    @property
    def distance(self):
        phase = (math.sin(time.monotonic() * 0.5) + 1.0) / 2.0   # 0..1
        return 0.1 + phase * (self.max_distance - 0.1)

    def close(self):
        pass


class SonarNode(SensorNode):
    """
    ROS2 Node for HC-SR04 Ultrasonic Sensor using gpiozero.
    Publishes: ~/range (sensor_msgs/Range)
    """

    def __init__(self):
        super().__init__('sonar_node')

        # 1. Parameters
        self.declare_parameter('trigger_pin', 23)
        self.declare_parameter('echo_pin', 24)
        self.declare_parameter('max_distance', 2.0)  # Meters
        self.declare_parameter('frame_id', 'sonar_link')
        self.declare_parameter('update_rate', 10.0)  # Hz
        self.declare_parameter('fov', 0.52) # ~30 degrees in radians
        self.declare_parameter('mock_hardware', False)
        self.declare_parameter('temperature', 20.0)          # degC, until temperature_topic speaks
        self.declare_parameter('temperature_topic', '')      # sensor_msgs/Temperature
        self.declare_parameter('humidity_topic', '')         # sensor_msgs/RelativeHumidity, 0..1

        # 2. Config
        trig = self.get_parameter('trigger_pin').value
        echo = self.get_parameter('echo_pin').value
        self.max_dist = self.get_parameter('max_distance').value
        self.frame_id = self.get_parameter('frame_id').value
        rate = self.get_parameter('update_rate').value
        self.fov = self.get_parameter('fov').value
        mock_mode = self.get_parameter('mock_hardware').value

        # 3. Hardware Init
        if mock_mode or os.environ.get('GPIOZERO_PIN_FACTORY') == 'mock':
            self.get_logger().warn('Running in MOCK mode.')
            Device.pin_factory = MockFactory(pin_class=MockPWMPin)

        try:
            if mock_mode or os.environ.get('GPIOZERO_PIN_FACTORY') == 'mock':
                self.sensor = _SimulatedDistanceSensor(self.max_dist)
            else:
                # partial=True: start publishing without waiting for a full queue of readings
                # (with partial=False a disconnected sensor blocks the constructor forever)
                self.sensor = DistanceSensor(
                    echo=echo,
                    trigger=trig,
                    max_distance=self.max_dist,
                    partial=True
                )
            self.get_logger().info(f'HC-SR04 initialized (Trig={trig}, Echo={echo})')
        except Exception as e:
            if not mock_mode:
                hardware_unavailable(self, 'HC-SR04 sonar GPIO', e)
            self.get_logger().error(f'Failed to init sensor: {e}')
            self.sensor = None

        # 4. Speed of sound from the air temperature (and humidity)
        self.air_temperature = float(self.get_parameter('temperature').value)
        self.air_humidity = 0.0
        if not -40.0 <= self.air_temperature <= 85.0:
            raise ValueError(f'temperature must be -40..85 degC, got {self.air_temperature}')
        self.apply_speed_of_sound()
        self.get_logger().info(f'speed of sound {self.speed:.1f} m/s at {self.air_temperature:g} degC')
        topic = self.get_parameter('temperature_topic').value
        if topic:
            self.create_subscription(Temperature, topic, self.on_temperature, 10)
        topic = self.get_parameter('humidity_topic').value
        if topic:
            self.create_subscription(RelativeHumidity, topic, self.on_humidity, 10)

        # 5. Publisher & Timer
        self.pub = self.create_publisher(Range, '~/range', 10)
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

    def apply_speed_of_sound(self):
        self.speed = speed_of_sound(self.air_temperature, self.air_humidity)
        if self.sensor is not None and hasattr(self.sensor, 'speed_of_sound'):
            self.sensor.speed_of_sound = self.speed      # gpiozero converts echo time with it

    def on_temperature(self, msg):
        if -40.0 <= msg.temperature <= 85.0:             # ignore NaN and broken readings
            self.air_temperature = float(msg.temperature)
            self.apply_speed_of_sound()

    def on_humidity(self, msg):
        if 0.0 <= msg.relative_humidity <= 1.0:
            self.air_humidity = float(msg.relative_humidity)
            self.apply_speed_of_sound()

    def timer_callback(self):
        if not self.sensor:
            return

        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        
        # HC-SR04 specs
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = self.fov
        msg.min_range = 0.02 # 2cm
        msg.max_range = self.max_dist

        # Read distance (gpiozero returns value in meters)
        # It handles timeouts internally and returns 1.0 (scaled) if out of range, 
        # but we should check documentation. Actually gpiozero returns value between 0 and max_distance.
        # If it fails/timeouts, it might return None or max_distance depending on version.
        
        try:
            dist = self.sensor.distance
            msg.range = float(dist)
            self.pub.publish(msg)
        except Exception as e:
            self.get_logger().debug(f'Read error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = SonarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.sensor:
            node.sensor.close()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
