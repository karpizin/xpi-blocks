#!/usr/bin/env python3
import math
import time

import rclpy
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import String, ColorRGBA
from sensor_msgs.msg import Range

# Gesture codes of the apds9960 library (apds9960/const.py); here so the module loads without it
APDS9960_DIR_LEFT, APDS9960_DIR_RIGHT, APDS9960_DIR_UP = 1, 2, 3
APDS9960_DIR_DOWN, APDS9960_DIR_NEAR, APDS9960_DIR_FAR = 4, 5, 6


class _SimulatedAPDS9960:
    """mock_hardware: warm room light, a hand approaching every 6 s, a LEFT swipe now and then."""

    def __init__(self):
        self.t0 = time.monotonic()
        self.next_gesture = 5.0

    def _t(self):
        return time.monotonic() - self.t0

    def readRedLight(self):  # noqa: N802 - the library's names
        return 120

    def readGreenLight(self):  # noqa: N802
        return 100

    def readBlueLight(self):  # noqa: N802
        return 70

    def readAmbientLight(self):  # noqa: N802
        return 300

    def readProximity(self):  # noqa: N802
        return int(max(0.0, 255 * math.sin(self._t() * math.pi / 6.0)))

    def isGestureAvailable(self):  # noqa: N802
        return self._t() >= self.next_gesture

    def readGesture(self):  # noqa: N802
        self.next_gesture = self._t() + 10.0
        return APDS9960_DIR_LEFT


def proximity_to_range(prox, min_range=0.01, max_range=0.20):
    """Rough distance from the 0-255 proximity count: the count grows as an object comes
    closer (it used to be mapped the other way round, a hand on the sensor read as far away).
    0 = nothing in front: +inf (REP 117). Reflectivity changes the count a lot, so treat this as
    near / far rather than a measurement."""
    if prox <= 0:
        return float('inf')
    return max(min_range, max_range * (1.0 - min(prox, 255) / 255.0))


class APDS9960Node(SensorNode):
    def __init__(self):
        super().__init__('apds9960_node')
        
        # Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('polling_rate', 10.0) # Hz
        self.declare_parameter('enable_color', True)
        self.declare_parameter('enable_prox', True)
        self.declare_parameter('enable_gesture', True)
        self.declare_parameter('mock_hardware', False)

        self.i2c_bus_id = self.get_parameter('i2c_bus').value
        self.polling_rate = self.get_parameter('polling_rate').value
        self.enable_color = self.get_parameter('enable_color').value
        self.enable_prox = self.get_parameter('enable_prox').value
        self.enable_gesture = self.get_parameter('enable_gesture').value

        # Publishers
        if self.enable_color:
            self.color_pub = self.create_publisher(ColorRGBA, '~/color_raw', 10)
        
        if self.enable_prox:
            self.prox_pub = self.create_publisher(Range, '~/proximity', 10)
            
        if self.enable_gesture:
            self.gesture_pub = self.create_publisher(String, '~/gesture', 10)

        # Hardware Init
        if self.get_parameter('mock_hardware').value:
            self.apds = _SimulatedAPDS9960()
            self.get_logger().warning('APDS-9960: running in MOCK mode')
        else:
            try:
                import smbus2
                from apds9960 import APDS9960
                self.bus = smbus2.SMBus(self.i2c_bus_id)
                self.apds = APDS9960(self.bus)
                self.apds.resetGestureParameters()
                self.apds.enablePower()
                if self.enable_color:
                    self.apds.enableLightSensor()
                if self.enable_prox:
                    self.apds.enableProximitySensor()
                if self.enable_gesture:
                    self.apds.enableGestureSensor()
            except Exception as e:  # noqa: BLE001 - library missing, no device at 0x39
                hardware_unavailable(self, f'APDS-9960 at 0x39 on I2C bus {self.i2c_bus_id}', e)
        self.get_logger().info(f"APDS-9960 Initialized on Bus {self.i2c_bus_id} (color "
                               f"{self.enable_color}, proximity {self.enable_prox}, "
                               f"gesture {self.enable_gesture})")

        # Timer
        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def timer_callback(self):
        try:
            # 1. Read Color
            if self.enable_color:
                r = self.apds.readRedLight()
                g = self.apds.readGreenLight()
                b = self.apds.readBlueLight()
                c = self.apds.readAmbientLight()
                
                msg = ColorRGBA()
                msg.r = float(r)
                msg.g = float(g)
                msg.b = float(b)
                msg.a = float(c) # Use alpha channel for Clear/Ambient
                self.color_pub.publish(msg)

            # 2. Read Proximity
            if self.enable_prox:
                prox = self.apds.readProximity()
                # Publish as Range
                range_msg = Range()
                range_msg.header.stamp = self.get_clock().now().to_msg()
                range_msg.header.frame_id = "apds9960_frame"
                range_msg.radiation_type = Range.INFRARED
                range_msg.min_range = 0.01
                range_msg.max_range = 0.20
                range_msg.range = proximity_to_range(prox, range_msg.min_range, range_msg.max_range)
                self.prox_pub.publish(range_msg)

            # 3. Read Gesture
            if self.enable_gesture:
                if self.apds.isGestureAvailable():
                    motion = self.apds.readGesture()
                    gesture_name = self.decode_gesture(motion)
                    if gesture_name:
                        self.get_logger().info(f"Gesture Detected: {gesture_name}")
                        self.gesture_pub.publish(String(data=gesture_name))

        except Exception as e:
            self.get_logger().warning(f"Error reading APDS-9960: {e}", throttle_duration_sec=10.0)

    def decode_gesture(self, gesture_code):
        if gesture_code == APDS9960_DIR_UP:
            return "UP"
        elif gesture_code == APDS9960_DIR_DOWN:
            return "DOWN"
        elif gesture_code == APDS9960_DIR_LEFT:
            return "LEFT"
        elif gesture_code == APDS9960_DIR_RIGHT:
            return "RIGHT"
        elif gesture_code == APDS9960_DIR_NEAR:
            return "NEAR"
        elif gesture_code == APDS9960_DIR_FAR:
            return "FAR"
        return None

def main(args=None):
    rclpy.init(args=args)
    node = APDS9960Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
