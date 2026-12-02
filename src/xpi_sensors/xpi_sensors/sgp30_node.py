#!/usr/bin/env python3
import math
import time

import rclpy
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import blinka_i2c
from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import Int32, Float32MultiArray

class _SimulatedSGP30:
    """mock_hardware: eCO2 400-1000 ppm, TVOC 0-200 ppb, raw signals."""
    serial_number = [0x0000, 0x0123, 0x4567]

    def __init__(self):
        self.t0 = time.monotonic()
        self.raw_H2 = 13000
        self.raw_ethanol = 18000

    def iaq_init(self):
        pass

    def iaq_measure(self):
        level = abs(math.sin((time.monotonic() - self.t0) / 60.0))
        return int(400 + 600 * level), int(200 * level)


class SGP30Node(SensorNode):
    """
    ROS2 Driver for SGP30 Gas Sensor (TVOC and eCO2) via I2C.
    Highly reliable sensor for indoor air quality.
    """
    def __init__(self):
        super().__init__('sgp30_node')
        
        # Parameters
        self.declare_parameter('polling_rate', 1.0) # 1Hz recommended for SGP30
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('mock_hardware', False)
        self.polling_rate = self.get_parameter('polling_rate').value
        bus = int(self.get_parameter('i2c_bus').value)

        # Publishers
        self.eco2_pub = self.create_publisher(Int32, '~/eco2', 10)
        self.tvoc_pub = self.create_publisher(Int32, '~/tvoc', 10)
        self.raw_pub = self.create_publisher(Float32MultiArray, '~/raw_signals', 10)

        # Hardware Init
        if self.get_parameter('mock_hardware').value:
            self.sgp30 = _SimulatedSGP30()
            self.get_logger().warning('SGP30: running in MOCK mode')
        else:
            try:
                import adafruit_sgp30
                self.sgp30 = adafruit_sgp30.Adafruit_SGP30(blinka_i2c(bus))
                # It takes ~15 seconds to give valid readings.
                self.sgp30.iaq_init()
            except Exception as e:  # noqa: BLE001 - library missing, no device at 0x58
                hardware_unavailable(self, f'SGP30 at 0x58 on I2C bus {bus}', e)
        self.get_logger().info("SGP30 initialized. Serial: " +
                               str([hex(i) for i in self.sgp30.serial_number]))

        # Timer
        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)
        self.start_time = time.time()

    def timer_callback(self):
        try:
            eco2, tvoc = self.sgp30.iaq_measure()
            
            # Publish eCO2 (ppm)
            msg_eco2 = Int32()
            msg_eco2.data = int(eco2)
            self.eco2_pub.publish(msg_eco2)
            
            # Publish TVOC (ppb)
            msg_tvoc = Int32()
            msg_tvoc.data = int(tvoc)
            self.tvoc_pub.publish(msg_tvoc)
            
            # Publish Raw H2 and Ethanol for advanced users
            msg_raw = Float32MultiArray()
            msg_raw.data = [float(self.sgp30.raw_H2), float(self.sgp30.raw_ethanol)]
            self.raw_pub.publish(msg_raw)

            elapsed = time.time() - self.start_time
            if elapsed < 15:
                self.get_logger().debug(f"SGP30 Warming up... {int(15-elapsed)}s left")
            else:
                self.get_logger().debug(f"eCO2: {eco2} ppm, TVOC: {tvoc} ppb")

        except Exception as e:
            self.get_logger().warning(f"Error reading SGP30: {e}", throttle_duration_sec=10.0)

def main(args=None):
    rclpy.init(args=args)
    node = SGP30Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
