#!/usr/bin/env python3
import math
import time

import rclpy

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import blinka_i2c
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import Illuminance
from std_msgs.msg import Float32

GAINS = {'LOW': 'GAIN_LOW', 'MEDIUM': 'GAIN_MED', 'HIGH': 'GAIN_HIGH', 'MAX': 'GAIN_MAX'}
INTEGRATION_TIMES = ('100MS', '200MS', '300MS', '400MS', '500MS', '600MS')


class _SimulatedTSL2591:
    """mock_hardware: daylight through a window, 50-500 lux."""

    def __init__(self):
        self.t0 = time.monotonic()

    @property
    def lux(self):
        return 275.0 + 225.0 * math.sin((time.monotonic() - self.t0) / 20.0)

    @property
    def infrared(self):
        return int(self.lux * 4)

    @property
    def visible(self):
        return int(self.lux * 20)


class TSL2591Node(SensorNode):
    """
    ROS2 Node for the TSL2591 High Dynamic Range Light Sensor.
    Publishes Illuminance (Lux) and Infrared level.
    """
    def __init__(self):
        super().__init__('tsl2591_node')
        
        # Parameters
        self.declare_parameter('polling_rate', 2.0) # Hz
        self.declare_parameter('gain', 'MEDIUM') # LOW, MEDIUM, HIGH, MAX
        self.declare_parameter('integration_time', '100MS') # 100MS, 200MS, 300MS, 400MS, 500MS, 600MS
        self.declare_parameter('frame_id', 'tsl2591_link')
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('mock_hardware', False)
        
        self.polling_rate = self.get_parameter('polling_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        gain_str = self.get_parameter('gain').value.upper()
        int_time_str = self.get_parameter('integration_time').value.upper()

        # Publishers
        self.lux_pub = self.create_publisher(Illuminance, '~/illuminance', 10)
        self.ir_pub = self.create_publisher(Illuminance, '~/infrared', 10) # Using Illuminance msg for IR intensity (W/m^2 approx or raw)
        # Note: TSL2591 IR output is raw counts, not directly W/m^2 without cal, but we use Illuminance type for consistency or Float32. 
        # Let's use Float32 for IR raw counts to avoid confusion with Lux.
        self.ir_raw_pub = self.create_publisher(Float32, '~/infrared_raw', 10)

        if gain_str not in GAINS:
            raise ValueError(f"gain must be one of {', '.join(GAINS)}, not '{gain_str}'")
        if int_time_str not in INTEGRATION_TIMES:
            raise ValueError(f"integration_time must be one of {', '.join(INTEGRATION_TIMES)}, "
                             f"not '{int_time_str}'")
        bus = int(self.get_parameter('i2c_bus').value)

        # Hardware Init
        if self.get_parameter('mock_hardware').value:
            self.sensor = _SimulatedTSL2591()
            self.get_logger().warning('TSL2591: running in MOCK mode')
        else:
            try:
                import adafruit_tsl2591
                self.sensor = adafruit_tsl2591.TSL2591(blinka_i2c(bus))
                self.sensor.gain = getattr(adafruit_tsl2591, GAINS[gain_str])
                self.sensor.integration_time = getattr(adafruit_tsl2591,
                                                       f'INTEGRATIONTIME_{int_time_str}')
            except Exception as e:  # noqa: BLE001 - library missing, no device at 0x29
                hardware_unavailable(self, f'TSL2591 at 0x29 on I2C bus {bus}', e)
        self.get_logger().info(f"TSL2591 Initialized. Gain: {gain_str}, Int. Time: {int_time_str}")

        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def timer_callback(self):
        try:
            # Read data
            lux = self.sensor.lux
            infrared = self.sensor.infrared
            visible = self.sensor.visible
            
            current_time = self.get_clock().now().to_msg()
            
            # Lux
            lux_msg = Illuminance()
            lux_msg.header.stamp = current_time
            lux_msg.header.frame_id = self.frame_id
            if lux is None:          # saturated: published as 0 before, which reads as darkness
                self.get_logger().warning('TSL2591 saturated: lower gain / integration_time',
                                          throttle_duration_sec=10.0)
                return
            lux_msg.illuminance = float(lux)
            self.lux_pub.publish(lux_msg)
            
            # IR (Raw)
            ir_msg = Float32()
            ir_msg.data = float(infrared)
            self.ir_raw_pub.publish(ir_msg)
            
            # Log
            self.get_logger().debug(f"Lux: {lux:.2f}, IR: {infrared}, Visible: {visible}")

        except Exception as e:
            self.get_logger().warning(f"Error reading TSL2591: {e}", throttle_duration_sec=10.0)

def main(args=None):
    rclpy.init(args=args)
    node = TSL2591Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
