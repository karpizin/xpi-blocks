#!/usr/bin/env python3
import math
import time

import rclpy
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import blinka_i2c
from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

class _SimulatedAS7341:
    """mock_hardware: a warm-white light (more red than blue), slowly dimming and brightening."""
    SHAPE = {'415nm': 0.2, '445nm': 0.4, '480nm': 0.5, '515nm': 0.6, '555nm': 0.8,
             '590nm': 0.9, '630nm': 1.0, '680nm': 0.8, 'clear': 2.5, 'nir': 0.3}

    def __init__(self):
        self.t0 = time.monotonic()

    def __getattr__(self, name):
        key = name[len('channel_'):] if name.startswith('channel_') else None
        if key not in self.SHAPE:
            raise AttributeError(name)
        level = 1000.0 + 500.0 * math.sin((time.monotonic() - self.t0) / 15.0)
        return int(level * self.SHAPE[key])


class AS7341Node(SensorNode):
    def __init__(self):
        super().__init__('as7341_node')
        
        # Parameters
        self.declare_parameter('polling_rate', 10.0)
        self.declare_parameter('gain', 3) # 3 corresponds to 16x gain usually
        self.declare_parameter('integration_time', 29) # Default ~2.78ms * (29+1) = ~83ms
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('mock_hardware', False)

        self.polling_rate = self.get_parameter('polling_rate').value
        self.gain_val = self.get_parameter('gain').value
        self.itime_val = self.get_parameter('integration_time').value

        # Publishers
        self.spectrum_pub = self.create_publisher(Float32MultiArray, '~/spectrum', 10)

        bus = int(self.get_parameter('i2c_bus').value)

        # Hardware Init
        if self.get_parameter('mock_hardware').value:
            self.sensor = _SimulatedAS7341()
            self.get_logger().warning('AS7341: running in MOCK mode')
        else:
            try:
                from adafruit_as7341 import AS7341
                self.sensor = AS7341(blinka_i2c(bus))
            except Exception as e:  # noqa: BLE001 - library missing, no device at 0x39
                hardware_unavailable(self, f'AS7341 at 0x39 on I2C bus {bus}', e)
            # Adafruit lib exposes .gain and .atime
            try:
                self.sensor.gain = self.gain_val
                self.sensor.atime = self.itime_val
            except Exception as p_err:  # noqa: BLE001 - value the library rejects
                self.get_logger().warning(f"Could not set advanced params: {p_err}")
            self.get_logger().info("AS7341 Spectral Sensor Initialized")

        # Timer
        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def timer_callback(self):
        try:
            # Read all channels
            # The library typically returns them as individual properties
            # We will pack them into an array: F1..F8, Clear, NIR
            
            channels = [
                self.sensor.channel_415nm, # F1
                self.sensor.channel_445nm, # F2
                self.sensor.channel_480nm, # F3
                self.sensor.channel_515nm, # F4
                self.sensor.channel_555nm, # F5
                self.sensor.channel_590nm, # F6
                self.sensor.channel_630nm, # F7
                self.sensor.channel_680nm, # F8
                self.sensor.channel_clear,
                self.sensor.channel_nir
            ]
            
            msg = Float32MultiArray()
            
            # Define Layout
            dim = MultiArrayDimension()
            dim.label = "channels_F1_to_F8_Clear_NIR"
            dim.size = 10
            dim.stride = 10
            msg.layout.dim = [dim]
            
            # Convert to float
            msg.data = [float(x) for x in channels]
            
            self.spectrum_pub.publish(msg)

        except Exception as e:
            self.get_logger().warning(f"Error reading AS7341: {e}", throttle_duration_sec=10.0)

def main(args=None):
    rclpy.init(args=args)
    node = AS7341Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
