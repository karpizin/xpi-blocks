#!/usr/bin/env python3
import math
import time

import rclpy
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import blinka_i2c
from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, Int32

READY_TIMEOUT = 5.0     # s for the first sample after start (drive mode 1: one per second)


class _SimulatedCCS811:
    """mock_hardware: eCO2 400-1200 ppm, TVOC 0-300 ppb."""
    data_ready = True

    def __init__(self):
        self.t0 = time.monotonic()

    def _level(self):
        return abs(math.sin((time.monotonic() - self.t0) / 60.0))

    @property
    def eco2(self):
        return int(400 + 800 * self._level())

    @property
    def tvoc(self):
        return int(300 * self._level())


class CCS811Node(SensorNode):
    def __init__(self):
        super().__init__('ccs811_node')
        
        # Parameters
        self.declare_parameter('polling_rate', 1.0) # 1Hz is recommended for CCS811 drive modes
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x5A)   # 0x5B with ADDR high
        self.declare_parameter('mock_hardware', False)
        self.polling_rate = self.get_parameter('polling_rate').value
        bus = int(self.get_parameter('i2c_bus').value)
        address = int(self.get_parameter('i2c_address').value)

        # Publishers
        self.data_pub = self.create_publisher(Float32MultiArray, '~/data', 10)
        self.eco2_pub = self.create_publisher(Int32, '~/eco2', 10)
        self.tvoc_pub = self.create_publisher(Int32, '~/tvoc', 10)

        # Hardware Init
        if self.get_parameter('mock_hardware').value:
            self.sensor = _SimulatedCCS811()
            self.get_logger().warning('CCS811: running in MOCK mode')
        else:
            try:
                import adafruit_ccs811
                self.sensor = adafruit_ccs811.CCS811(blinka_i2c(bus), address=address)
                # first sample; it used to wait for it forever
                deadline = time.monotonic() + READY_TIMEOUT
                while not self.sensor.data_ready:
                    if time.monotonic() > deadline:
                        raise OSError(f'no data within {READY_TIMEOUT:g} s')
                    time.sleep(0.1)
            except Exception as e:  # noqa: BLE001 - library missing, no device, WAKE not low
                hardware_unavailable(self, f'CCS811 at 0x{address:02X} on I2C bus {bus} '
                                     '(is WAKE tied to GND?)', e)
            self.get_logger().info("CCS811 Air Quality Sensor Initialized")

        # Timer
        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def timer_callback(self):
        try:
            if self.sensor.data_ready:
                eco2 = self.sensor.eco2
                tvoc = self.sensor.tvoc
                
                # Publish Combined
                msg = Float32MultiArray()
                msg.data = [float(eco2), float(tvoc)]
                
                dim = MultiArrayDimension()
                dim.label = "eCO2_ppm_TVOC_ppb"
                dim.size = 2
                dim.stride = 2
                msg.layout.dim = [dim]
                
                self.data_pub.publish(msg)
                
                # Publish Individual
                self.eco2_pub.publish(Int32(data=eco2))
                self.tvoc_pub.publish(Int32(data=tvoc))
            else:
                # Sensor internal clock stretching or not ready yet
                pass

        except Exception as e:
            self.get_logger().warning(f"Error reading CCS811: {e}", throttle_duration_sec=10.0)

def main(args=None):
    rclpy.init(args=args)
    node = CCS811Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
