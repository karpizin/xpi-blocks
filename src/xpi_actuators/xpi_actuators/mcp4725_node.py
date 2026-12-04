#!/usr/bin/env python3
from rclpy.node import Node
from std_msgs.msg import Float32
from xpi_commons.numeric import clamp_finite
from xpi_commons.run import run_node

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import blinka_i2c


class _SimulatedDAC:
    """mock_hardware: remembers the value; ~/cmd_* still logs what would be output."""
    raw_value = 0

class MCP4725Node(Node):
    """
    ROS2 Node for MCP4725 12-bit Digital-to-Analog Converter (DAC) via I2C.
    Outputs analog voltage between 0 and VCC (usually 3.3V or 5V).
    """
    def __init__(self):
        super().__init__('mcp4725_node')
        
        # Parameters
        self.declare_parameter('i2c_address', 0x62) # Default is 0x62, can be 0x63
        self.declare_parameter('vcc', 3.3) # Reference voltage for conversion
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('mock_hardware', False)
        
        self.address = self.get_parameter('i2c_address').value
        self.vcc = self.get_parameter('vcc').value

        if not self.vcc > 0:
            raise ValueError(f'vcc must be > 0 V, got {self.vcc}')
        bus = int(self.get_parameter('i2c_bus').value)

        # Hardware Init
        if self.get_parameter('mock_hardware').value:
            self.dac = _SimulatedDAC()
            self.get_logger().warning('MCP4725: running in MOCK mode')
        else:
            try:
                import adafruit_mcp4725
                self.dac = adafruit_mcp4725.MCP4725(blinka_i2c(bus), address=self.address)
            except Exception as e:  # noqa: BLE001 - library missing, no device
                hardware_unavailable(self, f'MCP4725 DAC at 0x{self.address:02X} on I2C bus {bus}', e)
        self.get_logger().info(f"MCP4725 DAC initialized at 0x{self.address:02X} (VCC: {self.vcc}V)")

        # Subscriber
        # Expects a normalized value from 0.0 to 1.0 (0V to VCC)
        self.create_subscription(Float32, '~/cmd_normalized', self.cmd_callback, 10)
        
        # Optional: direct voltage command
        self.create_subscription(Float32, '~/cmd_voltage', self.voltage_callback, 10)

    def cmd_callback(self, msg):
        """Sets DAC output based on 0.0 to 1.0 scale"""
        val = clamp_finite(msg.data, 0.0, 1.0)
        if val is None:
            self._reject(msg.data, 'cmd_normalized')
            return
        # 12-bit resolution = 0 to 4095
        raw_value = int(val * 4095)
        self._set_dac(raw_value)

    def voltage_callback(self, msg):
        """Sets DAC output based on target voltage"""
        val = clamp_finite(msg.data, 0.0, self.vcc)
        if val is None:
            self._reject(msg.data, 'cmd_voltage')
            return
        raw_value = int((val / self.vcc) * 4095)
        self._set_dac(raw_value)

    def _reject(self, value, topic):
        """A non-finite command is dropped: the output keeps its last good value."""
        self.get_logger().warning(f'MCP4725: ignoring non-finite ~/{topic} value {value}',
                                  throttle_duration_sec=5.0)

    def _set_dac(self, raw_value):
        try:
            self.dac.raw_value = raw_value
            # self.get_logger().debug(f"DAC set to raw: {raw_value}")
        except Exception as e:
            self.get_logger().warning(f"DAC Write Error: {e}", throttle_duration_sec=10.0)

    def destroy_node(self):
        # Reset to 0V on exit for safety
        if hasattr(self, 'dac'):
            try:
                self.dac.raw_value = 0
            except Exception as e:  # noqa: BLE001 - the bus may already be gone
                self.get_logger().warning(f'could not set the DAC to 0 V on exit: {e}')
        super().destroy_node()

def main(args=None):
    return run_node(MCP4725Node, args)

if __name__ == '__main__':
    main()
