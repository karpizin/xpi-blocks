#!/usr/bin/env python3

from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import BatteryState
from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_commons.run import run_node

class SW6106Node(SensorNode):
    """
    ROS2 Node for SW6106 Power Bank IC (found in Waveshare Battery HAT).
    I2C Address: 0x3C
    """
    def __init__(self):
        super().__init__('sw6106_node')
        
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x3C)
        self.declare_parameter('update_rate', 1.0)
        
        self.bus_num = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('i2c_address').value
        rate = self.get_parameter('update_rate').value
        
        # No bus or no chip stops the node: a missing battery HAT must not look like a silent one
        self.bus = None
        try:
            self.bus = get_smbus(self.bus_num)
            self.bus.read_byte_data(self.address, 0x08)
        except Exception as e:  # noqa: BLE001 - no bus or any bus error
            if self.bus is not None:
                self.bus.close()
            hardware_unavailable(self, f'SW6106 at 0x{self.address:02X} on I2C bus {self.bus_num}', e)
        self.get_logger().info(f"SW6106 initialized on bus {self.bus_num} at 0x{self.address:02X}")

        self.battery_pub = self.create_publisher(BatteryState, '~/battery', 10)
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

    def read_word(self, reg):
        # SW6106 uses standard I2C word reading
        return self.bus.read_word_data(self.address, reg)

    def timer_callback(self):
        try:
            # Register 0x08: Battery capacity percentage
            percentage = self.bus.read_byte_data(self.address, 0x08)
            
            # Register 0x0A-0x0B: Voltage (in mV)
            v_raw = self.read_word(0x0A)
            voltage = float(v_raw) / 1000.0
            
            # Register 0x0C-0x0D: Current (in mA)
            i_raw = self.read_word(0x0C)
            current = float(i_raw) / 1000.0

            msg = BatteryState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.voltage = voltage
            msg.current = current
            msg.percentage = float(percentage) / 100.0
            msg.present = True
            
            # Charging status from register 0x01
            status = self.bus.read_byte_data(self.address, 0x01)
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING if (status & 0x01) else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            
            self.battery_pub.publish(msg)
        except Exception as e:  # noqa: BLE001 - a bus error: no reading this time
            self.get_logger().warning(f"SW6106: read error: {e}", throttle_duration_sec=10.0)

def main(args=None):
    return run_node(SW6106Node, args)

if __name__ == '__main__':
    main()
