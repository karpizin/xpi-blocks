#!/usr/bin/env python3
import rclpy
from xpi_commons.sensor_node import SensorNode
from sensor_msgs.msg import BatteryState

# Full-scale shunt voltage of each PGA setting (adafruit_ina219.Gain values 0..3)
SHUNT_RANGES_V = (0.04, 0.08, 0.16, 0.32)


def ina219_calibration(shunt_ohms, max_amps):
    """Calibration for a shunt and the largest expected current (INA219 datasheet, 8.5.1).

    Returns (gain, calibration, current_lsb_mA, power_lsb_W). The PGA is the smallest range that
    holds max_amps * shunt_ohms; the current LSB is the finest one that still reaches max_amps.
    """
    if shunt_ohms <= 0 or max_amps <= 0:
        raise ValueError(f'shunt_ohms and max_amps must be positive, got {shunt_ohms}, {max_amps}')
    v_shunt = max_amps * shunt_ohms
    gain = next((g for g, v in enumerate(SHUNT_RANGES_V) if v_shunt <= v * (1 + 1e-9)), None)
    if gain is None:
        raise ValueError(f'{max_amps} A through {shunt_ohms} ohm is {v_shunt * 1000:.0f} mV, '
                         'above the 320 mV the INA219 can measure: use a smaller shunt')
    current_lsb = max_amps / 32767                          # A per bit
    cal = int(0.04096 / (current_lsb * shunt_ohms)) & 0xFFFE  # bit 0 of the register is unused
    cal = max(2, min(cal, 0xFFFE))
    current_lsb = 0.04096 / (cal * shunt_ohms)
    return gain, cal, current_lsb * 1000, 20 * current_lsb


class INA219Node(SensorNode):
    def __init__(self):
        super().__init__('ina219_node')
        
        # Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x40)   # 0x40..0x4F (A0/A1)
        self.declare_parameter('polling_rate', 10.0)
        self.declare_parameter('shunt_ohms', 0.1)
        self.declare_parameter('max_amps', 3.2) # Used for calibration calculation

        self.polling_rate = self.get_parameter('polling_rate').value
        # The library calibrates for 0.1 ohm / 3.2 A; any other shunt or range needs its own
        # calibration, or the current reads wrong by the ratio of the shunts.
        self.calibration = ina219_calibration(float(self.get_parameter('shunt_ohms').value),
                                              float(self.get_parameter('max_amps').value))

        # Publishers
        self.battery_pub = self.create_publisher(BatteryState, '~/battery_state', 10)

        # Hardware Init
        try:
            # imported here so the calibration math is testable without Blinka
            from adafruit_ina219 import INA219, BusVoltageRange
            from xpi_commons.i2c_helper import blinka_i2c
            self.sensor = INA219(blinka_i2c(self.get_parameter('i2c_bus').value),
                                 int(self.get_parameter('i2c_address').value))
            gain, cal, current_lsb_ma, power_lsb_w = self.calibration
            self.sensor.bus_voltage_range = BusVoltageRange.RANGE_32V
            self.sensor.gain = gain
            self.sensor.calibration = cal  # writes the register; current/power use the LSBs below
            self.sensor._current_lsb = current_lsb_ma
            self.sensor._power_lsb = power_lsb_w
            
            # Optional Config (can be exposed as params later)
            # self.sensor.bus_adc_resolution = ADCResolution.ADCRES_12BIT_32S
            
            self.get_logger().info("INA219 Power Monitor Initialized")
            
        except Exception as e:
            self.get_logger().error(f"Failed to initialize INA219: {e}")
            return

        # Timer
        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def timer_callback(self):
        try:
            bus_voltage = self.sensor.bus_voltage # V
            current_ma = self.sensor.current       # mA
            
            msg = BatteryState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "ina219_link"
            
            msg.voltage = float(bus_voltage)
            # ROS uses Amps. Adafruit returns mA.
            # ROS convention: Negative current is discharging (powering the robot).
            # INA219 convention depends on wiring. Assuming Vin- goes to Load, positive means current flows to load.
            # So we invert it to match ROS standard (Discharging = Negative).
            msg.current = -1.0 * (float(current_ma) / 1000.0) 
            
            msg.present = True
            # unknown to a current monitor: NaN as BatteryState specifies (not 0 %)
            msg.percentage = float('nan')
            msg.charge = msg.capacity = msg.design_capacity = float('nan')
            msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
            msg.location = "main_battery"
            
            self.battery_pub.publish(msg)

        except Exception as e:
            self.get_logger().warning(f"Error reading INA219: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = INA219Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
