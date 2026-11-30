#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Temperature
import os
import subprocess

HWMON = '/sys/class/hwmon'


def find_ds3231_temp(bus_id, hwmon=HWMON):
    """temp1_input of the DS3231 on I2C bus bus_id (device 1-0068 for bus 1), or None.

    Found by name, not as hwmon0: hwmon0 is usually the CPU (cpu_thermal) on a Pi.
    """
    try:
        entries = sorted(os.listdir(hwmon))
    except OSError:
        return None
    for h in entries:
        try:
            with open(os.path.join(hwmon, h, 'name')) as f:
                if 'ds3231' not in f.read():
                    continue
        except OSError:
            continue
        device = os.path.basename(os.path.realpath(os.path.join(hwmon, h, 'device')))
        if device.startswith(f'{bus_id}-'):
            return os.path.join(hwmon, h, 'temp1_input')
    return None


class RTCMonitorNode(Node):
    """
    ROS2 Node for monitoring Real-Time Clock modules (DS3231).
    It publishes the internal temperature of the DS3231 and system/hardware clock status.
    """
    def __init__(self):
        super().__init__('rtc_monitor_node')

        # Parameters
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('polling_rate', 0.1) # Once every 10 seconds
        self.declare_parameter('frame_id', 'rtc_link')

        self.bus_id = self.get_parameter('i2c_bus').value
        self.rate = self.get_parameter('polling_rate').value
        self.frame_id = self.get_parameter('frame_id').value

        # Publishers
        self.temp_pub = self.create_publisher(Temperature, '~/internal_temperature', 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)

        # Check if RTC is visible in system (hwclock)
        self.timer = self.create_timer(1.0 / self.rate, self.timer_callback)
        self.get_logger().info("RTC Monitor Node started.")

    def _get_rtc_temp(self):
        """
        Reads the temperature from DS3231 internal sensor.
        Note: Requires the module to be bound to the kernel driver.
        The temperature is often exposed via sysfs if the driver is loaded.
        """
        temp_path = find_ds3231_temp(self.bus_id)
        if temp_path is None:
            return None
        if os.path.exists(temp_path):
            try:
                with open(temp_path, 'r') as f:
                    return float(f.read()) / 1000.0
            except (OSError, ValueError):
                return None
        return None

    def timer_callback(self):
        # 1. Monitor Temperature (Specific to DS3231)
        temp = self._get_rtc_temp()
        if temp is not None:
            t_msg = Temperature()
            t_msg.header.stamp = self.get_clock().now().to_msg()
            t_msg.header.frame_id = self.frame_id
            t_msg.temperature = temp
            self.temp_pub.publish(t_msg)

        # 2. Monitor Clock Sync
        try:
            # Check hwclock vs system clock
            res = subprocess.check_output(["hwclock", "--show"], stderr=subprocess.STDOUT).decode()
            self.status_pub.publish(String(data=f"RTC OK: {res.strip()}"))
        except Exception as e:
            self.status_pub.publish(String(data=f"RTC Error: {str(e).strip()}"))

def main(args=None):
    rclpy.init(args=args)
    node = RTCMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
