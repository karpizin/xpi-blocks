#!/usr/bin/env python3
"""MAX17048 single-cell LiPo fuel gauge (I2C 0x36) -> BatteryState, charge rate, time left and
the chip's own low-battery alert. See max17048.py for the registers."""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_commons.sensor_node import SensorNode
from xpi_sensors import max17048

IDLE_RATE = 0.5          # %/h: below this the cell is neither charging nor discharging


def time_left(soc, rate):
    """(seconds to empty, seconds to full); NaN where it does not apply."""
    if rate < -IDLE_RATE:
        return 3600.0 * max(soc, 0.0) / -rate, math.nan
    if rate > IDLE_RATE:
        return math.nan, 3600.0 * max(100.0 - soc, 0.0) / rate
    return math.nan, math.nan


class MAX17048Node(SensorNode):
    def __init__(self):
        super().__init__('max17048_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', max17048.ADDRESS)
        self.declare_parameter('polling_rate', 1.0)          # Hz
        self.declare_parameter('low_soc_alert', 10)          # %, 1..32: the chip's SOC-low alert
        self.declare_parameter('voltage_alert_min', 0.0)     # V, 0 = off
        self.declare_parameter('voltage_alert_max', 5.1)     # V, 5.1 = off
        self.declare_parameter('rate_smoothing', 0.2)        # 0..1, weight of a new charge-rate sample
        self.declare_parameter('frame_id', 'battery_link')
        self.declare_parameter('location', 'main_battery')
        self.declare_parameter('mock_hardware', False)

        self.polling_rate = float(self.get_parameter('polling_rate').value)
        if self.polling_rate <= 0:
            raise ValueError('polling_rate must be > 0')
        self.alpha = float(self.get_parameter('rate_smoothing').value)
        if not 0 < self.alpha <= 1:
            raise ValueError('rate_smoothing must be in (0, 1]')
        self.low_soc = int(self.get_parameter('low_soc_alert').value)
        v_min = float(self.get_parameter('voltage_alert_min').value)
        v_max = float(self.get_parameter('voltage_alert_max').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.location = self.get_parameter('location').value
        bus_id = int(self.get_parameter('i2c_bus').value)
        address = int(self.get_parameter('i2c_address').value)
        mock = bool(self.get_parameter('mock_hardware').value)
        if not 1 <= self.low_soc <= 32:
            raise ValueError(f'low_soc_alert must be 1..32 %, got {self.low_soc}')
        try:
            self.bus = None if mock else get_smbus(bus_id, mock=False)
            if self.bus is None or getattr(self.bus, 'mock_mode', False):     # also XPI_MOCK_I2C=1
                mock, self.bus = True, max17048.SimulatedBus(time.monotonic)
            self.gauge = max17048.MAX17048(self.bus, address)
            version = self.gauge.version()
            self.gauge.set_soc_alert(self.low_soc)
            self.gauge.set_voltage_alerts(v_min, v_max)
        except Exception as e:  # noqa: BLE001 - no bus, NACK, wrong chip
            hardware_unavailable(self, f'MAX17048 at 0x{address:02X} on I2C bus {bus_id}', e)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.battery_pub = self.create_publisher(BatteryState, '~/battery_state', 10)
        self.rate_pub = self.create_publisher(Float32, '~/charge_rate', 10)
        self.empty_pub = self.create_publisher(Float32, '~/time_to_empty', 10)
        self.full_pub = self.create_publisher(Float32, '~/time_to_full', 10)
        self.alert_pub = self.create_publisher(Bool, '~/low_battery', latched)
        self.rate = None
        self.alert = None
        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)
        self.get_logger().info(f'MAX17048 (version 0x{version:04X}) at 0x{address:02X} on bus {bus_id}, '
                               f'low-battery alert below {self.low_soc} %{" (MOCK)" if mock else ""}')

    def timer_callback(self):
        try:
            volts, soc, rate = self.gauge.voltage(), self.gauge.soc(), self.gauge.charge_rate()
            active, reasons = self.gauge.alert_flags()
        except OSError as e:
            self.get_logger().warning(f'Error reading MAX17048: {e}', throttle_duration_sec=10.0)
            return
        self.rate = rate if self.rate is None else self.rate + self.alpha * (rate - self.rate)
        to_empty, to_full = time_left(soc, self.rate)
        self._update_alert(active, reasons, soc)

        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.voltage = float(volts)
        msg.percentage = float(min(max(soc, 0.0), 100.0) / 100.0)
        msg.current = msg.charge = msg.capacity = msg.design_capacity = math.nan
        msg.temperature = math.nan
        if self.rate > IDLE_RATE:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        elif self.rate < -IDLE_RATE:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        elif soc >= 99.5:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        msg.present = True
        msg.cell_voltage = [float(volts)]
        msg.cell_temperature = [math.nan]
        msg.location = self.location
        self.battery_pub.publish(msg)
        self.rate_pub.publish(Float32(data=float(self.rate)))
        self.empty_pub.publish(Float32(data=float(to_empty)))
        self.full_pub.publish(Float32(data=float(to_full)))

    def _update_alert(self, active, reasons, soc):
        """The chip latches its alert; it is cleared once the cell is charged above the threshold."""
        low = active and bool(reasons & {'SOC low', 'voltage low'})
        if low and soc > self.low_soc + 2 and 'voltage low' not in reasons:
            try:
                self.gauge.clear_alerts()
            except OSError:
                return
            low = False
        elif active and not low:
            try:                                      # reset / voltage-high / change: not ours
                self.gauge.clear_alerts()
            except OSError:
                pass
        if low != self.alert:
            was, self.alert = self.alert, low
            self.alert_pub.publish(Bool(data=low))
            if low:
                self.get_logger().warning(f'battery low ({", ".join(sorted(reasons))}): {soc:.0f} %')
            elif was:
                self.get_logger().info(f'battery alert cleared: {soc:.0f} %')

    def destroy_node(self):
        bus = getattr(self, 'bus', None)
        if bus is not None:
            bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MAX17048Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
