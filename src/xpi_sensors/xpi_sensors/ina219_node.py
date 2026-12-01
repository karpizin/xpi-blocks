#!/usr/bin/env python3
"""INA219 current/voltage monitor -> sensor_msgs/BatteryState, power, energy and state of charge.

See battery.py for how the state of charge is estimated.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32, Float64
from std_srvs.srv import Trigger

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.sensor_node import SensorNode
from xpi_sensors.battery import CHEMISTRIES, IDLE_CURRENT, TECHNOLOGY, BatteryEstimator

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


class _SimulatedINA219:
    """mock_hardware: a 3S LiPo discharging at 1.5 A, with load steps."""

    def __init__(self):
        self.t0 = time.monotonic()

    @property
    def current(self):                                       # mA, positive into the load
        return 1500.0 + 500.0 * math.sin((time.monotonic() - self.t0) / 7.0)

    @property
    def bus_voltage(self):
        return 11.4 - 0.0002 * (time.monotonic() - self.t0) - self.current * 0.00008


class INA219Node(SensorNode):
    def __init__(self):
        super().__init__('ina219_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x40)   # 0x40..0x4F (A0/A1)
        self.declare_parameter('polling_rate', 10.0)
        self.declare_parameter('shunt_ohms', 0.1)
        self.declare_parameter('max_amps', 3.2)       # sets the PGA range and calibration
        self.declare_parameter('chemistry', 'lipo')   # lipo, lifepo4, nimh, lead_acid
        self.declare_parameter('cell_count', 0)       # 0 = from the voltage at start
        self.declare_parameter('capacity_ah', 0.0)    # 0 = unknown: state of charge from voltage only
        self.declare_parameter('initial_soc', -1.0)   # 0..1; -1 = estimate from the voltage
        self.declare_parameter('invert_current', False)  # shunt wired the other way round
        self.declare_parameter('frame_id', 'ina219_link')
        self.declare_parameter('location', 'main_battery')
        self.declare_parameter('mock_hardware', False)

        self.polling_rate = float(self.get_parameter('polling_rate').value)
        if self.polling_rate <= 0:
            raise ValueError('polling_rate must be > 0')
        self.frame_id = self.get_parameter('frame_id').value
        self.location = self.get_parameter('location').value
        self.invert = bool(self.get_parameter('invert_current').value)
        chemistry = str(self.get_parameter('chemistry').value)
        if chemistry not in CHEMISTRIES:
            raise ValueError(f"chemistry must be one of {', '.join(CHEMISTRIES)}, not '{chemistry}'")
        self.technology = getattr(BatteryState, f'POWER_SUPPLY_TECHNOLOGY_{TECHNOLOGY[chemistry]}')
        self.battery = BatteryEstimator(chemistry, int(self.get_parameter('cell_count').value),
                                        float(self.get_parameter('capacity_ah').value),
                                        float(self.get_parameter('initial_soc').value))
        # The library calibrates for 0.1 ohm / 3.2 A; any other shunt or range needs its own
        # calibration, or the current reads wrong by the ratio of the shunts.
        self.calibration = ina219_calibration(float(self.get_parameter('shunt_ohms').value),
                                              float(self.get_parameter('max_amps').value))

        self.battery_pub = self.create_publisher(BatteryState, '~/battery_state', 10)
        self.power_pub = self.create_publisher(Float32, '~/power', 10)
        self.energy_pub = self.create_publisher(Float64, '~/energy', 10)
        self.charge_pub = self.create_publisher(Float64, '~/consumed_charge', 10)
        self.create_service(Trigger, '~/reset_energy', self.on_reset_energy)
        self.create_service(Trigger, '~/set_full', self.on_set_full)

        if self.get_parameter('mock_hardware').value:
            self.sensor = _SimulatedINA219()
            self.get_logger().warning('INA219: running in MOCK mode')
        else:
            bus, addr = self.get_parameter('i2c_bus').value, int(self.get_parameter('i2c_address').value)
            try:
                # imported here so the calibration math is testable without Blinka
                from adafruit_ina219 import INA219, BusVoltageRange

                from xpi_commons.i2c_helper import blinka_i2c
                self.sensor = INA219(blinka_i2c(bus), addr)
                gain, cal, current_lsb_ma, power_lsb_w = self.calibration
                self.sensor.bus_voltage_range = BusVoltageRange.RANGE_32V
                self.sensor.gain = gain
                self.sensor.calibration = cal  # writes the register; current/power use the LSBs below
                self.sensor._current_lsb = current_lsb_ma
                self.sensor._power_lsb = power_lsb_w
            except Exception as e:  # noqa: BLE001 - missing library, no device
                hardware_unavailable(self, f'INA219 at 0x{addr:02X} on I2C bus {bus}', e)
            self.get_logger().info('INA219 power monitor initialized')

        self.timer = self.create_timer(1.0 / self.polling_rate, self.timer_callback)

    def on_reset_energy(self, request, response):
        self.battery.reset_counters()
        response.success, response.message = True, 'energy and charge counters reset'
        return response

    def on_set_full(self, request, response):
        if not self.battery.capacity:
            response.success, response.message = False, 'capacity_ah is not set'
            return response
        self.battery.set_full()
        response.success, response.message = True, 'state of charge set to 100 %'
        return response

    def timer_callback(self):
        try:
            volts = float(self.sensor.bus_voltage)
            # INA219: positive = current from Vin+ to Vin-, i.e. into the load. BatteryState:
            # negative = discharging.
            amps = -float(self.sensor.current) / 1000.0
        except Exception as e:  # noqa: BLE001 - I/O error from the library
            self.get_logger().warning(f'Error reading INA219: {e}', throttle_duration_sec=10.0)
            return
        if self.invert:
            amps = -amps
        b = self.battery
        soc = b.update(time.monotonic(), volts, amps)

        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.voltage = volts
        msg.current = amps
        msg.temperature = float('nan')
        msg.percentage = float(soc)
        msg.charge = float(b.remaining_ah())
        msg.capacity = msg.design_capacity = float(b.capacity) if b.capacity else float('nan')
        if amps > IDLE_CURRENT:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        elif amps < -IDLE_CURRENT:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        elif soc >= 0.99:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
        msg.power_supply_technology = self.technology
        msg.present = True
        msg.cell_voltage = [float('nan')] * b.cells
        msg.cell_temperature = [float('nan')] * b.cells
        msg.location = self.location
        self.battery_pub.publish(msg)
        self.power_pub.publish(Float32(data=volts * abs(amps)))
        self.energy_pub.publish(Float64(data=b.energy_wh))
        self.charge_pub.publish(Float64(data=b.charge_ah))


def main(args=None):
    rclpy.init(args=args)
    node = INA219Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
