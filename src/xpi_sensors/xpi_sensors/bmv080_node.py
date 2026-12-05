"""Bosch BMV080 particulate matter sensor on the DFRobot Gravity module (SEN0662).

PM1, PM2.5 and PM10 in ug/m3 over I2C (address 0x57) or UART (Modbus RTU). The bare BMV080 chip
(SparkFun, DFRobot Fermion SEN0663) needs Bosch's closed SDK and is not supported here.
"""
import math
import time

from xpi_commons.sensor_node import SensorNode
from std_msgs.msg import Bool, Float32

from xpi_commons.hardware import hardware_unavailable
from xpi_commons.i2c_helper import get_smbus
from xpi_sensors import bmv080_gravity as bmv
from xpi_commons.run import run_node
from xpi_commons.serial_port import ReconnectingSerial


class _SimulatedModule:
    """mock_hardware: the register protocol with a slowly varying indoor PM level."""
    def __init__(self):
        self.t0 = time.monotonic()
        self.holding = {}
        self.seq = 0

    def read(self, fn, reg, count):
        if fn == bmv.FN_READ_HOLDING:
            return [self.holding.get(reg + i, 0) for i in range(count)]
        if reg == bmv.IN_PID:
            return [bmv.PID, bmv.VID, 0, bmv.REG_MAP_VERSION][:count]
        running = self.holding.get(bmv.HOLD_ACTION) == bmv.ACTION_START
        state = 2 + self.holding.get(bmv.HOLD_MODE, 0) if running else 4
        t = time.monotonic() - self.t0
        pm25 = 12.0 + 6.0 * math.sin(t / 45.0)
        self.seq = (self.seq + 1) & 0xFFFF
        regs = [state, 0, *bmv.float_to_regs(pm25 * 0.7), *bmv.float_to_regs(pm25),
                *bmv.float_to_regs(pm25 * 1.3), *bmv.float_to_regs(t),
                bmv.FLAG_DATA_READY if running else 0, self.seq]
        return regs[:count]

    def write(self, reg, values):
        for i, v in enumerate(values):
            self.holding[reg + i] = v


class BMV080Node(SensorNode):
    def __init__(self):
        super().__init__('bmv080_node')

        self.declare_parameter('interface', 'i2c')             # i2c or uart
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', bmv.ADDRESS)     # 0x54..0x57 (DIP switches)
        self.declare_parameter('serial_port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('modbus_address', bmv.ADDRESS)
        self.declare_parameter('mode', 'continuous')            # continuous or duty_cycle
        self.declare_parameter('algorithm', 'balanced')         # fast, balanced, high_precision
        self.declare_parameter('integration_time', 10.0)        # s, averaging window
        self.declare_parameter('duty_period', 30)               # s, duty_cycle mode only
        self.declare_parameter('obstruction_detection', True)
        self.declare_parameter('vibration_filtering', True)
        self.declare_parameter('publish_rate', 1.0)             # Hz, how often to poll
        self.declare_parameter('mock_hardware', False)

        interface = self.get_parameter('interface').value
        if interface not in ('i2c', 'uart'):
            raise ValueError(f"interface must be 'i2c' or 'uart', got {interface!r}")
        rate = float(self.get_parameter('publish_rate').value)
        if rate <= 0:
            raise ValueError(f'publish_rate must be > 0, got {rate}')
        mock = bool(self.get_parameter('mock_hardware').value)
        self.port = None
        if interface == 'i2c':
            bus_id = self.get_parameter('i2c_bus').value
            address = int(self.get_parameter('i2c_address').value)
            where = f'BMV080 module at 0x{address:02X} on I2C bus {bus_id}'
        else:
            port = self.get_parameter('serial_port').value
            where = f'BMV080 module on {port}'
        try:
            if mock:
                transport = _SimulatedModule()
            elif interface == 'i2c':
                transport = bmv.I2CTransport(get_smbus(bus_id), address)
            else:
                # reopens the port after a USB adapter is unplugged; the module is set up again
                self.port = ReconnectingSerial(port, int(self.get_parameter('baudrate').value),
                                               timeout=0.5, logger=self.get_logger(),
                                               on_reconnect=lambda _port: self._setup_sensor())
                transport = bmv.ModbusTransport(self.port,
                                                int(self.get_parameter('modbus_address').value))
            self.sensor = bmv.BMV080Gravity(transport)
            version = self.sensor.identify()
            if version != bmv.REG_MAP_VERSION:
                self.get_logger().warning(f'BMV080 module register map v{version}, this driver was '
                                          f'written for v{bmv.REG_MAP_VERSION}')
            self._setup_sensor()
        except ValueError:
            raise
        except Exception as e:      # noqa: BLE001 - no bus/port, no answer, module error
            hardware_unavailable(self, where, e)

        self.last_seq = None
        self.pm1_pub = self.create_publisher(Float32, '~/pm1_0', 10)
        self.pm25_pub = self.create_publisher(Float32, '~/pm2_5', 10)
        self.pm10_pub = self.create_publisher(Float32, '~/pm10', 10)
        self.obstructed_pub = self.create_publisher(Bool, '~/obstructed', 10)
        self.range_pub = self.create_publisher(Bool, '~/out_of_range', 10)
        self.create_timer(1.0 / rate, self.timer_callback)
        self.get_logger().info(f'{where}: {self.get_parameter("mode").value}, '
                               f'{self.get_parameter("algorithm").value}{" (MOCK)" if mock else ""}')

    def _setup_sensor(self):
        """Measurement settings and start: at start and after the module was unplugged."""
        self.sensor.configure(
            mode=self.get_parameter('mode').value,
            algorithm=self.get_parameter('algorithm').value,
            integration_time=float(self.get_parameter('integration_time').value),
            duty_period=int(self.get_parameter('duty_period').value),
            obstruction_detection=bool(self.get_parameter('obstruction_detection').value),
            vibration_filtering=bool(self.get_parameter('vibration_filtering').value))
        self.sensor.start()

    def timer_callback(self):
        try:
            d = self.sensor.read()
        except OSError as e:
            self.get_logger().warning(f'BMV080 read failed: {e}', throttle_duration_sec=5.0)
            return
        if d is None or d['seq'] == self.last_seq:
            return
        self.last_seq = d['seq']
        self.obstructed_pub.publish(Bool(data=d['obstructed']))
        self.range_pub.publish(Bool(data=d['out_of_range']))
        if d['invalid'] or d['obstructed']:
            self.get_logger().warning('BMV080: sensor obstructed or value invalid, PM not published',
                                      throttle_duration_sec=30.0)
            return
        self.pm1_pub.publish(Float32(data=float(d['pm1'])))
        self.pm25_pub.publish(Float32(data=float(d['pm2_5'])))
        self.pm10_pub.publish(Float32(data=float(d['pm10'])))

    def destroy_node(self):
        sensor = getattr(self, 'sensor', None)
        if sensor is not None:
            try:
                sensor.stop()
            except OSError:
                pass
        if self.port is not None:
            self.port.close()
        super().destroy_node()


def main(args=None):
    return run_node(BMV080Node, args)


if __name__ == '__main__':
    main()
