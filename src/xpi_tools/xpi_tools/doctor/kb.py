"""What xpi_doctor knows about devices: I2C addresses, read-only ID probes, the block to start.

Every I2C probe only reads. ``reg`` probes write the register pointer (8 or 16 bit) and read
``length`` bytes, as any driver does; ``cmd`` probes send a 16-bit Sensirion read command
(serial number, status, product id) and check the CRC of each word; ``read`` probes read without
a pointer (devices with no registers). Values are from the datasheets; ``weak`` marks power-on
defaults a running node may have changed, so a mismatch there is not evidence against the chip.

``block`` is the launch file in this repository (package, file) or None for a chip that has no
block yet (still worth naming: it explains an address and stops a wrong block being started).
"""
from dataclasses import dataclass, field


@dataclass(frozen=True)
class Probe:
    kind: str                 # 'reg', 'cmd' (Sensirion, CRC checked) or 'read'
    reg: int = 0              # register or 16-bit command
    length: int = 1           # data bytes (for 'cmd': 16-bit words)
    reg16: bool = False       # 16-bit register pointer (VL53L1X, MLX90640)
    dummy: int = 0            # bytes the chip sends before the data (Bosch BMI323 / BMM350)
    little: bool = False      # the value is little endian (VEML7700)
    mask: int = -1            # applied to the value before the comparison
    expect: tuple = ()        # accepted values; empty = only the CRC / an answer is checked
    weak: bool = False        # a power-on default, not an ID
    what: str = ''


@dataclass(frozen=True)
class Device:
    name: str
    addresses: tuple
    block: tuple = None       # (package, launch file without .launch.py)
    probes: tuple = ()
    note: str = ''
    aliases: tuple = field(default_factory=tuple)

    @property
    def launch(self):
        return f'ros2 launch {self.block[0]} {self.block[1]}.launch.py' if self.block else None


def reg(r, expect, length=1, **kw):
    return Probe('reg', r, length, expect=tuple(expect) if isinstance(expect, (tuple, list)) else (expect,), **kw)


S = 'xpi_sensors'
A = 'xpi_actuators'

I2C_DEVICES = (
    # --- pressure / environment (Bosch ID register 0xD0) ---
    Device('BME280', (0x76, 0x77), (S, 'bme280'), (reg(0xD0, 0x60, what='chip ID'),),
           'Humidity, pressure, temperature.'),
    Device('BMP280', (0x76, 0x77), None, (reg(0xD0, (0x56, 0x57, 0x58), what='chip ID'),),
           'No humidity. The bme280 block needs a BME280 (chip ID 0x60) and fails on a BMP280; '
           'boards sold as "BME/BMP280" are often this one.'),
    Device('BME680 / BME688', (0x76, 0x77), (S, 'bme680'), (reg(0xD0, 0x61, what='chip ID'),),
           'Gas, humidity, pressure, temperature.'),
    Device('BMP388 / BMP390', (0x76, 0x77), None, (reg(0x00, (0x50, 0x60), what='chip ID'),),
           'No block yet.'),
    Device('BMP085 / BMP180', (0x77,), (S, 'bmp085'), (reg(0xD0, 0x55, what='chip ID'),)),
    # --- IMUs and magnetometers ---
    Device('MPU-6050', (0x68, 0x69), (S, 'mpu6050'), (reg(0x75, 0x68, what='WHO_AM_I'),)),
    Device('MPU-9250 / MPU-9255', (0x68, 0x69), (S, 'mpu9250'),
           (reg(0x75, (0x71, 0x73), what='WHO_AM_I'),),
           'Its AK8963 magnetometer shows up at 0x0C once the node enables the bypass.'),
    Device('MPU-6500', (0x68, 0x69), None, (reg(0x75, 0x70, what='WHO_AM_I'),),
           'Sold on "MPU-9250" boards without the magnetometer; the mpu9250 block expects 0x71/0x73.'),
    Device('ICM-20948', (0x68, 0x69), None, (reg(0x00, 0xEA, what='WHO_AM_I'),), 'No block yet.'),
    Device('BMI323', (0x68, 0x69), (S, 'bmi323'), (reg(0x00, 0x43, dummy=2, what='chip ID'),),
           'With a BMM350 magnetometer (0x14/0x15) the same block fuses both.'),
    Device('BMM350', (0x14, 0x15), (S, 'bmi323'), (reg(0x00, 0x33, dummy=2, what='chip ID'),),
           'Magnetometer used together with the BMI323.'),
    Device('BNO055', (0x28, 0x29), (S, 'bno055'), (reg(0x00, 0xA0, what='chip ID'),)),
    Device('QMC5883L', (0x0D,), (S, 'magnetometer'), (reg(0x0D, 0xFF, what='chip ID'),),
           'Most "HMC5883L" modules sold today carry this chip.'),
    Device('HMC5883L', (0x1E,), None, (reg(0x0A, 0x483433, length=3, what='ID "H43"'),),
           'The magnetometer block supports the QMC5883L (0x0D), not this chip.'),
    Device('AK8963', (0x0C,), (S, 'mpu9250'), (reg(0x00, 0x48, what='WIA'),),
           'The magnetometer inside an MPU-9250.'),
    Device('ADXL345', (0x53, 0x1D), None, (reg(0x00, 0xE5, what='DEVID'),), 'No block yet.'),
    Device('DS3231 / DS1307 RTC', (0x68,), ('xpi_comms', 'rtc'),
           (reg(0x0E, 0x1C, weak=True, what='DS3231 control register (power-on)'),),
           'A real-time clock; enable it with dtoverlay=i2c-rtc,ds3231 and use the rtc block to '
           'watch it. The EEPROM at 0x57 on the same module is normal.'),
    # --- light and colour ---
    Device('APDS-9960', (0x39,), (S, 'apds9960'), (reg(0x92, (0xAB, 0x9C, 0xA8), what='ID'),)),
    Device('AS7341', (0x39,), (S, 'as7341'), (reg(0x92, 0x24, mask=0xFC, what='ID'),)),
    Device('TSL2561', (0x29, 0x39, 0x49), (S, 'tsl2561'),
           (reg(0x8A, (0x50, 0x10), mask=0xF0, what='ID (command bit set)'),)),
    Device('TSL2591', (0x29,), (S, 'tsl2591'), (reg(0xB2, 0x50, what='ID (command bit set)'),)),
    Device('TCS34725', (0x29,), (S, 'tcs34725'), (reg(0x92, (0x44, 0x4D), what='ID (command bit set)'),)),
    Device('VEML7700', (0x10,), (S, 'veml7700'), (reg(0x07, 0x81, length=2, little=True, mask=0xFF,
                                                      what='ID low byte'),)),
    Device('VEML6070', (0x38,), (S, 'veml6070'), (),
           'Has no registers; it also answers on 0x39 and 0x0C. 0x38 alone is more likely an AHT20.'),
    Device('LTR-390', (0x53,), (S, 'ltr390'), (reg(0x06, 0xB0, mask=0xF0, what='part ID'),)),
    Device('OPT3001', (0x44, 0x45, 0x46, 0x47), (S, 'opt3001'),
           (reg(0x7E, 0x5449, length=2, what='manufacturer "TI"'),
            reg(0x7F, 0x3001, length=2, what='device ID'))),
    Device('MAX44009', (0x4A, 0x4B), (S, 'max44009'),
           (reg(0x07, 0xFF, weak=True, what='threshold timer (power-on)'),)),
    Device('BH1750', (0x23, 0x5C), (S, 'bh1750'), (Probe('read', length=2, weak=True, what='lux counts'),),
           'Has no ID register: identified by its address.'),
    # --- distance ---
    Device('VL53L1X', (0x29,), (S, 'vl53l1x'),
           (reg(0x010F, 0xEACC, length=2, reg16=True, what='model ID and module type'),)),
    Device('VL53L0X', (0x29,), None, (reg(0xC0, 0xEE, what='model ID'),),
           'No block yet; the vl53l1x block refuses it.'),
    Device('VL53L5CX / VL53L8CX', (0x29,), (S, 'vl53lxcx'), (),
           'Reading its ID needs a page-select write, so xpi_doctor does not probe it: it is the '
           'likely chip at 0x29 when none of the other 0x29 IDs match.'),
    # --- humidity / temperature ---
    Device('AHT20 / AHT10', (0x38,), (S, 'aht20'),
           (Probe('read', length=1, mask=0x08, expect=(0x08,), weak=True, what='status: calibrated'),)),
    Device('SHT3x / SHT4x', (0x44, 0x45), (S, 'sht3x'),
           (Probe('cmd', 0xF32D, 1, what='status register (Sensirion CRC)'),),
           'A valid Sensirion CRC tells it apart from an OPT3001 at the same address.'),
    Device('HDC1080', (0x40,), None,
           (reg(0xFE, 0x5449, length=2, what='manufacturer "TI"'),
            reg(0xFF, 0x1050, length=2, what='device ID'))),
    Device('HTU21D / SHT21 / Si7021', (0x40,), None,
           (Probe('reg', 0xE7, 1, expect=(0x02, 0x3A), weak=True, what='user register (power-on)'),)),
    Device('LM75A', tuple(range(0x48, 0x50)), (S, 'lm75a'),
           (reg(0x02, 0x4B00, length=2, weak=True, what='T_hyst 75 C (power-on)'),
            reg(0x03, 0x5000, length=2, weak=True, what='T_os 80 C (power-on)'))),
    # --- gas and air quality ---
    Device('CCS811', (0x5A, 0x5B), (S, 'ccs811'), (reg(0x20, 0x81, what='HW_ID'),)),
    Device('SGP30', (0x58,), None,
           (Probe('cmd', 0x202F, 1, mask=0xF000, expect=(0x0000,), what='feature set (Sensirion CRC)'),),
           'The sgp30 node exists (xpi_sensors sgp30_node) without a launch file: '
           'ros2 run xpi_sensors sgp30_node.'),
    Device('SCD40 / SCD41', (0x62,), (S, 'scd4x'),
           (Probe('cmd', 0x3682, 3, what='serial number (Sensirion CRC)'),),
           'While measuring it ignores this command: no answer does not rule it out.'),
    Device('STCC4', (0x64, 0x65), (S, 'stcc4'),
           (Probe('cmd', 0x365B, 6, what='product ID (Sensirion CRC)'),),
           'Answers only after stop_continuous_measurement.'),
    Device('BMV080', (0x54, 0x55, 0x56, 0x57), (S, 'bmv080'), (),
           'Particulate matter sensor; 0x54..0x57 by its DIP switches. Shares the range with EEPROMs.'),
    # --- power ---
    Device('INA219', tuple(range(0x40, 0x50)), (S, 'ina219'),
           (reg(0x00, 0x399F, length=2, weak=True, what='configuration (power-on)'),)),
    Device('INA226', tuple(range(0x40, 0x50)), None,
           (reg(0xFE, 0x5449, length=2, what='manufacturer "TI"'),
            reg(0xFF, 0x2260, length=2, what='die ID')),
           'No block yet; the ina219 block reads wrong values from it.'),
    Device('MAX17048 / MAX17049', (0x36,), (S, 'max17048'),
           (reg(0x08, 0x0010, length=2, mask=0xFFF0, what='VERSION'),)),
    Device('AS5600', (0x36,), (S, 'wind_vane_digital'),
           (reg(0x00, (0, 1, 2, 3), mask=0xFF, weak=True, what='ZMCO burn count'),),
           'Magnetic angle sensor (the digital wind vane). Shares 0x36 with the MAX17048.'),
    Device('IP5306', (0x75,), None, (),
           'Power bank chip; node xpi_sensors ip5306_node (no launch file).'),
    Device('SW6106', (0x3C,), None, (),
           'Power bank chip at the SSD1306 address; node xpi_sensors sw6106_node.'),
    # --- converters and I/O ---
    Device('ADS1115 / ADS1015', (0x48, 0x49, 0x4A, 0x4B), (S, 'ads1115'),
           (reg(0x02, 0x8000, length=2, weak=True, what='Lo_thresh (power-on)'),
            reg(0x03, 0x7FFF, length=2, weak=True, what='Hi_thresh (power-on)'))),
    Device('MCP4725', tuple(range(0x60, 0x68)), None,
           (Probe('read', length=5, what='status and DAC register'),),
           'DAC; node xpi_actuators mcp4725_node. 0x62 is also the SCD4x address.'),
    Device('MCP23017', tuple(range(0x20, 0x28)), (A, 'mcp23017'),
           (reg(0x00, 0xFF, weak=True, what='IODIRA (power-on: inputs)'),
            reg(0x01, 0xFF, weak=True, what='IODIRB (power-on: inputs)'))),
    Device('PCF8574 / PCF8574A (LCD backpack)', tuple(range(0x20, 0x28)) + tuple(range(0x38, 0x40)),
           (A, 'lcd1602'), (Probe('read', length=1, weak=True, what='port state'),),
           'I/O expander, usually the I2C backpack of a 16x2 LCD (0x27 or 0x3F).'),
    Device('PCA9685', tuple(range(0x40, 0x80)), (A, 'pca9685'),
           (reg(0x01, 0x04, weak=True, what='MODE2 (power-on)'),
            reg(0xFE, 0x1E, weak=True, what='PRE_SCALE (power-on, 200 Hz)')),
           'Servo/PWM driver. It also answers the all-call address 0x70 by default, which looks '
           'like a TCA9548A or HT16K33 in a scan.'),
    Device('TCA9548A', tuple(range(0x70, 0x78)), None,
           (Probe('read', length=1, weak=True, what='channel mask'),),
           'I2C multiplexer; node xpi_commons i2c_mux_node.'),
    Device('HT16K33', tuple(range(0x70, 0x78)), (A, 'ht16k33'), (),
           'LED matrix / 7-segment driver.'),
    Device('SSD1306 / SH1106 OLED', (0x3C, 0x3D), (A, 'ssd1306'), ()),
    Device('AT24Cxx EEPROM', tuple(range(0x50, 0x58)), None, (Probe('read', length=1, weak=True, what='data byte'),),
           'Node xpi_commons eeprom_node. HATs keep their ID EEPROM on bus 0 at 0x50.'),
    Device('PN532 NFC', (0x24,), (S, 'nfc'), ()),
    Device('MLX90640', (0x33,), (S, 'thermal_mlx90640'),
           (reg(0x800D, 0x1901, length=2, reg16=True, weak=True, what='control register 1 (power-on)'),)),
    Device('MI48 (thermal)', (0x40, 0x41), (S, 'thermal_mi48'), ()),
)

# blocks without a launch file: shown as a run command instead
RUN_ONLY = {
    'SGP30': 'ros2 run xpi_sensors sgp30_node',
    'HDC1080': 'ros2 run xpi_sensors hdc1080_node',
    'HTU21D / SHT21 / Si7021': 'ros2 run xpi_sensors htu21d_node',
    'IP5306': 'ros2 run xpi_sensors ip5306_node',
    'SW6106': 'ros2 run xpi_sensors sw6106_node',
    'MCP4725': 'ros2 run xpi_actuators mcp4725_node',
    'TCA9548A': 'ros2 run xpi_commons i2c_mux_node',
    'AT24Cxx EEPROM': 'ros2 run xpi_commons eeprom_node',
}


def start_command(device):
    if device.block and device.block[1]:
        return device.launch
    return RUN_ONLY.get(device.name)


def candidates(address):
    """Devices that can sit at this 7-bit address, most specific first (fewest addresses)."""
    found = [d for d in I2C_DEVICES if address in d.addresses]
    return sorted(found, key=lambda d: len(d.addresses))


# USB serial adapters and boards seen on /dev/ttyUSB* and /dev/ttyACM*
USB_IDS = {
    '10c4:ea60': 'Silicon Labs CP210x USB-serial bridge',
    '1a86:7523': 'WCH CH340 USB-serial bridge',
    '1a86:55d4': 'WCH CH9102 USB-serial bridge',
    '0403:6001': 'FTDI FT232R USB-serial bridge',
    '0403:6015': 'FTDI FT231X USB-serial bridge',
    '067b:2303': 'Prolific PL2303 USB-serial bridge',
    '303a:1001': 'Espressif ESP32-S3/C3 native USB (xpi_mcu firmware or Meshtastic)',
    '2e8a:000a': 'Raspberry Pi Pico (RP2040) USB serial (xpi_mcu firmware)',
    '2e8a:0005': 'Raspberry Pi Pico (MicroPython)',
    '1546:01a7': 'u-blox 7 GNSS receiver',
    '1546:01a8': 'u-blox 8 GNSS receiver',
    '1546:01a9': 'u-blox F9/M9 GNSS receiver',
    '2886:0018': 'Seeed ReSpeaker USB Mic Array v2.0',
    '1e0e:9001': 'SIMCom SIM7600 LTE modem',
    '2c7c:0125': 'Quectel EC25 LTE modem',
    '239a:8029': 'Adafruit nRF52840 (Meshtastic)',
}

# 1-Wire family codes (/sys/bus/w1/devices/<family>-<serial>)
ONE_WIRE = {
    '28': ('DS18B20 temperature sensor', (S, 'ds18b20')),
    '10': ('DS18S20 temperature sensor', (S, 'ds18b20')),
    '22': ('DS1822 temperature sensor', (S, 'ds18b20')),
    '3b': ('MAX31850 thermocouple converter', None),
}

# How each serial block is pointed at a port: (launch argument or None, node parameter).
# With no launch argument the port is a parameter in the launch file.
PORT_ARGS = {
    ('xpi_sensors', 'gps'): (None, 'port'),
    ('xpi_sensors', 'gps_rtk'): ('port', 'port'),
    ('xpi_sensors', 'tf_lidar'): ('port', 'port'),
    ('xpi_sensors', 'pms5003'): (None, 'serial_port'),
    ('xpi_sensors', 'mmwave_radar'): ('serial_port', 'serial_port'),
    ('xpi_inputs', 'sbus'): (None, 'uart_port'),
    ('xpi_inputs', 'crsf'): (None, 'uart_port'),
    ('xpi_comms', 'meshtastic_swarm'): (None, 'address'),
    ('xpi_comms', 'hc12'): ('port', 'port'),
    ('xpi_comms', 'lte_modem'): (None, 'serial_port'),
    ('xpi_realtime', 'ld19'): ('port', 'port'),
    ('xpi_projects', 'rover_mcu'): ('agent_device', 'agent_device'),
}


def serial_start(block, port):
    """The command that starts a serial block on this port."""
    cmd = f'ros2 launch {block[0]} {block[1]}.launch.py'
    arg, param = PORT_ARGS.get(tuple(block), (None, None))
    if arg:
        return f'{cmd} {arg}:={port}'
    if param:
        return f'{cmd}   (set its {param} parameter to {port} in the launch file)'
    return cmd
