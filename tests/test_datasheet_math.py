"""Conversions checked against datasheet examples and independent reference implementations.

BME280 / BMP280: temperature and pressure use the worked example of the Bosch BMP280
datasheet (BST-BMP280-DS001, "Compensation formula" example: 25.08 degC, 100653.27 Pa; the
BME280 uses the same T and P compensation). Humidity is checked against Bosch's integer
algorithm (BME280 datasheet 4.2.3), written out here independently of the node's float code.
BMP085 / BMP180: the datasheet's calculation example (15.0 degC, 69964 Pa).
"""
import math

import pytest

# ---------------------------------------------------------------- BME280 / BMP280
BMP280_EXAMPLE = dict(dig_T1=27504, dig_T2=26435, dig_T3=-1000, dig_P1=36477, dig_P2=-10685,
                      dig_P3=3024, dig_P4=2855, dig_P5=140, dig_P6=-7, dig_P7=15500,
                      dig_P8=-14600, dig_P9=6000)
ADC_T, ADC_P = 519888, 415148
HUM = dict(dig_H1=75, dig_H2=362, dig_H3=0, dig_H4=313, dig_H5=50, dig_H6=30)   # a real chip


def bosch_int_humidity(adc_t, adc_h, c):
    """BME280 datasheet, 4.2.3: integer compensation, result in %RH."""
    var1 = (((adc_t >> 3) - (c['dig_T1'] << 1)) * c['dig_T2']) >> 11
    var2 = (((((adc_t >> 4) - c['dig_T1']) * ((adc_t >> 4) - c['dig_T1'])) >> 12) * c['dig_T3']) >> 14
    t_fine = var1 + var2
    v = t_fine - 76800
    v = (((((adc_h << 14) - (c['dig_H4'] << 20) - (c['dig_H5'] * v)) + 16384) >> 15)
         * (((((((v * c['dig_H6']) >> 10) * (((v * c['dig_H3']) >> 11) + 32768)) >> 10) + 2097152)
             * c['dig_H2'] + 8192) >> 14))
    v = v - (((((v >> 15) * (v >> 15)) >> 7) * c['dig_H1']) >> 4)
    v = max(0, min(v, 419430400))
    return (v >> 12) / 1024.0


def bme280(cal):
    from xpi_sensors.bme280_node import BME280Node
    node = BME280Node.__new__(BME280Node)
    node.calibration_params = dict(cal)
    return node


def test_bme280_temperature_and_pressure_datasheet_example(ros):
    node = bme280(BMP280_EXAMPLE)
    assert node._compensate_temperature(ADC_T) == pytest.approx(25.08, abs=0.005)
    assert node._compensate_pressure(ADC_P) == pytest.approx(100653.27, abs=0.05)


@pytest.mark.parametrize('adc_h', [20000, 27000, 32000, 40000])
def test_bme280_humidity_matches_bosch_integer_code(ros, adc_h):
    cal = {**BMP280_EXAMPLE, **HUM}
    node = bme280(cal)
    node._compensate_temperature(ADC_T)
    assert node._compensate_humidity(adc_h) == pytest.approx(bosch_int_humidity(ADC_T, adc_h, cal), abs=0.05)


def test_bme280_humidity_clamped(ros):
    node = bme280({**BMP280_EXAMPLE, **HUM})
    node._compensate_temperature(ADC_T)
    assert node._compensate_humidity(0) == 0.0
    assert node._compensate_humidity(65535) == 100.0


class Bme280Bus:
    """Register map of a BME280 with the example calibration, answering like smbus2."""
    mock_mode = False

    def __init__(self, cal, adc_t, adc_p, adc_h):
        r = {0xD0: 0x60}

        def word(reg, value):
            value &= 0xFFFF
            r[reg], r[reg + 1] = value & 0xFF, value >> 8
        for i, name in enumerate(['dig_T1', 'dig_T2', 'dig_T3', 'dig_P1', 'dig_P2', 'dig_P3', 'dig_P4',
                                  'dig_P5', 'dig_P6', 'dig_P7', 'dig_P8', 'dig_P9']):
            word(0x88 + 2 * i, cal[name])
        r[0xA1] = cal['dig_H1']
        word(0xE1, cal['dig_H2'])
        r[0xE3] = cal['dig_H3']
        h4, h5 = cal['dig_H4'] & 0xFFF, cal['dig_H5'] & 0xFFF    # 12-bit, two's complement
        r[0xE4], r[0xE5], r[0xE6] = h4 >> 4, (h4 & 0x0F) | ((h5 & 0x0F) << 4), h5 >> 4
        r[0xE7] = cal['dig_H6'] & 0xFF
        self.regs = r
        self.data = [adc_p >> 12, (adc_p >> 4) & 0xFF, (adc_p & 0x0F) << 4,
                     adc_t >> 12, (adc_t >> 4) & 0xFF, (adc_t & 0x0F) << 4, adc_h >> 8, adc_h & 0xFF]

    def read_byte_data(self, addr, reg):
        return self.regs.get(reg, 0)

    def write_byte_data(self, addr, reg, value):
        pass

    def read_i2c_block_data(self, addr, reg, n):
        assert reg == 0xF7 and n == 8
        return list(self.data)

    def close(self):
        pass


def test_bme280_node_end_to_end(ros, monkeypatch, fast_sleep):
    import xpi_sensors.bme280_node as mod
    cal = {**BMP280_EXAMPLE, **HUM}
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: Bme280Bus(cal, ADC_T, ADC_P, 27000))
    node = mod.BME280Node()
    assert node.calibration_params == cal                     # incl. the packed H4 / H5
    node.timer_callback()
    assert node.temp_publisher.messages[-1].temperature == pytest.approx(25.08, abs=0.005)
    assert node.press_publisher.messages[-1].fluid_pressure == pytest.approx(100653.27, abs=0.05)
    assert node.hum_publisher.messages[-1].relative_humidity == pytest.approx(
        bosch_int_humidity(ADC_T, 27000, cal) / 100.0, abs=0.0005)


def test_bme280_negative_h4_h5_unpacked(ros, monkeypatch, fast_sleep):
    import xpi_sensors.bme280_node as mod
    cal = {**BMP280_EXAMPLE, **HUM, 'dig_H4': -300, 'dig_H5': -17, 'dig_H6': -5, 'dig_H2': -12}
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: Bme280Bus(cal, ADC_T, ADC_P, 27000))
    assert mod.BME280Node().calibration_params == cal


# ---------------------------------------------------------------- BMP085 / BMP180
def test_bmp085_datasheet_example(ros):
    from xpi_sensors.bmp085_node import BMP085Node
    node = BMP085Node.__new__(BMP085Node)
    node.calibration_params = dict(ac1=408, ac2=-72, ac3=-14383, ac4=32741, ac5=32757, ac6=23153,
                                   b1=6190, b2=4, mb=-32768, mc=-8711, md=2868)
    node.oss = 0
    assert node._compensate(27898, 23843) == (15.0, 69964)


# ---------------------------------------------------------------- TSL2561
def tsl2561(integ_time=2, gain_16x=True):
    from xpi_sensors.tsl2561_node import TSL2561Node
    node = TSL2561Node.__new__(TSL2561Node)
    node.integ_time, node.gain_16x = integ_time, gain_16x
    return node


@pytest.mark.parametrize('ch0, ch1, lux', [
    (1000, 200, 30.4 - 62 * 0.2 ** 1.4),          # ratio 0.20: 0.0304 CH0 - 0.062 CH0 r^1.4
    (1000, 550, 22.4 - 17.05),                    # 0.55: 0.0224 CH0 - 0.031 CH1
    (1000, 700, 12.8 - 10.71),                    # 0.70: 0.0128 CH0 - 0.0153 CH1
    (1000, 1000, 1.46 - 1.12),                    # 1.00: 0.00146 CH0 - 0.00112 CH1
    (1000, 1400, 0.0),                            # above 1.30
    (0, 0, 0.0),
])
def test_tsl2561_datasheet_formula(ros, ch0, ch1, lux):
    assert tsl2561().calculate_lux(ch0, ch1) == pytest.approx(lux, rel=1e-6, abs=1e-9)


def test_tsl2561_no_infrared_is_not_darkness(ros):
    # LED light: CH1 = 0. The ratio range started at "0 <", so this read 0 lux.
    assert tsl2561().calculate_lux(1000, 0) == pytest.approx(30.4)


def test_tsl2561_scales_to_402ms_16x(ros):
    full = tsl2561().calculate_lux(1000, 200)
    assert tsl2561(integ_time=1).calculate_lux(1000, 200) == pytest.approx(full * 402 / 101)
    assert tsl2561(integ_time=0, gain_16x=False).calculate_lux(1000, 200) == pytest.approx(
        full * 402 / 13.7 * 16)


# ---------------------------------------------------------------- TCS34725
def tcs():
    from xpi_sensors.tcs34725_node import TCS34725Node
    return TCS34725Node.__new__(TCS34725Node)


def mccamy_reference(r, g, b):
    """TAOS DN25: RGB -> XYZ, chromaticity, McCamy's cubic, written out independently."""
    x = -0.14282 * r + 1.54924 * g - 0.95641 * b
    y = -0.32466 * r + 1.57837 * g - 0.73191 * b
    z = -0.68202 * r + 0.77073 * g + 0.56332 * b
    xc, yc = x / (x + y + z), y / (x + y + z)
    n = (xc - 0.3320) / (0.1858 - yc)
    return 449 * n ** 3 + 3525 * n ** 2 + 6823.3 * n + 5520.33


def test_tcs34725_color_temperature(ros):
    t = tcs()
    assert t.calculate_color_temperature(100, 100, 100) == pytest.approx(8890, rel=0.005)
    for rgb in [(100, 100, 100), (220, 150, 90), (80, 110, 160)]:
        assert t.calculate_color_temperature(*rgb) == pytest.approx(mccamy_reference(*rgb))
    warm = t.calculate_color_temperature(220, 150, 90)
    cold = t.calculate_color_temperature(80, 110, 160)
    assert warm < 4000 < cold                     # incandescent-like vs daylight-like
    assert t.calculate_color_temperature(0, 0, 0) == 0.0


def test_tcs34725_lux_is_y(ros):
    assert tcs().calculate_lux(100, 200, 50) == pytest.approx(-32.466 + 315.674 - 36.5955)


# ---------------------------------------------------------------- APDS-9960
def test_apds9960_proximity_grows_when_closer(ros):
    from xpi_sensors.apds9960_node import proximity_to_range
    assert proximity_to_range(0) == math.inf                 # nothing in front (REP 117)
    ranges = [proximity_to_range(p) for p in (10, 100, 200, 255)]
    assert ranges == sorted(ranges, reverse=True)           # higher count = nearer
    assert ranges[-1] == pytest.approx(0.01) and ranges[0] < 0.20


def test_apds9960_gestures_and_mock(ros):
    from xpi_sensors import apds9960_node as mod
    ros.OVERRIDES.update(mock_hardware=True)
    node = mod.APDS9960Node()
    assert [node.decode_gesture(c) for c in range(8)] == [None, 'LEFT', 'RIGHT', 'UP', 'DOWN',
                                                          'NEAR', 'FAR', None]
    node.apds.next_gesture = 0.0
    node.timer_callback()
    assert node.gesture_pub.messages[-1].data == 'LEFT'
    assert node.color_pub.messages[-1].r == 120.0 and node.prox_pub.messages


# ---------------------------------------------------------------- analog_sensor_interpreter
@pytest.fixture
def analog(ros):
    import json

    from xpi_sensors.analog_sensor_interpreter_node import AnalogSensorInterpreterNode

    def make(*configs):
        ros.OVERRIDES.update(sensor_configs_json=json.dumps(list(configs)))
        node = AnalogSensorInterpreterNode()

        def read(channel, volts):
            from std_msgs.msg import Float32
            sub = next(s for s in node.subscriptions_ if s.topic == f'/ads1115_adc/voltage_ch{channel}')
            sub.callback(Float32(data=volts))
            pub = node.channel_publishers[channel]
            before = len(pub.messages)
            node._interpret_and_publish_timer()
            return pub.messages[-1] if len(pub.messages) > before else None
        return node, read
    return make


def divider(r_sensor, r_ref=10000.0, vs=3.3):
    """Volts at the ADC for 3.3 V -> sensor -> ADC -> R_ref -> GND (the documented wiring)."""
    return vs * r_ref / (r_sensor + r_ref)


def test_thermistor_beta_equation(analog):
    _, read = analog({'channel': 0, 'type': 'thermistor'})
    assert read(0, divider(10000)).temperature == pytest.approx(25.0)      # R = R25
    t = 1 / (1 / 298.15 + math.log(2) / 3950) - 273.15                       # R = 2 R25
    assert read(0, divider(20000)).temperature == pytest.approx(t)         # about 10.2 degC
    assert math.isnan(read(0, 0.0).temperature)


def test_ldr(analog):
    _, read = analog({'channel': 1, 'type': 'ldr', 'lux_factor': 500000.0})
    assert read(1, divider(5000)).illuminance == pytest.approx(100.0)       # 500000 / 5000 ohm
    assert read(1, 0.0).illuminance == 0.0                                 # dark
    assert read(1, 3.3) is None                                            # saturated, not 0 lux


def test_current_and_divider_and_linear(analog):
    _, read = analog({'channel': 0, 'type': 'acs712'},
                     {'channel': 1, 'type': 'voltage_divider', 'ratio': 5.7},
                     {'channel': 2, 'type': 'temt6000', 'offset_voltage': 0.1, 'scale_factor': 200.0},
                     {'channel': 3, 'type': 'max471', 'sensitivity_mv_per_a': 1000, 'offset_voltage': 0.0})
    assert read(0, 2.5 + 0.185).data == pytest.approx(1.0)                 # ACS712-5A: 185 mV/A
    assert read(0, 2.5 - 0.37).data == pytest.approx(-2.0)
    assert read(1, 2.0).data == pytest.approx(11.4)
    assert read(2, 0.6).illuminance == pytest.approx(100.0)
    assert read(3, 1.5).data == pytest.approx(1.5)                         # MAX471: 1 V/A


@pytest.mark.parametrize('dry, wet', [(0.8, 2.5), (2.6, 1.3)])
def test_soil_moisture_both_directions(analog, dry, wet):
    """Resistive probes read higher when wet, capacitive ones lower."""
    _, read = analog({'channel': 0, 'type': 'soil_moisture', 'min_voltage': dry, 'max_voltage': wet})
    assert read(0, dry).data == pytest.approx(0.0)
    assert read(0, wet).data == pytest.approx(100.0)
    assert read(0, (dry + wet) / 2).data == pytest.approx(50.0)
    assert read(0, dry - (wet - dry)).data == 0.0                          # clamped
    assert read(0, wet + (wet - dry)).data == 100.0


def test_hr202_table(analog):
    _, read = analog({'channel': 0, 'type': 'hr202'})
    assert read(0, divider(10 ** 4.5)).relative_humidity == pytest.approx(0.60)
    assert read(0, divider(10 ** 5.0)).relative_humidity == pytest.approx(0.50)   # between 40 and 60
    assert read(0, divider(10 ** 6.5)).relative_humidity == pytest.approx(0.20)   # dry end of the table
    assert read(0, 3.3).relative_humidity == pytest.approx(0.90)                 # ~0 ohm: wet, not 0 %
    assert read(0, 0.0) is None                                                  # open circuit


def test_gas_power_law(analog):
    _, read = analog({'channel': 0, 'type': 'mq_gas', 'R0': 20000.0, 'A_calib': 100.0, 'B_calib': -2.0},
                     {'channel': 1, 'type': 'mics6814_co', 'R0': 50000.0})
    # Rs = RL (5 V - V) / V; V = 2.5 V -> Rs = RL = 10k; Rs/R0 = 0.5 -> 100 * 0.5^-2 = 400 ppm
    assert read(0, 2.5).data == pytest.approx(400.0)
    assert read(1, 2.5).data == pytest.approx(4.42 * 0.2 ** -1.18)
    assert math.isnan(read(0, 5.0).data)                                   # Rs = 0


def test_range_and_bad_config(analog, ros):
    node, read = analog({'channel': 0, 'type': 'vibration', 'max_voltage': 5.0},
                        {'channel': 1, 'type': 'unknown_thing'}, {'type': 'ldr'})
    msg = read(0, 1.2)
    assert (msg.range, msg.min_range, msg.max_range) == (pytest.approx(1.2), 0.0, 5.0)
    assert 1 not in node.channel_publishers
    assert any('Unsupported sensor type' in r['msg'] for r in ros.LOG)
    assert any('Skipping invalid sensor config' in r['msg'] for r in ros.LOG)
