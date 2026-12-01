"""Magnetometer hard/soft-iron calibration and compass heading (QMC5883L, BMM350 in bmi323_node)."""
import math

import pytest

from xpi_sensors import mag_calibration as mc

FIELD_H, FIELD_Z = 30.0, -40.0          # uT: horizontal component, vertical (down = negative)


def body_field(heading, roll=0.0, pitch=0.0):
    """Earth field in the body frame (x fwd, y left, z up) of a robot facing `heading` (deg
    clockwise from north), tilted by roll/pitch (deg); and gravity's reaction in that frame."""
    h, r, p = (math.radians(v) for v in (heading, roll, pitch))
    world = (FIELD_H * math.cos(h), FIELD_H * math.sin(h), FIELD_Z)   # level frame of the robot
    g = (0.0, 0.0, 9.81)

    def to_body(v):     # inverse of Ry(p) * Rx(r)
        x, y, z = v
        x, z = x * math.cos(p) - z * math.sin(p), x * math.sin(p) + z * math.cos(p)
        y, z = y * math.cos(r) + z * math.sin(r), -y * math.sin(r) + z * math.cos(r)
        return (x, y, z)
    return to_body(world), to_body(g)


@pytest.mark.parametrize('heading', [0, 45, 90, 180, 270, 359])
def test_heading_level(heading):
    m, _ = body_field(heading)
    assert mc.heading_deg(m) == pytest.approx(heading % 360, abs=1e-6) or \
        abs(mc.heading_deg(m) - heading) % 360 < 1e-6


@pytest.mark.parametrize('roll,pitch', [(20, 0), (0, -25), (15, 30)])
def test_heading_tilt_compensated(roll, pitch):
    m, g = body_field(45, roll, pitch)
    assert mc.heading_deg(m, g) == pytest.approx(45, abs=1e-6)
    assert abs(mc.heading_deg(m) - 45) > 3                     # without compensation it is off


def test_declination_and_offset():
    m, _ = body_field(350)
    assert mc.heading_deg(m, declination=15) == pytest.approx(5)
    assert mc.heading_deg(m, offset=-90) == pytest.approx(260)


def distorted_turn(n=360, offset=(15, -10, 5), scale=(1.2, 0.9, 1.0)):
    out = []
    for i in range(n):
        m, _ = body_field(i * 720 / n)                          # two full turns, level
        out.append(tuple(v * s + o for v, s, o in zip(m, scale, offset)))
    return out


def test_calibration_removes_hard_and_soft_iron():
    cal_in = mc.MagCalibrator(duration=1.0)
    cal_in.begin(0.0)
    samples = distorted_turn()
    for i, s in enumerate(samples):
        cal_in.add(i / 360, s)
    cal = cal_in.finish()
    assert cal.axes == 'xy'                                     # z never turned through
    assert cal.offset[:2] == pytest.approx((15, -10), abs=0.1) and cal.offset[2] == 0.0
    errors = []
    for k, raw in enumerate(samples[:180]):
        true = (k * 2) % 360
        errors.append(abs((mc.heading_deg(cal.apply(raw)) - true + 180) % 360 - 180))
    assert max(errors) < 1.0
    raw_errors = [abs((mc.heading_deg(r) - (k * 2) % 360 + 180) % 360 - 180)
                  for k, r in enumerate(samples[:180])]
    assert max(raw_errors) > 20                                 # what it was without calibration


def test_calibration_refuses_a_robot_that_did_not_turn():
    c = mc.MagCalibrator(duration=1.0)
    c.begin(0.0)
    for i in range(200):
        c.add(i / 200, (20.0 + 0.01 * i, 5.0, -40.0))
    with pytest.raises(ValueError, match='turn the robot'):
        c.finish()
    c.begin(0.0)
    c.add(0.0, (1, 2, 3))
    with pytest.raises(ValueError, match='samples'):
        c.finish()


def test_calibration_file_round_trip(tmp_path):
    cal = mc.MagCalibration((1.5, -2, 0), (1.1, 0.9, 1.0), 'xy')
    path = str(tmp_path / 'a' / 'mag.json')
    cal.save(path)
    back = mc.MagCalibration.load(path)
    assert back.offset == cal.offset and back.scale == cal.scale and back.axes == 'xy'
    for bad in ({'offset_ut': [1, 2], 'scale': [1, 1, 1]}, {'offset_ut': [0, 0, 0], 'scale': [9, 1, 1]}, []):
        with pytest.raises(ValueError):
            mc.MagCalibration.from_dict(bad)


# --- QMC5883L node ---------------------------------------------------------------------------

def test_qmc5883l_scale_and_missing_sensor(ros):
    from xpi_sensors import qmc5883l_node as mod
    assert mod.UT_PER_LSB == pytest.approx(100 / 12000)        # 12000 LSB/G at +-2 G

    class Dead:
        def write_byte_data(self, *a):
            raise OSError(121, 'Remote I/O error')
    import xpi_commons.hardware as hw
    ros.OVERRIDES.update(calibration_file='')
    orig = mod.get_smbus
    mod.get_smbus = lambda bus: Dead()
    try:
        with pytest.raises(hw.HardwareUnavailableError):
            mod.QMC5883LNode()
    finally:
        mod.get_smbus = orig


def test_qmc5883l_mock_calibration_flow(ros, monkeypatch, tmp_path):
    from xpi_sensors import qmc5883l_node as mod
    clock = [0.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    path = tmp_path / 'mag.json'
    ros.OVERRIDES.update(mock_hardware=True, calibration_file=str(path), mag_calibration_time=36.0)
    node = mod.QMC5883LNode()
    from std_srvs.srv import Trigger
    srv = next(s for s in node.services_ if s.srv_name.endswith('calibrate_mag'))
    assert srv.callback(Trigger.Request(), Trigger.Response()).success
    for i in range(400):                                        # 40 s at 10 Hz, mock turns 20 deg/s
        clock[0] = i / 10
        node.timer_callback()
    assert path.exists() and node.calibration.axes == 'xy'
    assert node.calibration.offset[0] == pytest.approx(15, abs=1.0)
    # after calibration the heading follows the simulated turn (-yaw sign: 360 - 20 t)
    clock[0] = 45.0
    node.timer_callback()
    expected = (-20.0 * 45.0) % 360
    got = node.heading_pub.messages[-1].data
    assert abs((got - expected + 180) % 360 - 180) < 3
    node2 = mod.QMC5883LNode()                                   # loads the saved calibration
    assert node2.calibration.offset == node.calibration.offset


# --- BMM350 in bmi323_node -------------------------------------------------------------------

def test_bmi323_heading_and_mag_calibration(ros, monkeypatch, tmp_path):
    import xpi_sensors.bmi323_node as mod
    ros.OVERRIDES.update(mock_hardware=True, mag_calibration_file=str(tmp_path / 'm.json'))
    node = mod.BMI323Node()
    node.imu_callback()
    node.mag_callback()
    assert 0 <= node.heading_pub.messages[-1].data < 360
    from std_srvs.srv import Trigger
    srv = next(s for s in node.services_ if s.srv_name.endswith('calibrate_mag'))
    assert 'turn the robot' in srv.callback(Trigger.Request(), Trigger.Response()).message
    assert node.mag_calibrator.active
