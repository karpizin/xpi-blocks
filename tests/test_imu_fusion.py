"""Gyro bias at start and the Madgwick filter in the MPU6050, MPU9250 and BMI323 nodes."""
import math

import pytest

from xpi_sensors import imu_fusion as f

G = f.G
LEVEL = (0.0, 0.0, G)


def run(proc, seconds, gyro, accel=LEVEL, mag=None, rate=100.0, t0=0.0):
    out = None
    for i in range(int(seconds * rate)):
        out = proc.process(t0 + i / rate, gyro, accel, mag)
    return out


# --- gyro bias -------------------------------------------------------------------------------

def test_bias_measured_while_still():
    b = f.GyroBias(duration=1.0)
    events = [b.add(i / 100, (0.02, -0.01, 0.005), LEVEL) for i in range(101)]
    assert events[-1] == 'done' and b.bias == pytest.approx((0.02, -0.01, 0.005))
    assert b.apply((0.02, -0.01, 0.005)) == pytest.approx((0, 0, 0))
    assert b.add(2.0, (1, 1, 1), LEVEL) == 'idle'


def test_bias_rejects_movement_and_restarts():
    b = f.GyroBias(duration=1.0)
    for i in range(50):
        b.add(i / 100, (0.3 * math.sin(i), 0, 0), LEVEL)     # shaking
    assert b.add(0.5, (0, 0, 0), (0, 0, 2 * G)) == 'moved'  # bumped: |a| = 2 g
    events = [b.add(0.5 + i / 100, (0.3 * math.sin(i), 0, 0), LEVEL) for i in range(120)]
    assert 'moved' in events and not b.done
    turning = f.GyroBias(duration=1.0)
    events = [turning.add(i / 100, (0, 0, 0.5), LEVEL) for i in range(110)]  # steady 29 deg/s turn
    assert 'moved' in events and not turning.done             # too large to be a bias


# --- Madgwick --------------------------------------------------------------------------------

def test_level_and_still_stays_level():
    m = f.Madgwick()
    for _ in range(200):
        q = m.update((0, 0, 0), LEVEL, 0.01)
    assert q == pytest.approx((1, 0, 0, 0), abs=1e-6)


def test_tilt_found_from_gravity():
    roll = math.radians(30)
    accel = (0.0, G * math.sin(roll), G * math.cos(roll))     # rolled 30 deg about x
    m = f.Madgwick()
    for _ in range(50):
        q = m.update((0, 0, 0), accel, 0.01)
    r, p, y = f.euler_deg(q)
    assert (r, p, y) == pytest.approx((30, 0, 0), abs=0.5)


def test_yaw_integrates_gyro():
    m = f.Madgwick(beta=0.05)
    for _ in range(100):                                       # 1 s at 45 deg/s about z
        q = m.update((0, 0, math.radians(45)), LEVEL, 0.01)
    assert f.euler_deg(q)[2] == pytest.approx(45, abs=1.0)


def test_magnetometer_pulls_yaw_to_north():
    m = f.Madgwick(beta=0.5)
    mag = (20.0, 0.0, -40.0)                                   # north along x, pointing down
    m.q = (math.cos(math.radians(20)), 0, 0, math.sin(math.radians(20)))   # starts 40 deg off
    m.initialized = True
    for _ in range(2000):
        q = m.update((0, 0, 0), LEVEL, 0.01, mag)
    assert abs(f.euler_deg(q)[2]) < 2.0


def test_parse_axes():
    assert f.parse_axes('y,x,-z')((1, 2, 3)) == (2, 1, -3)
    assert f.parse_axes('x, y, z')((1, 2, 3)) == (1, 2, 3)
    for bad in ('x,x,z', 'x,y', 'a,b,c'):
        with pytest.raises(ValueError):
            f.parse_axes(bad)


def test_processor_calibrates_then_filters():
    proc = f.ImuProcessor(duration=1.0)
    gyro, q, event = run(proc, 0.5, (0.03, 0.0, 0.01))
    assert q is None and event == 'collecting'
    gyro, q, event = run(proc, 1.0, (0.03, 0.0, 0.01), t0=0.5)
    assert gyro == pytest.approx((0, 0, 0)) and q is not None
    _, q, _ = run(proc, 60, (0.03, 0.0, 0.01), t0=1.5)          # one still minute
    assert abs(f.euler_deg(q)[2]) < 0.5                         # no bias drift
    unfixed = f.ImuProcessor(calibrate=False)
    _, q, _ = run(unfixed, 60, (0.0, 0.0, 0.01))
    assert abs(f.euler_deg(q)[2]) > 30                          # 0.57 deg/s for a minute
    assert proc.recalibrate() and proc.calibrating


# --- nodes -----------------------------------------------------------------------------------

class Mpu6050Bus:
    """MPU6050 registers: level, gyro offset 1 deg/s on z at +-250 dps (131 LSB per deg/s)."""
    mock_mode = False

    def __init__(self):
        self.regs = {}
        self.words = {0x3B: 0, 0x3D: 0, 0x3F: 16384, 0x41: 0, 0x43: 0, 0x45: 0, 0x47: 131}

    def write_byte_data(self, addr, reg, value):
        self.regs[reg] = value

    def read_byte_data(self, addr, reg):
        if reg in self.words:
            return (self.words[reg] >> 8) & 0xFF
        if reg - 1 in self.words:
            return self.words[reg - 1] & 0xFF
        return self.regs.get(reg, 0)

    def close(self):
        pass


def test_mpu6050_accel_range_goes_to_accel_config(ros, monkeypatch):
    import xpi_sensors.mpu6050_node as mod
    bus = Mpu6050Bus()
    bus.regs[0x1A] = 0x03                                       # DLPF setting must survive
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: bus)
    ros.OVERRIDES.update(accel_fsr=2)
    mod.MPU6050Node()
    assert bus.regs[0x1C] == 2 << 3 and bus.regs[0x1A] == 0x03


def test_mpu6050_bias_and_orientation(ros, monkeypatch):
    import xpi_sensors.mpu6050_node as mod
    bus = Mpu6050Bus()
    monkeypatch.setattr(mod, 'get_smbus', lambda bus_id, mock=False: bus)
    clock = [0.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    ros.OVERRIDES.update(gyro_calibration_time=1.0)
    node = mod.MPU6050Node()
    for i in range(300):
        clock[0] = i / 50
        node.timer_callback()
    raw = node.imu_publisher.messages[-1]
    assert raw.orientation_covariance[0] == -1.0
    assert raw.angular_velocity.z == pytest.approx(0.0, abs=1e-9)          # 1 deg/s removed
    data = node.imu_data_publisher.messages[-1]
    assert data.orientation_covariance[0] > 0 and data.orientation.w == pytest.approx(1.0, abs=1e-3)
    assert any('gyro calibrated' in r['msg'] for r in ros.LOG)


def test_mpu9250_mock_units_and_orientation(ros, monkeypatch):
    import xpi_sensors.mpu9250_node as mod
    clock = [0.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    ros.OVERRIDES.update(mock_hardware=True, calibrate_gyro=False)
    node = mod.MPU9250Node()
    for i in range(10):
        clock[0] = i / 20
        node.timer_callback()
    msg = node.imu_pub.messages[-1]
    assert msg.linear_acceleration.z == pytest.approx(9.80665)              # was 96 m/s^2
    assert msg.orientation_covariance[0] > 0
    m = node.mag_pub.messages[-1].magnetic_field                             # mock (20, 30, -10) uT
    assert (m.x, m.y, m.z) == pytest.approx((30e-6, 20e-6, 10e-6))          # AK8963 -> IMU axes


def test_orientation_off_means_unknown(ros):
    from xpi_sensors.mpu9250_node import MPU9250Node
    ros.OVERRIDES.update(mock_hardware=True, orientation=False, calibrate_gyro=False)
    node = MPU9250Node()
    node.timer_callback()
    assert node.imu_pub.messages[-1].orientation_covariance[0] == -1.0


def test_bmi323_calibrate_service(ros, monkeypatch):
    import xpi_sensors.bmi323_node as mod
    clock = [0.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    ros.OVERRIDES.update(mock_hardware=True, gyro_calibration_time=1.0)
    node = mod.BMI323Node()
    for i in range(80):
        clock[0] = i / 50
        node.imu_callback()
    assert not node.fusion.calibrating
    assert node.imu_pub.messages[-1].angular_velocity.x == pytest.approx(0.0, abs=1e-3)   # 0.5 deg/s bias gone
    srv = next(s for s in node.services_ if s.srv_name.endswith('calibrate_gyro'))
    from std_srvs.srv import Trigger
    resp = srv.callback(Trigger.Request(), Trigger.Response())
    assert resp.success and 'keep the robot still' in resp.message and node.fusion.calibrating
