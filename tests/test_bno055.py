"""BNO055: quaternion order (w, x, y, z) and acceleration with gravity in sensor_msgs/Imu."""
import types

import pytest


class FakeBNO055:
    quaternion = (0.7071, 0.0, 0.0, 0.7071)     # w, x, y, z: 90 deg about z
    euler = (90.0, 1.0, 2.0)                    # heading, roll, pitch
    gyro = (0.1, 0.2, 0.3)
    acceleration = (0.0, 0.0, 9.81)             # gravity included
    linear_acceleration = (0.0, 0.0, 0.0)       # gravity removed: must not be used
    calibration_status = (3, 3, 3, 3)


@pytest.fixture
def node(ros, monkeypatch):
    import xpi_sensors.bno055_node as mod
    monkeypatch.setattr(mod, 'HAS_HARDWARE', True)
    monkeypatch.setattr(mod, 'blinka_i2c', lambda bus: object())
    monkeypatch.setattr(mod, 'adafruit_bno055',
                        types.SimpleNamespace(BNO055_I2C=lambda i2c: FakeBNO055()), raising=False)
    ros.OVERRIDES.update(mock_hardware=False)
    n = mod.BNO055Node()
    n.timer_callback()
    return n


def test_quaternion_order(node):
    o = node.imu_pub.messages[-1].orientation
    assert (o.w, o.x, o.y, o.z) == pytest.approx((0.7071, 0.0, 0.0, 0.7071))


def test_acceleration_includes_gravity(node):
    a = node.imu_pub.messages[-1].linear_acceleration
    assert (a.x, a.y, a.z) == pytest.approx((0.0, 0.0, 9.81))


def test_gyro(node):
    g = node.imu_pub.messages[-1].angular_velocity
    assert (g.x, g.y, g.z) == pytest.approx((0.1, 0.2, 0.3))


def test_missing_readings_marked_unknown():
    from xpi_sensors.bno055_node import imu_from_bno055
    msg = imu_from_bno055((None,) * 4, (None,) * 3, (0.0, 0.0, 9.81))
    assert msg.orientation_covariance[0] == -1.0
    assert msg.angular_velocity_covariance[0] == -1.0
    assert msg.linear_acceleration_covariance[0] == 0.0


def test_mock_is_identity(ros):
    from xpi_sensors.bno055_node import BNO055Node
    ros.OVERRIDES.update(mock_hardware=True)
    n = BNO055Node()
    n.timer_callback()
    assert n.imu_pub.messages[-1].orientation.w == 1.0


def test_library_quaternion_register_starts_with_w():
    """BNO055 datasheet 4.3: QUA_Data_w at 0x20, then x, y, z; the library reads 4 values from 0x20."""
    lib = pytest.importorskip('adafruit_bno055')
    src = open(lib.__file__).read()
    assert '_quaternion = _ScaledReadOnlyStruct(0x20, "<hhhh"' in src


# --- calibration profile ---------------------------------------------------------------------

class CalibratingBNO055(FakeBNO055):
    def __init__(self, status=(3, 3, 3, 3)):
        self.calibration_status = status
        self.offsets_accelerometer = (-20, 15, 3)
        self.offsets_magnetometer = (230, -120, 380)
        self.offsets_gyroscope = (-2, 1, 0)
        self.radius_accelerometer = 1000
        self.radius_magnetometer = 655
        self.writes = []

    def __setattr__(self, key, value):
        if key.startswith(('offsets_', 'radius_')) and hasattr(self, 'writes'):
            self.writes.append((key, value))
        object.__setattr__(self, key, value)


def make(ros, monkeypatch, sensor, **params):
    import xpi_sensors.bno055_node as mod
    monkeypatch.setattr(mod, 'HAS_HARDWARE', True)
    monkeypatch.setattr(mod, 'blinka_i2c', lambda bus: object())
    monkeypatch.setattr(mod, 'adafruit_bno055',
                        types.SimpleNamespace(BNO055_I2C=lambda i2c: sensor), raising=False)
    ros.OVERRIDES.update(mock_hardware=False, **params)
    return mod.BNO055Node()


def test_calibration_saved_once_when_fully_calibrated(ros, monkeypatch, tmp_path):
    import json
    path = tmp_path / 'cal.json'
    sensor = CalibratingBNO055(status=(2, 3, 3, 1))
    node = make(ros, monkeypatch, sensor, calibration_file=str(path))
    node.timer_callback()
    assert not path.exists()                                 # not fully calibrated yet
    sensor.calibration_status = (3, 3, 3, 3)
    node.timer_callback()
    data = json.loads(path.read_text())
    assert data['offsets_magnetometer'] == [230, -120, 380] and data['radius_magnetometer'] == 655
    path.unlink()
    node.timer_callback()
    assert not path.exists()                                 # once per run


def test_calibration_restored_at_start(ros, monkeypatch, tmp_path):
    import json
    path = tmp_path / 'cal.json'
    path.write_text(json.dumps({'offsets_accelerometer': [1, 2, 3], 'offsets_magnetometer': [4, 5, 6],
                                'offsets_gyroscope': [7, 8, 9], 'radius_accelerometer': 1000,
                                'radius_magnetometer': 500}))
    sensor = CalibratingBNO055(status=(0, 3, 0, 0))
    make(ros, monkeypatch, sensor, calibration_file=str(path))
    assert ('offsets_magnetometer', (4, 5, 6)) in sensor.writes
    assert ('radius_magnetometer', 500) in sensor.writes
    assert any('calibration restored' in r['msg'] for r in ros.LOG)


@pytest.mark.parametrize('content', ['not json', '{"offsets_accelerometer": [1, 2]}',
                                     '{"offsets_accelerometer": [1,2,3], "offsets_magnetometer": [1,2,3],'
                                     ' "offsets_gyroscope": [1,2,3], "radius_accelerometer": 0,'
                                     ' "radius_magnetometer": 1}'])
def test_bad_calibration_file_ignored(ros, monkeypatch, tmp_path, content):
    path = tmp_path / 'cal.json'
    path.write_text(content)
    sensor = CalibratingBNO055()
    make(ros, monkeypatch, sensor, calibration_file=str(path))
    assert sensor.writes == []
    assert any('ignoring calibration file' in r['msg'] for r in ros.LOG)


def test_save_service_and_disabled_file(ros, monkeypatch, tmp_path):
    path = tmp_path / 'sub' / 'cal.json'
    node = make(ros, monkeypatch, CalibratingBNO055(status=(1, 3, 2, 0)),
                calibration_file=str(path), save_calibration=False)
    node.timer_callback()
    assert not path.exists()                                 # auto-save off
    srv = next(s for s in node.services_ if s.srv_name.endswith('save_calibration'))
    from std_srvs.srv import Trigger
    resp = srv.callback(Trigger.Request(), Trigger.Response())
    assert resp.success and path.exists() and 'not fully calibrated' in resp.message
    ros.OVERRIDES.update(calibration_file='')
    import xpi_sensors.bno055_node as mod
    n2 = mod.BNO055Node()
    assert n2.calibration_file == ''


def test_mock_calibration_round_trip(ros, tmp_path, monkeypatch):
    import xpi_sensors.bno055_node as mod
    clock = [0.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])
    path = tmp_path / 'cal.json'
    ros.OVERRIDES.update(mock_hardware=True, calibration_file=str(path))
    node = mod.BNO055Node()
    node.timer_callback()
    assert not path.exists()
    clock[0] = 10.0
    node.timer_callback()
    assert path.exists()
