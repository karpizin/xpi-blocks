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
