"""VL53L5CX / VL53L8CX: zone orientation, geometry, validity, messages, settings."""
import math
import struct
from types import SimpleNamespace as P

import numpy as np
import pytest

from xpi_sensors import vl53lxcx as tof


def test_zone_order_is_mirrored():
    # zone 0 = top-right of the scene, zone n-1 = top-left, last zone = bottom-left
    g = tof.zone_grid(range(16), 4)
    assert g[0, 3] == 0 and g[0, 0] == 3 and g[3, 0] == 15
    assert tof.zone_grid(range(16), 4, flip_horizontal=True)[0, 0] == 0
    assert tof.zone_grid(range(16), 4, flip_horizontal=True, flip_vertical=True)[3, 0] == 0  # upside down


def test_flat_wall_points():
    n = 8
    depth = np.full((n, n), 2.0)
    pts = tof.points(depth)
    assert np.allclose(pts[..., 0], 2.0)                      # perpendicular distance
    half = 2.0 * math.tan(math.radians(22.5))
    assert pts[0, 0, 1] == pytest.approx(half * 7 / 8)       # top-left image zone: +y (left), +z (up)
    assert pts[0, 0, 2] == pytest.approx(half * 7 / 8)
    assert pts[7, 7, 1] == pytest.approx(-half * 7 / 8) and pts[7, 7, 2] < 0


def test_invalid_zones_are_nan():
    n = 4
    dist = [1000] * 16
    status = [5] * 16
    status[0] = 255            # no target, top-right
    status[1] = 6              # lower-confidence valid
    dist[2] = 5000             # beyond max_range
    status[3] = 12             # rejected by default
    d = tof.depth_grid(dist, status, n, max_range=4.0)
    assert np.isnan(d[0, 3]) and d[0, 2] == 1.0 and np.isnan(d[0, 1]) and np.isnan(d[0, 0])
    assert np.isfinite(d[1:]).all()


def test_nearest_with_height_band():
    depth = np.full((8, 8), 3.0)
    depth[7, :] = 0.4                                        # bottom row: the floor
    depth[3, 4] = 1.2                                        # obstacle near the middle
    pts = tof.points(depth)
    assert tof.nearest(pts) == pytest.approx(0.4)
    assert tof.nearest(pts, min_z=-0.1) == pytest.approx(1.2)
    assert tof.nearest(tof.points(np.full((4, 4), np.nan))) == math.inf


# --- node -----------------------------------------------------------------------------------

class FakeSensor:
    def __init__(self):
        self.stopped = False

    def check_data_ready(self):
        return False

    def stop_ranging(self):
        self.stopped = True


@pytest.fixture
def make(ros):
    made = []

    def make(sensor=None, **params):
        from xpi_sensors.vl53lxcx_node import VL53LxCXNode
        ros.OVERRIDES.update(params)
        node = VL53LxCXNode(sensor=sensor or FakeSensor())
        made.append(node)
        return node
    yield make
    for node in made:
        node.destroy_node()


def pub(node, topic):
    return next(p for p in node.publishers_ if p.topic == topic)


def test_messages(make):
    node = make(resolution=4, frame_id='tof')
    dist = [800] * 16
    status = [5] * 16
    status[5] = 255
    node.publish(P(distance_mm=dist, target_status=status, signal_per_spad=[7.0] * 16))

    img = pub(node, '~/depth').messages[-1]
    assert (img.height, img.width, img.encoding, img.step) == (4, 4, '32FC1', 16)
    depth = np.frombuffer(bytes(img.data), '<f4').reshape(4, 4)
    assert np.isnan(depth[1, 2]) and depth[0, 0] == pytest.approx(0.8)   # zone 5 -> row 1, col 2

    cloud = pub(node, '~/points').messages[-1]
    assert (cloud.height, cloud.width, cloud.point_step) == (4, 4, 16)
    assert [f.name for f in cloud.fields] == ['x', 'y', 'z', 'intensity'] and not cloud.is_dense
    x, y, z, i = struct.unpack_from('<4f', bytes(cloud.data), 0)          # top-left point
    assert x == pytest.approx(0.8) and y > 0 and z > 0 and i == 7.0

    rng = pub(node, '~/nearest').messages[-1]
    assert rng.range == pytest.approx(0.8) and rng.header.frame_id == 'tof'
    assert rng.field_of_view == pytest.approx(math.radians(45))


def test_nothing_in_range_is_inf(make):
    node = make(resolution=4)
    node.publish(P(distance_mm=[0] * 16, target_status=[255] * 16, signal_per_spad=None))
    assert pub(node, '~/nearest').messages[-1].range == math.inf


@pytest.mark.parametrize('params,match', [
    (dict(resolution=6), 'resolution'),
    (dict(ranging_frequency=20), '1..15'),
    (dict(resolution=4, ranging_frequency=61), '1..60'),
    (dict(model='VL53L7CX'), 'model'),
    (dict(target_order='far'), 'target_order'),
])
def test_bad_settings(make, params, match):
    with pytest.raises(ValueError, match=match):
        make(**params)


def test_mock_thread_publishes_and_stops(ros):
    import time
    from xpi_sensors.vl53lxcx_node import VL53LxCXNode
    ros.OVERRIDES.update(mock_hardware=True, resolution=4, ranging_frequency=60)
    node = VL53LxCXNode()
    try:
        for _ in range(200):
            if len(pub(node, '~/points').messages) >= 3:
                break
            time.sleep(0.01)
        rng = pub(node, '~/nearest').messages[-1].range
        assert len(pub(node, '~/points').messages) >= 3 and rng == pytest.approx(0.6)
    finally:
        node.destroy_node()
    assert not node.reader.is_alive()


def test_destroy_stops_ranging(make):
    s = FakeSensor()
    node = make(sensor=s)
    node.destroy_node()
    assert s.stopped


def test_firmware_lookup_fix(tmp_path):
    pkg = tmp_path / 'python3.10' / 'vl53lxcx'
    pkg.mkdir(parents=True)
    (pkg / 'vl53l5cx_fw.bin').write_bytes(b'\0' * 10)
    lib = P(__file__=str(pkg / '__init__.py'))
    tof._fix_firmware_lookup(lib)
    # the library passes '<its dir with the dotted part cut>/vl53l5cx_fw.bin'
    assert lib._find_file(str(tmp_path / 'python3' / 'vl53l5cx_fw.bin'), 10) == str(pkg / 'vl53l5cx_fw.bin')
    with pytest.raises(ValueError, match='size'):
        lib._find_file('vl53l5cx_fw.bin', 11)
    with pytest.raises(ValueError, match='could not find'):
        lib._find_file('vl53l8cx_fw.bin', 10)
