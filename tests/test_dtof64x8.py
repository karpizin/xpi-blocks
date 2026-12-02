"""DFRobot SEN0682 64x8 dToF LiDAR: protocol, frame parsing, axes, scan, node outputs."""
import math
import struct

import numpy as np
import pytest

from xpi_sensors import dtof64x8 as dt


def test_configure_sequence():
    port = dt.SimulatedPort()
    dt.DTof64x8(port).configure(sleep=lambda s: None)
    assert port.commands == ['AT+STREAM_CONTROL=0', 'AT+SPAD_FRAME_MODE=1',
                             'AT+SPAD_OUTPUT_LINE_DATA=0,32,63', 'AT+SAVE_CONFIG', 'AT+STREAM_CONTROL=1']
    port.commands.clear()
    dt.DTof64x8(port).configure(save=False, sleep=lambda s: None)
    assert 'AT+SAVE_CONFIG' not in port.commands


def test_no_answer():
    class Silent(dt.SimulatedPort):
        def write(self, data):
            pass
    with pytest.raises(OSError, match='no OK'):
        dt.DTof64x8(Silent()).command('AT+STREAM_CONTROL=1', timeout=0.05)


def test_sync_after_noise():
    port = dt.SimulatedPort()
    lidar = dt.DTof64x8(port)
    port.write(b'AT+SPAD_TRIG_ONE_FRAME=1\n')
    port.out[:0] = b'\nO\nOK garbage'           # partial matches before the real OK
    assert lidar._wait_sync(0.1)
    assert len(port.out) == dt.FRAME_BYTES


def test_parse_frame_layout():
    data = bytearray(dt.FRAME_BYTES)
    struct.pack_into('<hhhh', data, (1 * 64 + 5) * 8, -120, 40, 1500, 77)   # line 1, point 5
    pts, inten = dt.parse_frame(bytes(data))
    assert pts.shape == (8, 64, 3)
    assert pts[1, 5] == pytest.approx([-0.12, 0.04, 1.5])
    assert inten[1, 5] == 77
    with pytest.raises(ValueError):
        dt.parse_frame(b'\0' * 100)


def test_to_ros_axes_and_invalid():
    s = np.zeros((1, 3, 3), dtype=np.float32)
    s[0, 0] = (0.5, 0.2, 2.0)                  # right, down, forward
    s[0, 1] = (0.0, 0.0, 0.0)                  # no return
    s[0, 2] = (0.0, 0.0, 6.0)                  # beyond max_range
    pts = dt.to_ros(s, dt.parse_axes('z,-x,-y'), 0.1, 5.0)
    assert pts[0, 0] == pytest.approx([2.0, -0.5, -0.2])
    assert np.isnan(pts[0, 1]).all() and np.isnan(pts[0, 2]).all()
    with pytest.raises(ValueError):
        dt.parse_axes('x,x,z')


def test_simulated_scene_scan_and_nearest():
    pts, _ = dt.parse_frame(dt.SimulatedPort().frame())
    ros = dt.to_ros(pts, dt.parse_axes('z,-x,-y'), 0.1, 5.0)
    angle_min, inc, ranges = dt.scan(ros, min_z=-1.0, max_z=1.0)
    assert angle_min == pytest.approx(math.radians(-60 + 120 / 128))
    assert inc == pytest.approx(math.radians(120 / 64))
    # straight ahead: the box; at the edge: the wall seen at an angle
    assert ranges[31] == pytest.approx(0.8, abs=0.02) and ranges[32] == pytest.approx(0.8, abs=0.02)
    assert ranges[0] == pytest.approx(2.0 / math.cos(math.radians(60 - 120 / 128)), rel=0.02)
    # left of the sensor (sensor x negative) is ROS +y: the last beams (positive angles)
    assert np.isfinite(ranges).all()
    assert dt.nearest(ros) == pytest.approx(0.8, abs=0.01)
    assert dt.nearest(ros, 5.0, 6.0) == math.inf


@pytest.fixture
def node(ros):
    from xpi_sensors.dtof64x8_node import DTof64x8Node
    made = []

    def make(**params):
        ros.OVERRIDES.update({'mock_hardware': True, 'rate': 1.0, **params})
        n = DTof64x8Node()
        made.append(n)
        n.stop_event.set()                      # drive publish() by hand
        n.reader.join(timeout=2.0)
        return n
    yield make
    for n in made:
        n.destroy_node()


def test_node_outputs(node):
    n = node(scan_min_z=-1.0, scan_max_z=1.0)
    n.publish(n.lidar.read_frame())
    cloud = n.pub_points.messages[-1]
    assert (cloud.height, cloud.width, cloud.point_step, len(cloud.data)) == (8, 64, 16, 512 * 16)
    assert [f.name for f in cloud.fields] == ['x', 'y', 'z', 'intensity']
    depth = n.pub_depth.messages[-1]
    assert (depth.height, depth.width, depth.encoding) == (8, 64, '32FC1')
    scan = n.pub_scan.messages[-1]
    assert len(scan.ranges) == 64 and scan.header.frame_id == 'dtof_link'
    assert scan.ranges[32] == pytest.approx(0.8, abs=0.02)
    assert n.pub_nearest.messages[-1].range == pytest.approx(0.8, abs=0.01)


def test_node_height_band(node):
    n = node(scan_min_z=1.0, scan_max_z=2.0)   # above everything the sensor sees
    n.publish(n.lidar.read_frame())
    assert n.pub_nearest.messages[-1].range == math.inf
    assert all(math.isinf(r) for r in n.pub_scan.messages[-1].ranges)


@pytest.mark.parametrize('params,match', [(dict(rate=50.0), 'rate'), (dict(axes='x,y'), 'axes'),
                                          (dict(min_range=6.0), 'min_range'),
                                          (dict(scan_min_z=1.0, scan_max_z=0.0), 'scan_min_z')])
def test_bad_params(node, params, match):
    with pytest.raises(ValueError, match=match):
        node(**params)


def test_no_port(ros, monkeypatch):
    import sys
    import types

    from xpi_commons.hardware import HardwareUnavailableError
    from xpi_sensors.dtof64x8_node import DTof64x8Node

    def broken(*a, **k):
        raise OSError('no such port')
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=broken))
    with pytest.raises(HardwareUnavailableError):
        DTof64x8Node()
