"""BLE SLAM: range-only pose graph and the node's LOCALIZATION / MAPPING modes."""
import json
import math
from types import SimpleNamespace as P

import numpy as np
import pytest

from xpi_navigation.range_pose_graph import RangePoseGraph

BEACONS = {'A': (0.0, 4.0), 'B': (5.0, 0.0), 'C': (5.0, 5.0), 'D': (-1.0, -1.0)}


def drive(graph, steps=300, noise=0.15, drift=0.004, seed=1, beacons=BEACONS):
    """Curvy path with drifting odometry and log-normal RSSI range noise; returns errors."""
    rng = np.random.default_rng(seed)
    true, odom, errors = np.zeros(2), np.zeros(2), []
    for i in range(steps):
        a = i * 0.05
        step = 0.08 * np.array([math.cos(a * 0.7), math.sin(a)])
        true, odom = true + step, odom + step + [drift, 0.0] + rng.normal(0, 0.005, 2)
        ranges = {b: float(np.linalg.norm(true - xy) * math.exp(rng.normal(0, noise)))
                  for b, xy in beacons.items() if rng.random() < 0.8}
        graph.add(odom, ranges)
        graph.optimize()
        errors.append((np.linalg.norm(graph.pose() - true), np.linalg.norm(odom - true)))
    return np.array(errors)


def test_slam_beats_odometry_and_maps_beacons():
    g = RangePoseGraph(window=40)
    err = drive(g)
    slam, odom = err[-50:].mean(axis=0)
    assert slam < 0.5 * odom and slam < 0.5
    est = g.beacon_map()
    assert set(est) == set(BEACONS)
    for b, xy in BEACONS.items():
        assert np.linalg.norm(est[b][0] - xy) < 1.2, b
    assert len(g.keyframes) == 40                     # sliding window


def test_fixed_beacons_stay_put():
    g = RangePoseGraph(window=30, fixed_beacons={'A': [0, 4, 1.5], 'B': [5, 0, 1.5]})
    drive(g, steps=150)
    m = g.beacon_map()
    assert m['A'][0].tolist() == [0.0, 4.0] and m['A'][1] == 0.0
    assert 'C' in m and 'D' in m


def test_beacon_not_added_from_a_straight_line():
    g = RangePoseGraph()
    for i in range(30):                               # straight along x: mirror ambiguity
        x = 0.2 * i
        g.add([x, 0.0], {'Z': math.hypot(x - 2.0, 3.0)})
    assert 'Z' not in g.beacons and 'Z' in g.pending
    for i in range(10):                               # now turn away from the line
        g.add([5.8, 0.2 * (i + 1)], {'Z': math.hypot(3.8, 0.2 * (i + 1) - 3.0)})
    assert 'Z' in g.beacons
    assert np.linalg.norm(g.beacons['Z'] - [2.0, 3.0]) < 0.1


def test_bad_ranges_ignored_and_keyframes_merge():
    g = RangePoseGraph(keyframe_distance=0.5)
    g.add([0, 0], {'A': 'x', 'B': -1, 'C': float('nan'), 'D': 2.0})
    g.add([0.1, 0], {'D': 2.1})                       # closer than keyframe_distance: same keyframe
    assert len(g.keyframes) == 1 and g.keyframes[0].ranges == {'D': [2.0, 2.1]}
    assert not g.optimize()                           # no beacon added yet: nothing to solve


# --- node ---------------------------------------------------------------------------------

@pytest.fixture
def beacons_file(tmp_path):
    path = tmp_path / 'beacons.yaml'
    path.write_text('beacons:\n' + ''.join(f'  "{b}": [{x}, {y}, 1.5]\n' for b, (x, y) in BEACONS.items()))
    return str(path)


def node_with(ros, **params):
    from xpi_navigation.ble_slam_node import BLESLAMNode
    ros.OVERRIDES.update(params)
    node = BLESLAMNode()
    subs = {s.topic: s for s in node.subscriptions_}
    pubs = {p.topic: p for p in node.publishers_}
    return node, subs, pubs


def ranges_msg(at):
    return P(data=json.dumps({b: math.dist(at, xy) for b, xy in BEACONS.items()}))


def odom_msg(x, y):
    q = P(x=0.0, y=0.0, z=0.0, w=1.0)
    return P(pose=P(pose=P(position=P(x=x, y=y, z=0.0), orientation=q)))


def test_localization(ros, beacons_file):
    node, subs, pubs = node_with(ros, beacons_file=beacons_file)
    subs['/ble_ranging_node/raw_ranges'].callback(ranges_msg((2.0, 1.5)))
    pose = pubs['~/pose'].messages[-1]
    assert (pose.pose.pose.position.x, pose.pose.pose.position.y) == (pytest.approx(2.0, abs=1e-3),
                                                                     pytest.approx(1.5, abs=1e-3))
    assert pose.header.frame_id == 'map' and 0 < pose.pose.covariance[0] < 5.0


def test_localization_needs_beacons(ros, tmp_path):
    from xpi_navigation.ble_slam_node import BLESLAMNode
    with pytest.raises(ValueError, match='3 or more'):
        BLESLAMNode()
    ros.OVERRIDES['beacons_file'] = str(tmp_path / 'missing.yaml')
    with pytest.raises(FileNotFoundError):
        BLESLAMNode()


def test_mapping_publishes_and_saves_map(ros, tmp_path):
    out = tmp_path / 'map.yaml'
    node, subs, pubs = node_with(ros, mode='MAPPING', save_beacons_file=str(out),
                                 ranges_topic='/r', odom_topic='/o')
    subs['/r'].callback(ranges_msg((0, 0)))           # no odometry yet: warn, nothing published
    assert not pubs['~/pose'].messages
    for i in range(40):
        a = i * 0.25
        at = (2.0 + 1.5 * math.cos(a), 2.0 + 1.5 * math.sin(a))
        subs['/o'].callback(odom_msg(*at))
        subs['/r'].callback(ranges_msg(at))
    beacons = json.loads(pubs['~/mapped_beacons'].messages[-1].data)
    assert set(beacons) == set(BEACONS)
    node.destroy_node()
    from xpi_navigation.ble_slam_node import load_beacons
    saved = load_beacons(str(out))
    assert set(saved) == set(BEACONS) and len(saved['A']) == 3


def test_bad_json_and_mode(ros, beacons_file):
    node, subs, pubs = node_with(ros, beacons_file=beacons_file)
    subs['/ble_ranging_node/raw_ranges'].callback(P(data='not json'))
    subs['/ble_ranging_node/raw_ranges'].callback(P(data='[1, 2]'))
    assert not pubs['~/pose'].messages
    from xpi_navigation.ble_slam_node import BLESLAMNode
    ros.OVERRIDES['mode'] = 'EKF'
    with pytest.raises(ValueError, match='mode'):
        BLESLAMNode()
