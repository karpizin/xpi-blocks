"""beacon_slam_node: ranges to unknown beacons plus odometry give the beacon map."""
import json
import math

import numpy as np
import pytest
from nav_msgs.msg import Odometry
from std_msgs.msg import String

pytest.importorskip('scipy')

BEACONS = {'1': (2.0, 3.0), '2': (-1.5, 4.0)}
PATH = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.5), (2.0, 1.5), (1.0, 2.0), (0.0, 1.0), (-1.0, 0.5)]


@pytest.fixture
def slam(ros):
    from xpi_navigation.beacon_slam_node import BeaconSLAMNode
    return BeaconSLAMNode()


def odom(x, y):
    m = Odometry()
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    return m


def ranges(slam, x, y, beacons=BEACONS):
    slam.cb_odom(odom(x, y))
    slam.cb_ranges(String(data=json.dumps({b: math.dist((x, y), p) for b, p in beacons.items()})))


def test_odometry_moves_the_robot(slam):
    slam.cb_odom(odom(1.5, -2.0))
    assert list(slam.robot_pos) == [1.5, -2.0]


def test_new_beacon_is_placed_north_of_the_robot(slam, ros):
    slam.cb_odom(odom(1.0, 1.0))
    slam.cb_ranges(String(data='{"7": 2.5}'))
    assert list(slam.beacons['7']) == [1.0, 3.5]
    assert slam.history[0][1:] == ('7', 2.5)
    assert any('Discovered new beacon 7' in r['msg'] for r in ros.LOG)
    slam.cb_ranges(String(data='{"7": 2.4}'))                 # known beacon: not moved
    assert list(slam.beacons['7']) == [1.0, 3.5] and len(slam.history) == 2


@pytest.mark.parametrize('data', ['not json', '{"1": "far"}', '[1, 2]'])
def test_bad_ranges_are_logged(slam, ros, data):
    slam.cb_ranges(String(data=data))
    assert any('Error parsing ranges' in r['msg'] for r in ros.LOG)


def test_history_is_capped(slam):
    for i in range(520):
        slam.cb_ranges(String(data=json.dumps({'1': 1.0 + i * 0.001})))
    assert len(slam.history) == 500
    assert slam.history[0][2] == pytest.approx(1.020)        # the oldest went first


def test_needs_two_beacons_and_data(slam):
    slam.optimize_map()
    ranges(slam, 0.0, 0.0, {'1': BEACONS['1']})
    slam.optimize_map()
    assert slam.map_pub.messages == []


def test_optimization_fits_the_ranges(slam):
    for x, y in PATH:
        ranges(slam, x, y)
    slam.optimize_map()
    beacon_map = json.loads(slam.map_pub.messages[-1].data)
    assert set(beacon_map) == {'1', '2'}
    for b, true in BEACONS.items():
        est = np.array(beacon_map[b])
        # ranges from a path that is not a straight line fix each beacon (up to the fit)
        assert np.linalg.norm(est - np.array(true)) < 0.1, (b, est, true)
