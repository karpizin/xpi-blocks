"""ArUco tracker: camera topics by parameter, uncalibrated camera_info ignored."""
import sys
import types

import pytest
from sensor_msgs.msg import CameraInfo, Image

pytest.importorskip('cv2')


@pytest.fixture
def tracker(ros, monkeypatch):
    if 'tf_transformations' not in sys.modules:     # apt package, absent outside ROS
        monkeypatch.setitem(sys.modules, 'tf_transformations',
                            types.SimpleNamespace(quaternion_from_matrix=lambda m: (0, 0, 0, 1)))
    import cv2
    if not hasattr(cv2, 'aruco'):
        pytest.skip('OpenCV without the aruco module')
    from xpi_vision.aruco_tracker_node import ArucoTrackerNode
    return ArucoTrackerNode()


def test_default_topics_are_the_camera_launch(tracker):
    subs = {s.msg_type: s.topic for s in tracker.subscriptions_}
    assert subs[Image] == '/camera/image_raw'
    assert subs[CameraInfo] == '/camera/camera_info'


def test_uncalibrated_info_keeps_defaults(tracker):
    before = tracker.mtx.copy()
    tracker.info_callback(CameraInfo(k=[0.0] * 9, d=[]))
    assert (tracker.mtx == before).all() and not tracker.calibrated


def test_calibrated_info_is_used(tracker):
    k = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
    tracker.info_callback(CameraInfo(k=k, d=[0.1, 0.0, 0.0, 0.0, 0.0]))
    assert tracker.calibrated and tracker.mtx[0, 0] == 500.0 and tracker.dist[0] == 0.1
