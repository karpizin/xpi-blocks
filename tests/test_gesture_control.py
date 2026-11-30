"""Gesture control: classification, modes, hand loss, image decoding, Tasks API detector."""
import os
from types import SimpleNamespace as P

import numpy as np
import pytest

from xpi_inputs import gesture_control_node as g


def hand(up=(), at=(0.5, 0.5)):
    """21 landmarks: wrist at the bottom, each finger extended (tip far) or curled."""
    cx, cy = at
    lm = [P(x=cx, y=cy + 0.2) for _ in range(21)]
    for tip, mcp, name in [(4, 2, 'thumb'), (8, 5, 'index'), (12, 9, 'middle'),
                           (16, 13, 'ring'), (20, 17, 'pinky')]:
        lm[mcp] = P(x=cx, y=cy)
        lm[tip] = P(x=cx, y=cy - 0.2 if name in up else cy + 0.15)
    return lm


@pytest.mark.parametrize('up,name', [
    ((), 'FIST'), (('thumb', 'index', 'middle', 'ring', 'pinky'), 'OPEN'),
    (('index',), 'POINTING'), (('thumb',), 'THUMB_UP'), (('index', 'middle'), 'UNKNOWN')])
def test_classify(up, name):
    assert g.classify(hand(up)) == name


class FakeDetector:
    def __init__(self):
        self.hands, self.frames, self.closed = [], [], False

    def detect(self, rgb):
        self.frames.append(rgb)
        return self.hands

    def close(self):
        self.closed = True


@pytest.fixture
def make(ros):
    def make(**params):
        ros.OVERRIDES.update(params)
        det = FakeDetector()
        return g.GestureControlNode(detector=det), det
    return make


def pub(node, topic):
    return next(p for p in node.publishers_ if p.topic == topic)


def test_proportional_deadman_and_hand_loss(make):
    node, _ = make()
    tw = pub(node, 'cmd_vel/gesture')
    node.process([hand((), at=(0.75, 0.25))])            # fist, right and up
    assert tw.messages[-1].linear.x == pytest.approx(0.25)
    assert tw.messages[-1].angular.z == pytest.approx(-0.5)
    node.process([hand(('thumb', 'index', 'middle', 'ring', 'pinky'))])   # open: stop
    assert tw.messages[-1].linear.x == 0.0
    n = len(tw.messages)
    node.process([])                                     # hand lost: one stop ...
    node.process([])                                     # ... then idle (the mux falls back)
    assert len(tw.messages) == n + 1 and tw.messages[-1].linear.x == 0.0
    assert pub(node, '~/detected_gesture').messages[-1].data == 'NONE'


def test_discrete(make):
    node, _ = make(mode='discrete')
    tw = pub(node, 'cmd_vel/gesture')
    node.process([hand(('index',))])
    assert tw.messages[-1].linear.x == pytest.approx(0.5)
    node.process([hand(('thumb',))])
    assert tw.messages[-1].angular.z == pytest.approx(1.0)


def test_joy_buttons_including_swipe(make):
    node, _ = make(mode='joy')
    joy = pub(node, '~/joy')
    node.process([hand(())])
    assert list(joy.messages[-1].buttons) == [1, 0, 0, 0, 0, 0]
    for x in (0.1, 0.3, 0.5, 0.7, 0.9):                  # fast move to the right
        node.process([hand(('index', 'middle'), at=(x, 0.5))])
    assert list(joy.messages[-1].buttons) == [0, 0, 0, 0, 0, 1]   # used to raise IndexError
    assert not pub(node, 'cmd_vel/gesture').messages


def test_bad_mode_refused(make):
    with pytest.raises(ValueError, match='mode'):
        make(mode='wave')


def test_missing_model_explains_download(ros, tmp_path):
    ros.OVERRIDES['model_path'] = str(tmp_path / 'none.task')
    with pytest.raises(FileNotFoundError, match='curl'):
        g.GestureControlNode()


def test_image_decoding_bgr_rgb_and_padding(make):
    node, det = make()
    px = np.array([[[10, 20, 30], [40, 50, 60]]], dtype=np.uint8)   # 1x2, row padded to 8 bytes
    data = px.tobytes() + b'\0\0'
    node.img_callback(P(encoding='bgr8', height=1, width=2, step=8, data=data))
    assert det.frames[-1].tolist() == [[[30, 20, 10], [60, 50, 40]]]
    node.img_callback(P(encoding='rgb8', height=1, width=2, step=8, data=data))
    assert det.frames[-1].tolist() == px.tolist()
    n = len(det.frames)
    node.img_callback(P(encoding='mono8', height=1, width=2, step=2, data=b'\0\0'))
    assert len(det.frames) == n                          # refused, logged, no crash
    node.destroy_node()
    assert det.closed


MODEL = os.environ.get('HAND_LANDMARKER_MODEL', g.DEFAULT_MODEL)


@pytest.mark.skipif(not os.path.isfile(MODEL), reason='hand_landmarker.task not available')
def test_tasks_api_detector_runs():
    pytest.importorskip('mediapipe')
    det = g.HandDetector(MODEL)
    try:
        blank = np.zeros((240, 320, 3), dtype=np.uint8)
        assert det.detect(blank) == [] and det.detect(blank) == []   # increasing timestamps
    finally:
        det.close()
