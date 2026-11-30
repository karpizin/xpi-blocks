"""Wheel odometry from encoder counts."""
import math

import pytest
from std_msgs.msg import Int32


def test_tick_delta_wraps():
    from xpi_navigation.diff_drive_odometry_node import tick_delta
    assert tick_delta(10, 3) == 7
    assert tick_delta(-2**31 + 5, 2**31 - 5) == 10       # forward across the Int32 wrap
    assert tick_delta(2**31 - 5, -2**31 + 5) == -10


def test_integrate_straight_and_turn():
    from xpi_navigation.diff_drive_odometry_node import integrate
    assert integrate(0, 0, 0, 1.0, 1.0, 0.2) == pytest.approx((1.0, 0.0, 0.0))
    # spin in place: right +, left - -> +theta, no translation
    x, y, th = integrate(0, 0, 0, -0.1 * math.pi / 2, 0.1 * math.pi / 2, 0.2)
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-9) and th == pytest.approx(math.pi / 2)
    # quarter circle of radius 1 m to the left
    x, y, th = integrate(0, 0, 0, 0.9 * math.pi / 2, 1.1 * math.pi / 2, 0.2)
    assert (x, y, th) == pytest.approx((1.0, 1.0, math.pi / 2))


@pytest.fixture
def odom(ros):
    from xpi_navigation.diff_drive_odometry_node import DiffDriveOdometryNode
    ros.OVERRIDES.update(ticks_per_revolution=1000.0, wheel_radius=0.5 / math.pi,
                         wheel_separation=0.2, publish_tf=False)   # 1 mm per tick
    node = DiffDriveOdometryNode()
    subs = {s.topic: s for s in node.subscriptions_}
    return node, subs['/left_encoder/ticks'], subs['/right_encoder/ticks']


def test_publishes_after_both_encoders(odom):
    node, left, right = odom
    left.callback(Int32(data=0))
    node.update()
    assert not node.odom_pub.messages
    right.callback(Int32(data=0))
    node.update()                                     # first sample: baseline
    left.callback(Int32(data=500))
    right.callback(Int32(data=500))
    node.update()
    msg = node.odom_pub.messages[-1]
    assert node.odom_pub.topic == 'odom'
    assert msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
    assert msg.pose.pose.position.x == pytest.approx(0.5)
    assert msg.pose.pose.orientation.w == pytest.approx(1.0)


def test_invert_and_turn(odom):
    """Spin in place: the left wheel goes backwards, its encoder (inverted) still counts up."""
    node, left, right = odom
    node.signs = (-1, 1)
    for side in (left, right):
        side.callback(Int32(data=0))
    node.update()
    quarter = round(0.1 * math.pi / 2 * 1000)        # wheel travel for 90 deg, in 1 mm ticks
    left.callback(Int32(data=quarter))
    right.callback(Int32(data=quarter))
    node.update()
    assert node.theta == pytest.approx(math.pi / 2, abs=0.01)
    assert (node.x, node.y) == pytest.approx((0.0, 0.0), abs=1e-3)


def test_bad_geometry(ros):
    from xpi_navigation.diff_drive_odometry_node import DiffDriveOdometryNode
    ros.OVERRIDES.update(wheel_radius=0.0)
    with pytest.raises(ValueError):
        DiffDriveOdometryNode()
