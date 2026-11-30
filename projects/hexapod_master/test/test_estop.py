"""Hexapod emergency stop: the gait freezes and lowers the feet, the body holds its pose."""
import time

import pytest
import rclpy
from geometry_msgs.msg import Point, Pose, Twist
from std_msgs.msg import Bool

DT = 0.02


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def gait():
    from hexapod_gait_node import HexapodGaitNode
    node = HexapodGaitNode()
    yield node
    node.destroy_node()


def step(node, n=1):
    """n gait updates of DT each; returns the largest per-axis change of any foot."""
    biggest = 0.0
    for _ in range(n):
        before = {k: list(v) for k, v in node.output.items()}
        node.last_time = time.time() - DT
        node.update_gait()
        biggest = max(biggest, max(abs(a - b) for k in before for a, b in zip(node.output[k], before[k])))
    return biggest


def forward(vx=0.1):
    msg = Twist()
    msg.linear.x = vx
    return msg


def walk(node, n, vx=0.1):
    for _ in range(n):
        node.cmd_callback(forward(vx))
        step(node)


def lifted(node):
    return max(abs(c) for off in node.output.values() for c in off)


def test_no_command_no_motion(gait):
    step(gait, 20)
    assert lifted(gait) == 0.0


def test_walks_on_commands(gait):
    walk(gait, 30)
    assert max(off[2] for off in gait.output.values()) > 0.005     # a leg in swing


def test_estop_lowers_feet_slowly(gait):
    walk(gait, 30)
    assert lifted(gait) > 0
    gait.estop._callback(Bool(data=True))
    max_step = gait.settle_speed * DT * 1.01
    for _ in range(100):
        gait.cmd_callback(forward())                                      # commands keep coming
        assert step(gait) <= max_step                                     # no jump
    assert lifted(gait) == pytest.approx(0.0, abs=1e-9)                   # all feet down, neutral


def test_release_resumes_without_jump(gait):
    walk(gait, 30)
    gait.estop._callback(Bool(data=True))
    step(gait, 100)
    gait.estop._callback(Bool(data=False))
    max_step = gait.settle_speed * DT * 1.01
    for _ in range(20):
        gait.cmd_callback(forward())
        assert step(gait) <= max_step or not gait.recovering
    walk(gait, 30)
    assert not gait.recovering and lifted(gait) > 0.005


def test_command_timeout_stops(gait):
    walk(gait, 30)
    gait.last_cmd_time = time.monotonic() - gait.cmd_timeout - 0.1      # commands stopped arriving
    step(gait, 100)
    assert lifted(gait) == pytest.approx(0.0, abs=1e-9)
    assert gait.current_vel == [0.0, 0.0]                                # a stale command is dropped


@pytest.fixture
def body():
    from hexapod_body_kinematics_node import HexapodBodyNode
    node = HexapodBodyNode()
    yield node
    node.destroy_node()


def _pose(z):
    p = Pose()
    p.position.z = z
    p.orientation.w = 1.0
    return p


def test_body_holds_pose_on_estop(body):
    body.pose_callback(_pose(0.02))
    body.pose_interp.update(0.1)                    # 5 mm of the way at 0.05 m/s
    moving_at = float(body.pose_interp.current[2])
    body.estop._callback(Bool(data=True))
    assert body.pose_interp.target[2] == pytest.approx(moving_at)   # stops where it is
    body.pose_callback(_pose(0.04))
    assert body.pose_interp.target[2] == pytest.approx(moving_at)   # new pose ignored
    joints = list(body.arm_joints)
    body.arm_callback(Point(x=0.1, y=0.0, z=0.05))
    assert body.arm_joints == joints
    body.estop._callback(Bool(data=False))
    body.pose_callback(_pose(0.04))
    assert body.pose_interp.target[2] == pytest.approx(0.04)


def test_idle_mux_zeros_lower_feet(gait):
    """cmd_vel_mux keeps publishing zero Twists when nobody drives: the robot stands down."""
    walk(gait, 30)
    gait.last_cmd_time = time.monotonic() - gait.cmd_timeout - 0.1
    for _ in range(100):
        gait.cmd_callback(Twist())
        step(gait)
    assert lifted(gait) == pytest.approx(0.0, abs=1e-9)


def test_short_pause_keeps_gait(gait):
    walk(gait, 30)
    gait.cmd_callback(Twist())
    step(gait)
    assert not gait.recovering                       # under cmd_timeout: just a pause
