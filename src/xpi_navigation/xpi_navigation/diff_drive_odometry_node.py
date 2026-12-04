"""Wheel odometry of a differential drive from two quadrature encoders.

Subscribes to the cumulative counts of the left and right wheel encoders (std_msgs/Int32,
``rotary_encoder_node`` ``~/ticks``) and publishes nav_msgs/Odometry on ``odom`` plus, by
default, the TF ``odom`` -> ``base_link``. Pose and twist come from the counts alone:
wheel slip is not seen, so the error grows with distance (fuse with an IMU for long runs).

For counts from topics (a microcontroller). Encoders on the Pi's GPIO: xpi_realtime
wheel_odometry_node reads them directly and takes the speeds from edge timestamps
(diff_drive_odometry.launch.py).
"""
import math

from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Int32
from xpi_commons.run import run_node

INT32_SPAN = 1 << 32


def tick_delta(new, old):
    """Signed difference of two Int32 counts across a wrap-around."""
    return ((new - old + (1 << 31)) % INT32_SPAN) - (1 << 31)


def integrate(x, y, theta, d_left, d_right, wheel_separation):
    """Pose after the wheels moved d_left / d_right metres (exact arc for a constant turn)."""
    d = (d_left + d_right) / 2.0
    d_theta = (d_right - d_left) / wheel_separation
    if abs(d_theta) < 1e-9:
        return x + d * math.cos(theta), y + d * math.sin(theta), theta
    r = d / d_theta
    new_theta = theta + d_theta
    x += r * (math.sin(new_theta) - math.sin(theta))
    y -= r * (math.cos(new_theta) - math.cos(theta))
    return x, y, math.atan2(math.sin(new_theta), math.cos(new_theta))


def yaw_quaternion(theta):
    return Quaternion(x=0.0, y=0.0, z=math.sin(theta / 2.0), w=math.cos(theta / 2.0))


class DiffDriveOdometryNode(Node):
    def __init__(self):
        super().__init__('diff_drive_odometry')

        self.declare_parameter('left_ticks_topic', '/left_encoder/ticks')
        self.declare_parameter('right_ticks_topic', '/right_encoder/ticks')
        self.declare_parameter('ticks_per_revolution', 1440.0)  # counts per wheel turn (gearbox and X4 included)
        self.declare_parameter('wheel_radius', 0.033)           # m
        self.declare_parameter('wheel_separation', 0.15)        # m, as diff_drive_node
        self.declare_parameter('invert_left', False)            # encoder counts down going forward
        self.declare_parameter('invert_right', False)
        self.declare_parameter('publish_rate', 20.0)            # Hz
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)

        tpr = float(self.get_parameter('ticks_per_revolution').value)
        radius = float(self.get_parameter('wheel_radius').value)
        self.separation = float(self.get_parameter('wheel_separation').value)
        rate = float(self.get_parameter('publish_rate').value)
        if tpr <= 0 or radius <= 0 or self.separation <= 0 or rate <= 0:
            raise ValueError('ticks_per_revolution, wheel_radius, wheel_separation and '
                             'publish_rate must be positive')
        self.m_per_tick = 2.0 * math.pi * radius / tpr
        self.signs = (-1 if self.get_parameter('invert_left').value else 1,
                      -1 if self.get_parameter('invert_right').value else 1)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.ticks = [None, None]      # latest counts
        self.used = [None, None]       # counts already integrated
        self.x = self.y = self.theta = 0.0
        self.last_time = None

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = None
        if self.get_parameter('publish_tf').value:
            try:
                from tf2_ros import TransformBroadcaster
                self.tf = TransformBroadcaster(self)
            except ImportError:
                self.get_logger().warning('tf2_ros not available: publishing odom without TF')
        self.create_subscription(Int32, self.get_parameter('left_ticks_topic').value,
                                 lambda m: self._on_ticks(0, m), 10)
        self.create_subscription(Int32, self.get_parameter('right_ticks_topic').value,
                                 lambda m: self._on_ticks(1, m), 10)
        self.create_timer(1.0 / rate, self.update)

    def _on_ticks(self, side, msg):
        self.ticks[side] = int(msg.data)

    def update(self):
        if None in self.ticks:
            return                      # both encoders must report before anything is published
        now = self.get_clock().now()
        if self.used[0] is None:
            self.used = list(self.ticks)
            self.last_time = now
            return
        d_left, d_right = (self.signs[i] * tick_delta(self.ticks[i], self.used[i]) * self.m_per_tick
                           for i in (0, 1))
        self.used = list(self.ticks)
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        self.x, self.y, self.theta = integrate(self.x, self.y, self.theta, d_left, d_right, self.separation)

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.x, self.y
        msg.pose.pose.orientation = yaw_quaternion(self.theta)
        if dt > 0:
            msg.twist.twist.linear.x = (d_left + d_right) / 2.0 / dt
            msg.twist.twist.angular.z = (d_right - d_left) / self.separation / dt
        # Planar robot: z, roll and pitch are fixed (tiny variance), x/y/yaw drift (larger)
        for i, v in enumerate((0.01, 0.01, 1e-6, 1e-6, 1e-6, 0.03)):
            msg.pose.covariance[i * 7] = v
            msg.twist.covariance[i * 7] = v
        self.odom_pub.publish(msg)

        if self.tf is not None:
            t = TransformStamped()
            t.header = msg.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation = msg.pose.pose.orientation
            self.tf.sendTransform(t)


def main(args=None):
    return run_node(DiffDriveOdometryNode, args)


if __name__ == '__main__':
    main()
