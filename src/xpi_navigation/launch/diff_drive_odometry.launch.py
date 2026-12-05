"""Wheel odometry from two encoders on the Pi's GPIO -> /odom and TF.

One C++ node (xpi_realtime wheel_odometry_node) reads both encoders from kernel edge events and
publishes the odometry; the wheel speeds come from the edge timestamps. (Two rotary_encoder_nodes
and the Python diff_drive_odometry_node did the same through ~/ticks topics, whose timing was
not in step with the odometry timer: the speed in /odom jumped.)

    ros2 launch xpi_navigation diff_drive_odometry.launch.py ticks_per_revolution:=1440 \\
        wheel_radius:=0.033 wheel_separation:=0.15

Counts from a microcontroller (xpi_mcu ~/ticks topics): use diff_drive_odometry_node directly,
as rover_mcu.launch.py does.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    arg = LaunchConfiguration
    names = ('left_pin_a', 'left_pin_b', 'right_pin_a', 'right_pin_b', 'ticks_per_revolution',
             'wheel_radius', 'wheel_separation', 'invert_left', 'invert_right', 'mock_hardware')
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('left_pin_a', default_value='17'),
        DeclareLaunchArgument('left_pin_b', default_value='27'),
        DeclareLaunchArgument('right_pin_a', default_value='22'),
        DeclareLaunchArgument('right_pin_b', default_value='23'),
        DeclareLaunchArgument('ticks_per_revolution', default_value='1440.0',
                              description='encoder counts per wheel turn (X4, gearbox included)'),
        DeclareLaunchArgument('wheel_radius', default_value='0.033', description='m'),
        DeclareLaunchArgument('wheel_separation', default_value='0.15', description='m'),
        DeclareLaunchArgument('invert_left', default_value='false'),
        DeclareLaunchArgument('invert_right', default_value='false'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(**RESPAWN, package='xpi_realtime', executable='wheel_odometry_node', name='diff_drive_odometry',
             output='screen', parameters=[{n: arg(n) for n in names}]),
    ])
