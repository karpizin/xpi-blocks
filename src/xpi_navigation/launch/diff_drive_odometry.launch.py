"""Wheel odometry: two encoders (xpi_realtime) + diff_drive_odometry_node -> /odom and TF.

    ros2 launch xpi_navigation diff_drive_odometry.launch.py ticks_per_revolution:=1440 \\
        wheel_radius:=0.033 wheel_separation:=0.15
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg = LaunchConfiguration
    encoder = dict(package='xpi_realtime', executable='rotary_encoder_node', output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('left_pin_a', default_value='17'),
        DeclareLaunchArgument('left_pin_b', default_value='27'),
        DeclareLaunchArgument('right_pin_a', default_value='22'),
        DeclareLaunchArgument('right_pin_b', default_value='23'),
        DeclareLaunchArgument('ticks_per_revolution', default_value='1440.0',
                              description='encoder counts per wheel turn (X4, gearbox included)'),
        DeclareLaunchArgument('wheel_radius', default_value='0.033', description='m'),
        DeclareLaunchArgument('wheel_separation', default_value='0.15', description='m'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(name='left_encoder', parameters=[{'pin_a': arg('left_pin_a'), 'pin_b': arg('left_pin_b'),
                                               'mock_hardware': arg('mock_hardware')}], **encoder),
        Node(name='right_encoder', parameters=[{'pin_a': arg('right_pin_a'), 'pin_b': arg('right_pin_b'),
                                                'mock_hardware': arg('mock_hardware')}], **encoder),
        Node(package='xpi_navigation', executable='diff_drive_odometry_node', name='diff_drive_odometry',
             output='screen',
             parameters=[{'ticks_per_revolution': arg('ticks_per_revolution'),
                          'wheel_radius': arg('wheel_radius'),
                          'wheel_separation': arg('wheel_separation')}]),
    ])
