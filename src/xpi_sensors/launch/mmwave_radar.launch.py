"""Hi-Link mmWave radar: ros2 launch xpi_sensors mmwave_radar.launch.py -> /mmwave_radar/targets,
/mmwave_radar/stop (feed it to cmd_vel_mux_node's safety_inputs)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='ld2450', description='ld2450 or ld6004'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('stop_distance', default_value='0.6', description='m, 0 = never stop'),
        DeclareLaunchArgument('stop_angle', default_value='60.0', description='deg either side'),
        DeclareLaunchArgument('mounting', default_value='side', description='LD6004: side or top'),
        DeclareLaunchArgument('frame_id', default_value='radar_link'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(package='xpi_sensors', executable='mmwave_radar_node', name='mmwave_radar',
             output='screen',
             parameters=[{
                 'model': LaunchConfiguration('model'),
                 'serial_port': LaunchConfiguration('serial_port'),
                 'stop_distance': LaunchConfiguration('stop_distance'),
                 'stop_angle': LaunchConfiguration('stop_angle'),
                 'mounting': LaunchConfiguration('mounting'),
                 'frame_id': LaunchConfiguration('frame_id'),
                 'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
