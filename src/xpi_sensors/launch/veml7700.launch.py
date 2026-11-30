"""VEML7700 ambient light sensor: ros2 launch xpi_sensors veml7700.launch.py -> /veml7700/illuminance"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('publish_rate', default_value='1.0', description='Hz'),
        DeclareLaunchArgument('auto_range', default_value='true'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(package='xpi_sensors', executable='veml7700_node', name='veml7700', output='screen',
             parameters=[{'i2c_bus': LaunchConfiguration('i2c_bus'),
                          'publish_rate': LaunchConfiguration('publish_rate'),
                          'auto_range': LaunchConfiguration('auto_range'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
