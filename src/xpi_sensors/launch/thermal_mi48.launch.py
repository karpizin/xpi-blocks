"""Waveshare 80x62 thermal camera (MI48): ros2 launch xpi_sensors thermal_mi48.launch.py -> /thermal_mi48/image"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('spi_device', default_value='1', description='HAT: CE1'),
        DeclareLaunchArgument('cs_gpio', default_value='-1', description='Pi 5 with spi0-0cs: 7'),
        DeclareLaunchArgument('fps', default_value='12.5', description='up to 25'),
        DeclareLaunchArgument('emissivity', default_value='0.95'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(package='xpi_sensors', executable='thermal_mi48_node', name='thermal_mi48', output='screen',
             parameters=[{
                          'i2c_bus': LaunchConfiguration('i2c_bus'),
                          'spi_device': LaunchConfiguration('spi_device'),
                          'cs_gpio': LaunchConfiguration('cs_gpio'),
                          'fps': LaunchConfiguration('fps'),
                          'emissivity': LaunchConfiguration('emissivity'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
