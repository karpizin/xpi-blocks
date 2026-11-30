"""STCC4 CO2 sensor: ros2 launch xpi_sensors stcc4.launch.py -> /stcc4/co2, /stcc4/temperature, /stcc4/humidity"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('i2c_address', default_value='100', description='0x64 = 100, 0x65 = 101'),
        DeclareLaunchArgument('ambient_pressure', default_value='101300.0', description='Pa'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(package='xpi_sensors', executable='stcc4_node', name='stcc4', output='screen',
             parameters=[{
                          'i2c_bus': LaunchConfiguration('i2c_bus'),
                          'i2c_address': LaunchConfiguration('i2c_address'),
                          'ambient_pressure': LaunchConfiguration('ambient_pressure'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
