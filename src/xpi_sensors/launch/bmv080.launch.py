"""BMV080 PM sensor (DFRobot Gravity SEN0662): ros2 launch xpi_sensors bmv080.launch.py -> /bmv080/pm2_5"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('interface', default_value='i2c', description='i2c or uart'),
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('i2c_address', default_value='87', description='0x57 = 87'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('mode', default_value='continuous', description='continuous or duty_cycle'),
        DeclareLaunchArgument('algorithm', default_value='balanced', description='fast, balanced or high_precision'),
        DeclareLaunchArgument('integration_time', default_value='10.0', description='s'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(package='xpi_sensors', executable='bmv080_node', name='bmv080', output='screen',
             parameters=[{
                          'interface': LaunchConfiguration('interface'),
                          'i2c_bus': LaunchConfiguration('i2c_bus'),
                          'i2c_address': LaunchConfiguration('i2c_address'),
                          'serial_port': LaunchConfiguration('serial_port'),
                          'mode': LaunchConfiguration('mode'),
                          'algorithm': LaunchConfiguration('algorithm'),
                          'integration_time': LaunchConfiguration('integration_time'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
