"""STCC4 CO2 sensor: ros2 launch xpi_sensors stcc4.launch.py -> /stcc4/co2, /stcc4/temperature, /stcc4/humidity"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('i2c_address', default_value='100', description='0x64 = 100, 0x65 = 101'),
        DeclareLaunchArgument('ambient_pressure', default_value='101300.0', description='Pa'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(**RESPAWN, package='xpi_sensors', executable='stcc4_node', name='stcc4', output='screen',
             parameters=[{
                          'i2c_bus': LaunchConfiguration('i2c_bus'),
                          'i2c_address': LaunchConfiguration('i2c_address'),
                          'ambient_pressure': LaunchConfiguration('ambient_pressure'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
