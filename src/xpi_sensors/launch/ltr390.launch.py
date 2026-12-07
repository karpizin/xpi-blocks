"""LTR-390 UV / light sensor: ros2 launch xpi_sensors ltr390.launch.py -> /ltr390/uv_index, /ltr390/illuminance"""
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
        DeclareLaunchArgument('publish_rate', default_value='4.0', description='Hz (each quantity at half with mode both)'),
        DeclareLaunchArgument('mode', default_value='both', description='both, uv or light'),
        DeclareLaunchArgument('gain', default_value='3', description='1, 3, 6, 9 or 18'),
        DeclareLaunchArgument('window_factor', default_value='1.0'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(**RESPAWN, package='xpi_sensors', executable='ltr390_node', name='ltr390', output='screen',
             parameters=[{'i2c_bus': LaunchConfiguration('i2c_bus'),
                          'publish_rate': LaunchConfiguration('publish_rate'),
                          'mode': LaunchConfiguration('mode'),
                          'gain': LaunchConfiguration('gain'),
                          'window_factor': LaunchConfiguration('window_factor'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
