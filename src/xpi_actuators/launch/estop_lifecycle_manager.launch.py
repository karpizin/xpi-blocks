"""E-stop lifecycle manager: deactivates the listed driver nodes while the e-stop holds.

    ros2 launch xpi_actuators estop_lifecycle_manager.launch.py \\
        managed_nodes:="['/tb6612_driver_node', '/pca9685_node']"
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
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('managed_nodes', default_value="['/tb6612_driver_node']",
                              description='lifecycle driver nodes to deactivate during an e-stop'),
        DeclareLaunchArgument('heartbeat_timeout', default_value='1.0',
                              description='s without mux output before the drivers are deactivated; 0 = off'),
        DeclareLaunchArgument('reactivate_on_release', default_value='true',
                              description='activate the drivers again when the e-stop is released'),
        Node(**RESPAWN, package='xpi_actuators', executable='estop_lifecycle_manager_node',
             name='estop_lifecycle_manager', output='screen',
             parameters=[{'managed_nodes': arg('managed_nodes'),
                          'heartbeat_timeout': arg('heartbeat_timeout'),
                          'reactivate_on_release': arg('reactivate_on_release')}]),
    ])
