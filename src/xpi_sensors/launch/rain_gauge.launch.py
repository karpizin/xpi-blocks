from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('gpio_pin', default_value='22'),
        DeclareLaunchArgument('mm_per_pulse', default_value='0.2794'),
        DeclareLaunchArgument('use_mock', default_value='false'),

        Node(**RESPAWN,
            package='xpi_sensors',
            executable='rain_gauge_node',
            name='rain_gauge',
            parameters=[{
                'gpio_pin': LaunchConfiguration('gpio_pin'),
                'mm_per_pulse': LaunchConfiguration('mm_per_pulse'),
                'use_mock': LaunchConfiguration('use_mock'),
            }],
            output='screen'
        )
    ])
