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
        DeclareLaunchArgument(
            'polling_rate',
            default_value='5.0',
            description='Scanning frequency in Hz'
        ),
        
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='nfc_reader_node',
            name='nfc_scanner',
            parameters=[{
                'polling_rate': LaunchConfiguration('polling_rate')
            }],
            output='screen'
        )
    ])
