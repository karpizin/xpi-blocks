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
            'serial_port',
            default_value='/dev/ttyUSB2',
            description='AT command port of the modem'
        ),
        DeclareLaunchArgument(
            'enable_gps',
            default_value='true',
            description='Whether to enable and publish GNSS data'
        ),
        
        Node(**RESPAWN,
            package='xpi_comms',
            executable='lte_modem_node',
            name='lte_management',
            parameters=[{
                'serial_port': LaunchConfiguration('serial_port'),
                'enable_gps': LaunchConfiguration('enable_gps')
            }],
            output='screen'
        )
    ])
