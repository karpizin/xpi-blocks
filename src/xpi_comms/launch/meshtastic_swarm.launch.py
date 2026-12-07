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
        # 1. Meshtastic Bridge Node
        Node(**RESPAWN,
            package='xpi_comms',
            executable='meshtastic_bridge',
            name='meshtastic_bridge',
            parameters=[{
                'interface': 'serial',
                'address': '/dev/ttyUSB0', # Change to your port
                'node_name': 'drone_01'
            }],
            output='screen'
        ),

        # 2. Swarm Controller Node
        Node(**RESPAWN,
            package='xpi_comms',
            executable='swarm_controller_node',
            name='swarm_controller',
            parameters=[{
                'safe_distance': 10.0 # meters
            }],
            output='screen'
        )
    ])
