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
        DeclareLaunchArgument('frequency', default_value='433.0'),
        DeclareLaunchArgument('spreading_factor', default_value='7'),
        DeclareLaunchArgument('bandwidth', default_value='125000'),
        DeclareLaunchArgument('tx_power', default_value='17'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),

        Node(**RESPAWN,
            package='xpi_comms',
            executable='lora_raw_node',
            name='lora_raw',
            parameters=[{
                'frequency': LaunchConfiguration('frequency'),
                'spreading_factor': LaunchConfiguration('spreading_factor'),
                'bandwidth': LaunchConfiguration('bandwidth'),
                'tx_power': LaunchConfiguration('tx_power'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
