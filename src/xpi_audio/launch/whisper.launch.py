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
        DeclareLaunchArgument('model', default_value='base'),
        DeclareLaunchArgument('threshold', default_value='0.01'),

        Node(**RESPAWN,
            package='xpi_audio',
            executable='whisper_stt_node',
            name='whisper_stt',
            parameters=[{
                'model_size': LaunchConfiguration('model'),
                'energy_threshold': LaunchConfiguration('threshold'),
            }],
            output='screen'
        )
    ])
