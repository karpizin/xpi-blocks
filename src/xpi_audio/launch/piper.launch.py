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
        DeclareLaunchArgument('model', default_value='/usr/share/piper/voices/en_US-amy-low.onnx'),
        DeclareLaunchArgument('speed', default_value='1.0'),

        Node(**RESPAWN,
            package='xpi_audio',
            executable='piper_tts_node',
            name='piper_tts',
            parameters=[{
                'model_path': LaunchConfiguration('model'),
                'speed': LaunchConfiguration('speed'),
            }],
            output='screen'
        )
    ])
