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
        Node(**RESPAWN,
            package='xpi_inputs',
            executable='mouse_node',
            name='mouse_driver',
            output='screen',
            parameters=[{
                'device_name': 'Mouse', # Or 'Touchpad'
                'mode': 'velocity',     # 'velocity' or 'position'
                'sensitivity': 0.005,
                'decay': 0.2
            }]
        )
    ])
