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
            'dev',
            default_value='/dev/input/js0',
            description='Joystick device file'
        ),
        DeclareLaunchArgument(
            'deadzone',
            default_value='0.05',
            description='Joystick deadzone'
        ),
        DeclareLaunchArgument(
            'autorepeat_rate',
            default_value='20.0',
            description='Joystick autorepeat rate'
        ),
        
        Node(**RESPAWN,
            package='joy_linux',
            executable='joy_node',
            name='joystick_driver',
            parameters=[{
                'dev': LaunchConfiguration('dev'),
                'deadzone': LaunchConfiguration('deadzone'),
                'autorepeat_rate': LaunchConfiguration('autorepeat_rate')
            }]
        )
    ])
