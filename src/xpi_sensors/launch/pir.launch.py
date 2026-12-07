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
        DeclareLaunchArgument('gpio_pin', default_value='26'),
        DeclareLaunchArgument('publish_rate', default_value='10.0'),
        DeclareLaunchArgument('hold_time', default_value='30.0'),
        DeclareLaunchArgument('trigger_count', default_value='1'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),

        Node(**RESPAWN,
            package='xpi_sensors',
            executable='pir_node',
            name='pir',
            parameters=[{
                'gpio_pin': LaunchConfiguration('gpio_pin'),
                'publish_rate': LaunchConfiguration('publish_rate'),
                'hold_time': LaunchConfiguration('hold_time'),
                'trigger_count': LaunchConfiguration('trigger_count'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
