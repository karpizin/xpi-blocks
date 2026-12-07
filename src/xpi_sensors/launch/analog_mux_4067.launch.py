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
        DeclareLaunchArgument('s0_pin', default_value='17'),
        DeclareLaunchArgument('s1_pin', default_value='27'),
        DeclareLaunchArgument('s2_pin', default_value='22'),
        DeclareLaunchArgument('s3_pin', default_value='10'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),

        Node(**RESPAWN,
            package='xpi_sensors',
            executable='analog_mux_4067_node',
            name='analog_mux',
            parameters=[{
                's0_pin': LaunchConfiguration('s0_pin'),
                's1_pin': LaunchConfiguration('s1_pin'),
                's2_pin': LaunchConfiguration('s2_pin'),
                's3_pin': LaunchConfiguration('s3_pin'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
