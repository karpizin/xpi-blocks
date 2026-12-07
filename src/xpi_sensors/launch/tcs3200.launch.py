"""TCS3200 / GY-31 colour sensor. The node is C++ (xpi_realtime tcs3200_node): each filter's
frequency comes from kernel edge timestamps instead of a pulse count in Python callbacks."""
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
        DeclareLaunchArgument('s0_pin', default_value='23'),
        DeclareLaunchArgument('s1_pin', default_value='24'),
        DeclareLaunchArgument('s2_pin', default_value='25'),
        DeclareLaunchArgument('s3_pin', default_value='8'),
        DeclareLaunchArgument('out_pin', default_value='7'),
        DeclareLaunchArgument('led_pin', default_value='12'),
        DeclareLaunchArgument('frequency_scaling', default_value='2', description='Output divider in %: 2, 20 or 100'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),

        Node(**RESPAWN,
            package='xpi_realtime',
            executable='tcs3200_node',
            name='tcs3200',
            parameters=[{
                'frequency_scaling': LaunchConfiguration('frequency_scaling'),
                's0_pin': LaunchConfiguration('s0_pin'),
                's1_pin': LaunchConfiguration('s1_pin'),
                's2_pin': LaunchConfiguration('s2_pin'),
                's3_pin': LaunchConfiguration('s3_pin'),
                'out_pin': LaunchConfiguration('out_pin'),
                'led_pin': LaunchConfiguration('led_pin'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
