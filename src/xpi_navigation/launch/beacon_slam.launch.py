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
        DeclareLaunchArgument('mock_hardware', default_value='true',
                              description='Simulated anchors; false = DWM1001 tag on port'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        # 1. Ranging Node (Hardware Interface)
        Node(**RESPAWN,
            package='xpi_navigation',
            executable='uwb_ranging_node',
            name='uwb_ranging',
            parameters=[{
                'mock_hardware': LaunchConfiguration('mock_hardware'),
                'port': LaunchConfiguration('port'),
            }]
        ),
        
        # 2. SLAM Node (Math Engine)
        Node(**RESPAWN,
            package='xpi_navigation',
            executable='beacon_slam_node',
            name='beacon_slam',
            output='screen',
            remappings=[('~/raw_ranges', '/uwb_ranging/raw_ranges')]
        )
    ])
