from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mock_hardware', default_value='true',
                              description='Simulated anchors; false = DWM1001 tag on port'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        # 1. Ranging Node (Hardware Interface)
        Node(
            package='xpi_navigation',
            executable='uwb_ranging_node',
            name='uwb_ranging',
            parameters=[{
                'mock_hardware': LaunchConfiguration('mock_hardware'),
                'port': LaunchConfiguration('port'),
            }]
        ),
        
        # 2. SLAM Node (Math Engine)
        Node(
            package='xpi_navigation',
            executable='beacon_slam_node',
            name='beacon_slam',
            output='screen',
            remappings=[('~/raw_ranges', '/uwb_ranging/raw_ranges')]
        )
    ])
