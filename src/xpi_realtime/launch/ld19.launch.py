from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='Serial port of the LD19 (TX of the lidar)'),
        DeclareLaunchArgument('frame_id', default_value='lidar_link'),
        DeclareLaunchArgument('mock_hardware', default_value='false',
                              description='Simulated 4 x 4 m room instead of the lidar'),
        Node(
            package='xpi_realtime',
            executable='ld19_node',
            name='ld19_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baudrate': 230400,
                'frame_id': LaunchConfiguration('frame_id'),
                'num_bins': 450,             # fixed scan size (SLAM Toolbox needs one)
                'range_min': 0.02,
                'range_max': 12.0,
                'counterclockwise': True,    # ROS convention (REP 103)
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
        ),
    ])
