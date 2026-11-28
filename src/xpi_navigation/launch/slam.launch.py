from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    package_dir = Path(__file__).resolve().parents[1]
    config_file = package_dir / 'config' / 'mapper_params_online_async.yaml'
    
    return LaunchDescription([
        # 1. LiDAR Driver (LD19, C++): fixed scan size, as SLAM Toolbox requires
        Node(
            package='xpi_realtime',
            executable='ld19_node',
            name='ld19_node',
            parameters=[{'port': '/dev/ttyUSB0', 'num_bins': 450}],
            remappings=[('~/scan', '/scan')]
        ),

        # 2. Static Transform: base_footprint -> base_link -> lidar_link
        # For mapping we need a hierarchy. 
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link']
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0.1', '0', '0', '0', 'base_link', 'lidar_link']
        ),

        # 3. Slam Toolbox
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[str(config_file)]
        ),
        
        # 4. Rviz2 (Optional, for desktop)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        )
    ])
