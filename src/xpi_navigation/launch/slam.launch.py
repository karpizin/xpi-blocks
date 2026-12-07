from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    package_dir = Path(__file__).resolve().parents[1]
    config_file = package_dir / 'config' / 'mapper_params_online_async.yaml'
    
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        # 1. LiDAR Driver (LD19, C++): fixed scan size, as SLAM Toolbox requires
        Node(**RESPAWN,
            package='xpi_realtime',
            executable='ld19_node',
            name='ld19_node',
            parameters=[{'port': '/dev/ttyUSB0', 'num_bins': 450}],
            remappings=[('~/scan', '/scan')]
        ),

        # 2. Static Transform: base_footprint -> base_link -> lidar_link
        # For mapping we need a hierarchy. 
        Node(**RESPAWN,
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link']
        ),
        Node(**RESPAWN,
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0.1', '0', '0', '0', 'base_link', 'lidar_link']
        ),

        # 3. Slam Toolbox
        Node(**RESPAWN,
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
