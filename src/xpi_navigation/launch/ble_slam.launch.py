from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    pkg_share = get_package_share_directory('xpi_navigation')
    # Default config path (users should override or place file here)
    default_map = os.path.join(pkg_share, 'config', 'known_beacons.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        # --- Ranging Node ---
        Node(**RESPAWN,
            package='xpi_navigation',
            executable='ble_ranging_node',
            name='ble_ranging_node',
            parameters=[{
                'name_prefix': 'ROBOT_BEACON'
            }]
        ),
        
        # --- SLAM / Localization Node ---
        DeclareLaunchArgument(
            'mode',
            default_value='LOCALIZATION',
            description='Operation mode: LOCALIZATION or MAPPING'
        ),
        DeclareLaunchArgument(
            'beacons_file',
            default_value=default_map,
            description='YAML with known beacon coordinates (MAPPING: kept fixed; "" for none)'
        ),
        DeclareLaunchArgument(
            'save_beacons_file',
            default_value='',
            description='MAPPING: write the estimated beacon map here on shutdown'
        ),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        
        Node(**RESPAWN,
            package='xpi_navigation',
            executable='ble_slam_node',
            name='ble_slam_node',
            parameters=[{
                'mode': LaunchConfiguration('mode'),
                'beacons_file': LaunchConfiguration('beacons_file'),
                'save_beacons_file': LaunchConfiguration('save_beacons_file'),
                'odom_topic': LaunchConfiguration('odom_topic'),
            }]
        )
    ])