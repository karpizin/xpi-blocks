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
        # 1. ArUco Tracker
        Node(**RESPAWN,
            package='xpi_vision',
            executable='aruco_tracker_node',
            name='aruco_tracker',
            output='screen',
            parameters=[{
                'marker_size': 0.1,
                'dictionary_name': 'DICT_4X4_50'
                # image_topic / camera_info_topic default to camera.launch.py's
                # /camera/image_raw and /camera/camera_info
            }],
        )
    ])
