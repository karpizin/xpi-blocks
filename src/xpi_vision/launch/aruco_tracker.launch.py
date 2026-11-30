from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. ArUco Tracker
        Node(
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
