from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'port': '/dev/ttyS0',
    'baudrate': '9600',
    'frame_id': 'gps_link',
    'max_hdop': '5.0',
    'mock_hardware': 'false',
}


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        Node(
            package='xpi_sensors',
            executable='gps_node',
            name='gps',
            output='screen',
            parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
        ),
    ])
