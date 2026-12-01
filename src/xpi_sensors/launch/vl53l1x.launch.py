from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'i2c_bus': '1',
    'publish_rate': '10.0',
    'distance_mode': 'long',     # short (1.3 m), medium (3 m), long (4 m)
    'timing_budget_ms': '50',
    'roi_width': '16',           # SPADs, 4..16
    'roi_height': '16',
    'mock_hardware': 'false',
}


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        Node(
            package='xpi_sensors',
            executable='vl53l1x_node',
            name='vl53l1x',
            output='screen',
            parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
        ),
    ])
