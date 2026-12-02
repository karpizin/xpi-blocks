"""MLX90640 32x24 thermal camera: ros2 launch xpi_sensors thermal_mlx90640.launch.py -> /thermal_mlx90640/image"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'i2c_bus': '1',
    'refresh_rate': '4.0',        # Hz subpages: 0.5, 1, 2, 4, 8, 16, 32, 64
    'emissivity': '0.95',
    'flip_horizontal': 'false',
    'flip_vertical': 'false',
    'mock_hardware': 'false',
}


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        Node(package='xpi_sensors', executable='thermal_mlx90640_node', name='thermal_mlx90640',
             output='screen', parameters=[{k: LaunchConfiguration(k) for k in ARGS}]),
    ])
