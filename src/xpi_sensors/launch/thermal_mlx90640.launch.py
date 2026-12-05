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

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        Node(**RESPAWN, package='xpi_sensors', executable='thermal_mlx90640_node', name='thermal_mlx90640',
             output='screen', parameters=[{k: LaunchConfiguration(k) for k in ARGS}]),
    ])
