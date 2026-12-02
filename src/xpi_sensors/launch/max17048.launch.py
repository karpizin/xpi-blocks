from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'i2c_bus': '1',
    'polling_rate': '1.0',
    'low_soc_alert': '10',          # %, 1..32
    'voltage_alert_min': '0.0',     # V, 0 = off
    'mock_hardware': 'false',
}


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        Node(
            package='xpi_sensors',
            executable='max17048_node',
            name='max17048',            # topics /max17048/..., as the README says
            output='screen',
            parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
        ),
    ])
