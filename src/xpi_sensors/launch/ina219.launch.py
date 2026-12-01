from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'polling_rate': '10.0',
    'shunt_ohms': '0.1',
    'max_amps': '3.2',
    'chemistry': 'lipo',        # lipo, lifepo4, nimh, lead_acid
    'cell_count': '0',          # 0 = from the voltage at start
    'capacity_ah': '0.0',       # 0 = state of charge from the voltage only
    'mock_hardware': 'false',
}


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        Node(
            package='xpi_sensors',
            executable='ina219_node',
            name='ina219',
            output='screen',
            parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
        ),
    ])
