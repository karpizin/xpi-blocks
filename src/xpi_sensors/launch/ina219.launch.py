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

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='ina219_node',
            name='ina219',
            output='screen',
            parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
        ),
    ])
