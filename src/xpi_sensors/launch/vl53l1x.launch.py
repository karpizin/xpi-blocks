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
            executable='vl53l1x_node',
            name='vl53l1x',
            output='screen',
            parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
        ),
    ])
