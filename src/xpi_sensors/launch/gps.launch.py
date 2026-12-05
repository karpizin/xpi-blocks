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
            executable='gps_node',
            name='gps',
            output='screen',
            parameters=[{k: LaunchConfiguration(k) for k in ARGS}],
        ),
    ])
