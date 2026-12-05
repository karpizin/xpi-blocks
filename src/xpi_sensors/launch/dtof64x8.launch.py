"""DFRobot SEN0682 64x8 dToF LiDAR: ros2 launch xpi_sensors dtof64x8.launch.py -> /dtof64x8/points, /dtof64x8/scan"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'serial_port': '/dev/ttyAMA0',   # USB-C on the module: /dev/ttyACM0 or /dev/ttyUSB0
    'rate': '10.0',
    'axes': 'z,-x,-y',
    'scan_min_z': '-0.05',
    'scan_max_z': '0.3',
    'frame_id': 'dtof_link',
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
        Node(**RESPAWN, package='xpi_sensors', executable='dtof64x8_node', name='dtof64x8', output='screen',
             parameters=[{k: LaunchConfiguration(k) for k in ARGS}]),
    ])
