"""VL53L5CX / VL53L8CX multizone ToF: /vl53lxcx/points, /vl53lxcx/depth, /vl53lxcx/nearest."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        DeclareLaunchArgument('model', default_value='auto', description='auto, VL53L5CX or VL53L8CX'),
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('lpn_pin', default_value='-1', description='BCM GPIO wired to LPn, -1 = none'),
        DeclareLaunchArgument('resolution', default_value='8', description='4 (4x4) or 8 (8x8)'),
        DeclareLaunchArgument('ranging_frequency', default_value='15', description='Hz: 8x8 up to 15, 4x4 up to 60'),
        DeclareLaunchArgument('frame_id', default_value='tof_link'),
    ]
    names = ['mock_hardware', 'model', 'i2c_bus', 'lpn_pin', 'resolution', 'ranging_frequency', 'frame_id']
    return LaunchDescription(args + [
        Node(
            package='xpi_sensors',
            executable='vl53lxcx_node',
            name='vl53lxcx',
            parameters=[{name: LaunchConfiguration(name) for name in names}],
            output='screen',
        )
    ])
