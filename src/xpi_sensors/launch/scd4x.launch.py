from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('i2c_address', default_value='0x62'),
        DeclareLaunchArgument('publish_rate', default_value='0.2'), # Every 5 seconds
        DeclareLaunchArgument('measurement_mode', default_value='periodic'),  # periodic, low_power, single_shot
        DeclareLaunchArgument('automatic_self_calibration', default_value='true'),
        DeclareLaunchArgument('altitude', default_value='0.0'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),

        Node(**RESPAWN,
            package='xpi_sensors',
            executable='scd4x_node',
            name='scd4x',
            parameters=[{
                'i2c_bus': LaunchConfiguration('i2c_bus'),
                'i2c_address': LaunchConfiguration('i2c_address'),
                'publish_rate': LaunchConfiguration('publish_rate'),
                'measurement_mode': LaunchConfiguration('measurement_mode'),
                'automatic_self_calibration': LaunchConfiguration('automatic_self_calibration'),
                'altitude': LaunchConfiguration('altitude'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
