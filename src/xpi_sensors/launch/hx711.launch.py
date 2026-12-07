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
        DeclareLaunchArgument('data_pin', default_value='5'),
        DeclareLaunchArgument('clock_pin', default_value='6'),
        DeclareLaunchArgument('reference_unit', default_value='1.0'),
        DeclareLaunchArgument('gain', default_value='128', description='128 or 64 (channel A), 32 (channel B)'),
        DeclareLaunchArgument('calibration_weight', default_value='0.0',
                              description='known weight for ~/calibrate, e.g. 500.0 (grams)'),
        DeclareLaunchArgument('tare_on_start', default_value='true'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),

        Node(**RESPAWN,
            package='xpi_realtime',   # C++: the clock timing is critical (see blocks/sensors/weight/hx711)
            executable='hx711_node',
            name='hx711',
            parameters=[{
                'data_pin': LaunchConfiguration('data_pin'),
                'clock_pin': LaunchConfiguration('clock_pin'),
                'reference_unit': LaunchConfiguration('reference_unit'),
                'gain': LaunchConfiguration('gain'),
                'calibration_weight': LaunchConfiguration('calibration_weight'),
                'tare_on_start': LaunchConfiguration('tare_on_start'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
