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
        DeclareLaunchArgument(
            'input_voltage_topic',
            default_value='/ads1115_adc/voltage_ch0',
            description='Topic where voltage from ADC is published'
        ),
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='wind_vane_node',
            name='wind_vane',
            parameters=[{
                'input_voltage_topic': LaunchConfiguration('input_voltage_topic'),
            }],
            output='screen'
        )
    ])
