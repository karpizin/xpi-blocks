from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument(
            'gpio_pin',
            default_value='17',
            description='GPIO pin for PPM input (BCM numbering)'
        ),
        DeclareLaunchArgument(
            'publish_rate',
            default_value='50.0',
            description='Rate at which Joy messages are published (Hz)'
        ),
        DeclareLaunchArgument(
            'mock_hardware',
            default_value='false',
            description='Run in mock mode without real GPIO'
        ),
        DeclareLaunchArgument(
            'num_channels',
            default_value='8',
            description='Number of PPM channels to decode'
        ),
        DeclareLaunchArgument(
            'frame_timeout_us',
            default_value='3000',
            description='Microseconds; an interval between edges this long is the sync gap that starts a frame'
        ),
        DeclareLaunchArgument(
            'min_pulse_us',
            default_value='900',
            description='Microseconds, shortest valid channel interval (edge to edge)'
        ),
        DeclareLaunchArgument(
            'max_pulse_us',
            default_value='2100',
            description='Microseconds, longest valid channel interval (edge to edge)'
        ),
        DeclareLaunchArgument(
            'center_pulse_us',
            default_value='1500',
            description='Microseconds, typical center pulse width'
        ),
        
        Node(**RESPAWN,
            package='xpi_inputs',
            executable='ppm_receiver_node',
            name='ppm_receiver',
            parameters=[{
                'gpio_pin': LaunchConfiguration('gpio_pin'),
                'publish_rate': LaunchConfiguration('publish_rate'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
                'num_channels': LaunchConfiguration('num_channels'),
                'frame_timeout_us': LaunchConfiguration('frame_timeout_us'),
                'min_pulse_us': LaunchConfiguration('min_pulse_us'),
                'max_pulse_us': LaunchConfiguration('max_pulse_us'),
                'center_pulse_us': LaunchConfiguration('center_pulse_us')
            }]
        )
    ])
