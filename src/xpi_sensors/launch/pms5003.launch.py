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
            'serial_port',
            default_value='/dev/ttyAMA0',
            description='Serial port (e.g., /dev/ttyAMA0 for Pi UART, /dev/ttyUSB0 for USB adapter)'
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='9600',
            description='Baudrate (PMS5003 uses 9600)'
        ),
        DeclareLaunchArgument(
            'polling_rate',
            default_value='1.0',
            description='Polling rate in Hz'
        ),
        DeclareLaunchArgument(
            'measure_interval',
            default_value='0.0',
            description='Seconds between measurements, sensor asleep in between; 0 = always on'
        ),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='pms5003_node',
            name='pms5003_air_quality',
            parameters=[{
                'serial_port': LaunchConfiguration('serial_port'),
                'baudrate': LaunchConfiguration('baudrate'),
                'polling_rate': LaunchConfiguration('polling_rate'),
                'measure_interval': LaunchConfiguration('measure_interval'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
