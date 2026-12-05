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
            'i2c_address',
            default_value='0x77', # BME680 default for Adafruit is 0x77
            description='I2C Address of the BME680 sensor'
        ),
        DeclareLaunchArgument(
            'polling_rate',
            default_value='1.0',
            description='Rate in Hz to publish sensor readings'
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='bme680_link',
            description='Frame ID for sensor_msgs messages'
        ),
        DeclareLaunchArgument(
            'sea_level_pressure',
            default_value='1013.25',
            description='Sea-level pressure (QNH) in hPa for ~/altitude'
        ),
        DeclareLaunchArgument(
            'mock_hardware',
            default_value='false',
            description='Simulated sensor'
        ),
        
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='bme680_node',
            name='bme680_env_sensor',
            parameters=[{
                'i2c_address': LaunchConfiguration('i2c_address'),
                'polling_rate': LaunchConfiguration('polling_rate'),
                'frame_id': LaunchConfiguration('frame_id'),
                'sea_level_pressure': LaunchConfiguration('sea_level_pressure'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
