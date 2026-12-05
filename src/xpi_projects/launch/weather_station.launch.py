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
        # 1. BME280
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='bme280_node',
            name='weather_meteo',
            parameters=[{'i2c_address': 0x76}]
        ),
        
        # 2. CCS811
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='ccs811_node',
            name='weather_air',
            parameters=[{'polling_rate': 1.0}]
        ),
        
        # 3. MAX44009
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='max44009_node',
            name='weather_light',
            parameters=[{'polling_rate': 1.0}]
        )
    ])
