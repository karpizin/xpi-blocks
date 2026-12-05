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
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='opt3001_node',
            name='opt3001',
            output='screen',
            parameters=[{
                'i2c_bus': 1,
                'i2c_address': 0x44, # Check if ADDR pin is connected to GND (0x44), VDD (0x45), SDA (0x46), SCL (0x47)
                'poll_rate': 1.0
            }]
        )
    ])
