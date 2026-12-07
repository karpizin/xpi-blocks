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
            executable='tsl2561_node',
            name='tsl2561',
            output='screen',
            parameters=[{
                'i2c_bus': 1,
                'i2c_address': 0x39, # Check your module: Float=0x39, GND=0x29, VCC=0x49
                'poll_rate': 1.0,
                'gain_16x': False,   # Set True for low light
                'integration_time': 2 # 0=13ms, 1=101ms, 2=402ms
            }]
        )
    ])
