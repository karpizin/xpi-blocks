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
            executable='apds9960_node',
            name='apds9960',
            output='screen',
            parameters=[{
                'i2c_bus': 1,
                'polling_rate': 20.0,
                'enable_color': True,
                'enable_prox': True,
                'enable_gesture': True
            }]
        )
    ])
