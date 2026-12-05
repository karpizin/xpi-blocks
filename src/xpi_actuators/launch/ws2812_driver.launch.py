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
        DeclareLaunchArgument('led_count', default_value='30', description='Number of LEDs'),
        DeclareLaunchArgument('led_pin', default_value='18', description='GPIO Pin'),
        DeclareLaunchArgument('initial_effect', default_value='solid', description='Startup Effect'),
        
        Node(**RESPAWN,
            package='xpi_actuators',
            executable='ws2812_driver',
            name='ws2812_strip_driver',   # same name as ws2812.launch.py: /ws2812_strip_driver/set_effect
            parameters=[{
                'led_count': LaunchConfiguration('led_count'),
                'led_pin': LaunchConfiguration('led_pin'),
                'initial_effect': LaunchConfiguration('initial_effect')
            }],
            output='screen'
        )
    ])
