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
        DeclareLaunchArgument('display_type', default_value='ST7789'),
        DeclareLaunchArgument('width', default_value='240'),
        DeclareLaunchArgument('height', default_value='240'),
        DeclareLaunchArgument('rotation', default_value='90'),
        
        Node(**RESPAWN,
            package='xpi_actuators',
            executable='tft_display_node',
            name='tft_display',
            parameters=[{
                'display_type': LaunchConfiguration('display_type'),
                'width': LaunchConfiguration('width'),
                'height': LaunchConfiguration('height'),
                'rotation': LaunchConfiguration('rotation'),
                'cs_pin': 8,
                'dc_pin': 25,
                'rst_pin': 27,
                'bl_pin': 24
            }],
            output='screen'
        )
    ])
