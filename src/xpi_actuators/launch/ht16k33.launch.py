"""HT16K33 LED backpack (segments, matrix or bargraph): /ht16k33_display/..."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    args = [
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('device', default_value='seg7x4',
                              description='seg7x4, bigseg7x4, seg14x4, matrix8x8, matrix16x8, matrix8x8x2, bargraph24'),
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('addresses', default_value='[112]',
                              description='I2C addresses (0x70 = 112); several = chained segment displays'),
        DeclareLaunchArgument('brightness', default_value='15', description='0-15'),
        DeclareLaunchArgument('clock_at_start', default_value='false'),
        DeclareLaunchArgument('default_text', default_value=''),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
    ]
    names = ['device', 'i2c_bus', 'addresses', 'brightness', 'clock_at_start', 'default_text', 'mock_hardware']
    return LaunchDescription(args + [
        Node(**RESPAWN,
            package='xpi_actuators',
            executable='ht16k33_node',
            name='ht16k33_display',
            parameters=[{n: LaunchConfiguration(n) for n in names}],
            output='screen',
        ),
    ])
