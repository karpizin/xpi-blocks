"""One servo straight on a GPIO pin: ros2 launch xpi_actuators direct_servo.launch.py pin:=18"""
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
        DeclareLaunchArgument('pin', default_value='18', description='BCM pin of the signal wire'),
        DeclareLaunchArgument('min_pulse', default_value='0.001', description='s at -1.0'),
        DeclareLaunchArgument('max_pulse', default_value='0.002', description='s at +1.0'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='configure and activate at start; false: wait for a lifecycle manager'),
        DeclareLaunchArgument('hold_on_deactivate', default_value='false',
                              description='keep the position when deactivated'),
        DeclareLaunchArgument('cmd_timeout', default_value='0.0',
                              description='s without a command before the servo goes to failsafe_value '
                                          '(0 = off; set it for an ESC)'),
        DeclareLaunchArgument('failsafe_value', default_value='.nan',
                              description='position on timeout, e.g. 0.0; .nan = release (no pulses)'),
        Node(**RESPAWN, package='xpi_actuators', executable='direct_servo_node', name='direct_servo',
             output='screen',
             parameters=[{'pin': LaunchConfiguration('pin'),
                          'min_pulse': LaunchConfiguration('min_pulse'),
                          'max_pulse': LaunchConfiguration('max_pulse'),
                          'mock_hardware': LaunchConfiguration('mock_hardware'),
                          'autostart': LaunchConfiguration('autostart'),
                          'hold_on_deactivate': LaunchConfiguration('hold_on_deactivate'),
                          'cmd_timeout': LaunchConfiguration('cmd_timeout'),
                          'failsafe_value': LaunchConfiguration('failsafe_value')}]),
    ])
