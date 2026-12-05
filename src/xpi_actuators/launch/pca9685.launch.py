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
        DeclareLaunchArgument('i2c_bus', default_value='1', description='I2C Bus Number'),
        DeclareLaunchArgument('i2c_address', default_value='0x40', description='I2C Address (Hex as int, e.g. 64)'),
        DeclareLaunchArgument('frequency', default_value='50.0', description='PWM Frequency (Hz)'),
        DeclareLaunchArgument('mock_hardware', default_value='false', description='Mock I2C'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='configure and activate at start; false: wait for a lifecycle manager'),
        DeclareLaunchArgument('hold_on_deactivate', default_value='false',
                              description='keep the pulses (servo positions) when deactivated'),
        DeclareLaunchArgument('cmd_timeout', default_value='0.0',
                              description='s without a command before a channel goes to failsafe_value '
                                          '(0 = off; set it for an ESC or a motor)'),
        DeclareLaunchArgument('watched_channels', default_value='[-1]',
                              description='channels the timeout applies to, e.g. [1, 2]; [-1] = all'),
        DeclareLaunchArgument('failsafe_value', default_value='.nan',
                              description='duty on timeout, e.g. 0.075 (neutral); .nan = channel off'),

        Node(**RESPAWN,
            package='xpi_actuators',
            executable='pca9685_node',
            name='pwm_driver',
            parameters=[{
                'i2c_bus': LaunchConfiguration('i2c_bus'),
                'i2c_address': 64, # 0x40
                'frequency': LaunchConfiguration('frequency'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
                'autostart': LaunchConfiguration('autostart'),
                'hold_on_deactivate': LaunchConfiguration('hold_on_deactivate'),
                'cmd_timeout': LaunchConfiguration('cmd_timeout'),
                'watched_channels': LaunchConfiguration('watched_channels'),
                'failsafe_value': LaunchConfiguration('failsafe_value'),
            }]
        )
    ])
