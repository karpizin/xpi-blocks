"""A4988 / DRV8825 stepper (the node is C++, package xpi_realtime).

Microstep select pins come from the environment, e.g. XPI_A4988_MS_PINS='[22, 23, 24]'
(MS1, MS2, MS3); leave it unset when the microstep mode is set with jumpers.
"""
import json
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    microstep_pins = json.loads(os.environ.get('XPI_A4988_MS_PINS', '[]'))
    params = {
        'step_pin': LaunchConfiguration('step_pin'),
        'dir_pin': LaunchConfiguration('dir_pin'),
        'enable_pin': LaunchConfiguration('enable_pin'),
        'driver': LaunchConfiguration('driver'),
        'microstep_setting': LaunchConfiguration('microstep_setting'),
        'steps_per_revolution_fullstep': LaunchConfiguration('steps_per_revolution_fullstep'),
        'step_delay_s': LaunchConfiguration('step_delay_s'),
        'motor_max_rpm': LaunchConfiguration('motor_max_rpm'),
        'acceleration_rpm_per_s': LaunchConfiguration('acceleration_rpm_per_s'),
        'mock_hardware': LaunchConfiguration('mock_hardware'),
    }
    if microstep_pins:  # launch_ros cannot pass an empty list
        params['microstep_pins'] = microstep_pins

    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('step_pin', default_value='17', description='GPIO (BCM) of STEP'),
        DeclareLaunchArgument('dir_pin', default_value='27', description='GPIO (BCM) of DIR'),
        DeclareLaunchArgument('enable_pin', default_value='-1',
                              description='GPIO (BCM) of EN (active low); -1 = not wired'),
        DeclareLaunchArgument('driver', default_value='a4988',
                              description="'a4988' or 'drv8825' (microstep pin table)"),
        DeclareLaunchArgument('microstep_setting', default_value='16',
                              description='1, 2, 4, 8, 16 (A4988); up to 32 on DRV8825'),
        DeclareLaunchArgument('steps_per_revolution_fullstep', default_value='200',
                              description='Full steps per revolution (1.8 deg motor: 200)'),
        DeclareLaunchArgument('step_delay_s', default_value='0.0001',
                              description='Minimum time between steps; caps the step rate'),
        DeclareLaunchArgument('motor_max_rpm', default_value='60',
                              description='Speed for cmd_speed 1.0 and for cmd_steps moves'),
        DeclareLaunchArgument('acceleration_rpm_per_s', default_value='120.0',
                              description='Speed ramp (0 = none)'),
        DeclareLaunchArgument('mock_hardware', default_value='false',
                              description='Run without GPIO'),
        Node(**RESPAWN,
            package='xpi_realtime',
            executable='a4988_driver_node',
            name='a4988_stepper_driver',
            parameters=[params],
            output='screen',
        ),
    ])
