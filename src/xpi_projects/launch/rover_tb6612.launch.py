"""Two-wheeled rover on a TB6612: motor driver + diff drive + cmd_vel mux with emergency stop.

    ros2 launch xpi_projects rover_tb6612.launch.py web:=true estop_gpio:=21

Every velocity source publishes to its own mux input by default (cmd_vel/web, cmd_vel/rc,
cmd_vel/gamepad, cmd_vel/agent, ...) and diff_drive listens only to the mux output
cmd_vel_safe, so the e-stop and the priorities apply to all of them. A node publishing plain
cmd_vel moves nothing: remap it to a mux input (see blocks/actuators/cmd_vel_mux).

estop_lifecycle_manager deactivates the motor driver while the e-stop holds or the mux is
silent, so the stop does not depend on the mux process alone (estop_manager:=false: without).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('wheel_separation', default_value='0.15', description='m between the wheels'),
        DeclareLaunchArgument('max_wheel_speed', default_value='0.5', description='m/s of a wheel at full duty'),
        DeclareLaunchArgument('estop_gpio', default_value='-1',
                              description='BCM pin of a normally-closed stop button to GND, -1 = none'),
        DeclareLaunchArgument('web', default_value='false', description='also start the web joystick'),
        DeclareLaunchArgument('mock_hardware', default_value='false', description='simulated GPIO'),
        DeclareLaunchArgument('estop_manager', default_value='true',
                              description='deactivate the motor driver while the e-stop holds or the mux '
                                          'is silent (estop_lifecycle_manager_node)'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='activate the motor driver at start; false: ros2 lifecycle set '
                                          '/tb6612_driver_node configure / activate'),

        Node(**RESPAWN, package='xpi_actuators', executable='tb6612_driver_node', name='tb6612_driver_node',
             output='screen', parameters=[{'mock_hardware': arg('mock_hardware'),
                                           'autostart': arg('autostart')}]),
        Node(**RESPAWN, package='xpi_actuators', executable='diff_drive_node', name='diff_drive_node',
             output='screen',
             parameters=[{'wheel_separation': arg('wheel_separation'),
                          'max_wheel_speed': arg('max_wheel_speed')}]),
        Node(**RESPAWN, package='xpi_actuators', executable='cmd_vel_mux_node', name='cmd_vel_mux_node',
             output='screen',
             parameters=[{'estop_gpio': arg('estop_gpio'), 'mock_hardware': arg('mock_hardware')}]),
        Node(**RESPAWN, package='xpi_actuators', executable='estop_lifecycle_manager_node',
             name='estop_lifecycle_manager', output='screen', condition=IfCondition(arg('estop_manager')),
             parameters=[{'managed_nodes': ['/tb6612_driver_node']}]),
        Node(**RESPAWN, package='xpi_inputs', executable='web_joystick_node', name='web_joy',
             output='screen', condition=IfCondition(arg('web'))),
    ])
