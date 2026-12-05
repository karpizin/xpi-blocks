"""RC interpreter: sticks of an RC receiver (sensor_msgs/Joy) -> cmd_vel/rc (a cmd_vel_mux input).

    ros2 launch xpi_inputs sbus.launch.py
    ros2 launch xpi_inputs rc_interpreter.launch.py receiver:=sbus max_linear_speed:=0.5

receiver: sbus, crsf or ppm - the interpreter listens on /<receiver>_receiver/joy, the name the
receiver's own launch file gives it.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RECEIVERS = ('sbus', 'crsf', 'ppm')

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def joy_topic(receiver):
    if receiver not in RECEIVERS:
        raise ValueError(f"receiver must be one of {', '.join(RECEIVERS)}, not '{receiver}'")
    return f'/{receiver}_receiver/joy'


def _interpreter(context):
    arg = LaunchConfiguration
    return [Node(**RESPAWN,
        package='xpi_inputs', executable='rc_interpreter_node', name='rc_interpreter',
        output='screen',
        parameters=[{
            'input_joy_topic': joy_topic(arg('receiver').perform(context)),
            'ch_throttle': arg('ch_throttle'),
            'ch_steering': arg('ch_steering'),
            'max_linear_speed': arg('max_linear_speed'),
            'max_angular_speed': arg('max_angular_speed'),
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('receiver', default_value='sbus', description='sbus, crsf or ppm'),
        DeclareLaunchArgument('ch_throttle', default_value='2', description='axes index (CH3)'),
        DeclareLaunchArgument('ch_steering', default_value='0', description='axes index (CH1)'),
        DeclareLaunchArgument('max_linear_speed', default_value='1.0', description='m/s'),
        DeclareLaunchArgument('max_angular_speed', default_value='2.0', description='rad/s'),
        OpaqueFunction(function=_interpreter),
    ])
