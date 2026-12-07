"""HC-SR04 ultrasonic sensor. The node is C++ (xpi_realtime sonar_node): the echo is timed from
kernel edge timestamps instead of Python callbacks."""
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
        DeclareLaunchArgument('trigger_pin', default_value='23', description='GPIO Trigger Pin'),
        DeclareLaunchArgument('echo_pin', default_value='24', description='GPIO Echo Pin'),
        DeclareLaunchArgument('frame_id', default_value='sonar_link', description='TF Frame ID'),
        DeclareLaunchArgument('max_distance', default_value='2.0', description='m; farther = +inf'),
        DeclareLaunchArgument('temperature', default_value='20.0', description='Air temperature, degC'),
        DeclareLaunchArgument('temperature_topic', default_value='', description='sensor_msgs/Temperature for the speed of sound'),
        DeclareLaunchArgument('mock_hardware', default_value='false', description='Mock mode'),

        Node(**RESPAWN,
            package='xpi_realtime',
            executable='sonar_node',
            name='sonar_front',
            parameters=[{
                'trigger_pin': LaunchConfiguration('trigger_pin'),
                'echo_pin': LaunchConfiguration('echo_pin'),
                'frame_id': LaunchConfiguration('frame_id'),
                'max_distance': LaunchConfiguration('max_distance'),
                'temperature': LaunchConfiguration('temperature'),
                'temperature_topic': LaunchConfiguration('temperature_topic'),
                'mock_hardware': LaunchConfiguration('mock_hardware')
            }]
        )
    ])
