from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('trigger_pin', default_value='23', description='GPIO Trigger Pin'),
        DeclareLaunchArgument('echo_pin', default_value='24', description='GPIO Echo Pin'),
        DeclareLaunchArgument('frame_id', default_value='sonar_link', description='TF Frame ID'),
        DeclareLaunchArgument('temperature', default_value='20.0', description='Air temperature, degC'),
        DeclareLaunchArgument('temperature_topic', default_value='', description='sensor_msgs/Temperature for the speed of sound'),
        DeclareLaunchArgument('mock_hardware', default_value='false', description='Mock mode'),
        
        Node(
            package='xpi_sensors',
            executable='sonar_node',
            name='sonar_front',
            parameters=[{
                'trigger_pin': LaunchConfiguration('trigger_pin'),
                'echo_pin': LaunchConfiguration('echo_pin'),
                'frame_id': LaunchConfiguration('frame_id'),
                'temperature': LaunchConfiguration('temperature'),
                'temperature_topic': LaunchConfiguration('temperature_topic'),
                'mock_hardware': LaunchConfiguration('mock_hardware')
            }]
        )
    ])
