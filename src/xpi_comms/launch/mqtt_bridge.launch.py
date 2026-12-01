"""MQTT bridge. The password comes from XPI_MQTT_PASSWORD or password_file, never a parameter."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('broker_address', default_value='localhost'),
        DeclareLaunchArgument('broker_port', default_value='1883', description='8883 for TLS'),
        DeclareLaunchArgument('tls', default_value='false'),
        DeclareLaunchArgument('username', default_value=''),
        DeclareLaunchArgument('password_file', default_value='',
                              description="'' = the XPI_MQTT_PASSWORD environment variable"),
        Node(
            package='xpi_comms',
            executable='mqtt_bridge_node',
            name='mqtt_bridge',
            output='screen',
            parameters=[{
                'broker_address': LaunchConfiguration('broker_address'),
                'broker_port': LaunchConfiguration('broker_port'),
                'tls': LaunchConfiguration('tls'),
                'username': LaunchConfiguration('username'),
                'password_file': LaunchConfiguration('password_file'),
                'mqtt_topic_sub': 'robot/rx',
                'mqtt_topic_pub': 'robot/tx'
            }]
        )
    ])
