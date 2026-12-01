"""QMC5883L compass: ros2 launch xpi_sensors magnetometer.launch.py -> /magnetometer/heading."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('declination_deg', default_value='0.0',
                              description='Magnetic declination where you are, degrees, east positive'),
        DeclareLaunchArgument('heading_offset_deg', default_value='0.0',
                              description='Sensor mounted turned on the robot, degrees'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(
            package='xpi_sensors',
            executable='qmc5883l_node',
            name='magnetometer',
            output='screen',
            parameters=[{
                'i2c_bus': LaunchConfiguration('i2c_bus'),
                'polling_rate': 10.0,
                'declination_deg': LaunchConfiguration('declination_deg'),
                'heading_offset_deg': LaunchConfiguration('heading_offset_deg'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }]
        )
    ])
