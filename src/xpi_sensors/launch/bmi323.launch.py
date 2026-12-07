"""BMI323 IMU + BMM350 magnetometer: ros2 launch xpi_sensors bmi323.launch.py -> /bmi323/imu, /bmi323/mag"""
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
        DeclareLaunchArgument('i2c_bus', default_value='1'),
        DeclareLaunchArgument('i2c_address', default_value='-1', description='-1: auto (0x68, 0x69)'),
        DeclareLaunchArgument('magnetometer', default_value='true', description='use a BMM350 if present'),
        DeclareLaunchArgument('publish_rate', default_value='50.0', description='Hz'),
        DeclareLaunchArgument('frame_id', default_value='imu_link'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),
        Node(**RESPAWN, package='xpi_sensors', executable='bmi323_node', name='bmi323', output='screen',
             parameters=[{
                          'i2c_bus': LaunchConfiguration('i2c_bus'),
                          'i2c_address': LaunchConfiguration('i2c_address'),
                          'magnetometer': LaunchConfiguration('magnetometer'),
                          'publish_rate': LaunchConfiguration('publish_rate'),
                          'frame_id': LaunchConfiguration('frame_id'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),
    ])
