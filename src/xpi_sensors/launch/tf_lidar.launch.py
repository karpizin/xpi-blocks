from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('port', default_value='/dev/ttyS0'),
        DeclareLaunchArgument('model', default_value='tf02_pro'),
        DeclareLaunchArgument('frame_rate', default_value='100.0', description='sensor output, Hz; 0 = leave'),
        DeclareLaunchArgument('min_strength', default_value='100', description='weaker = no target'),
        DeclareLaunchArgument('mock_hardware', default_value='false'),

        Node(**RESPAWN,
            package='xpi_sensors',
            executable='tf_lidar_node',
            name='tf_lidar',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'model': LaunchConfiguration('model'),
                'frame_rate': LaunchConfiguration('frame_rate'),
                'min_strength': LaunchConfiguration('min_strength'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
            }],
            output='screen'
        )
    ])
