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
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='bh1750_node',
            name='bh1750',
            output='screen',
            parameters=[
                {'i2c_bus': 1},
                {'i2c_address': 0x23}, # 0x23 (default) or 0x5C
                {'publish_rate': 2.0}, # Hz
                {'frame_id': 'bh1750_link'},
                {'mode': 'CONTINUOUS_HIGH_RES_MODE'}
            ]
        )
    ])
