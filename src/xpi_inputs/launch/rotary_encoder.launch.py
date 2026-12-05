from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    # The encoder node is C++ (xpi_realtime): edges come from libgpiod with kernel
    # timestamps, so fast motor encoders do not lose counts.
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        Node(**RESPAWN,
            package='xpi_realtime',
            executable='rotary_encoder_node',
            name='left_encoder',
            output='screen',
            parameters=[{
                'pin_a': 17,
                'pin_b': 27,
                'reverse': False,
                'mode': 4,              # X4: 4 counts per quadrature cycle (X1/X2: 1/2)
                'publish_rate': 20.0
            }]
        )
    ])
