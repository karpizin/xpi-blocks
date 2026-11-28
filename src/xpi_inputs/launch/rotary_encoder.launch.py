from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # The encoder node is C++ (xpi_realtime): edges come from libgpiod with kernel
    # timestamps, so fast motor encoders do not lose counts.
    return LaunchDescription([
        Node(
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
