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
        # The Brain: Procedural Eyes Generator
        Node(**RESPAWN,
            package='xpi_hci',
            executable='expression_engine',
            name='robot_face',
            output='screen'
        ),
        
        # The Adapter: For 16x16 Matrix
        Node(**RESPAWN,
            package='xpi_hci',
            executable='led_matrix_face',
            name='robot_face_matrix',
            parameters=[{
                'width': 16,
                'height': 16,
                'source_image_topic': '/robot_face/eyes_image',
            }]
        )
    ])
