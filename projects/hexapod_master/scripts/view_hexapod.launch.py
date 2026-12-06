from pathlib import Path

import xacro
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # the model is a xacro file (there is no plain hexapod.urdf)
    project = Path(__file__).resolve().parents[1]
    robot_desc = xacro.process_file(
        project / 'urdf' / 'hexapod.urdf.xacro',
        mappings={'controllers': str(project / 'config' / 'hexapod_controllers.yaml')}).toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),
        # Use GUI for manual testing of all joints simultaneously (all 18 servos)
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        ),
    ])
