"""Full hexapod stack behind cmd_vel_mux_node (priorities, emergency stop).

    ros2 launch projects/hexapod_master/scripts/hexapod_full.launch.py estop_gpio:=21

Velocity sources publish to their mux input: teleop on cmd_vel/rc, cmd_vel/gamepad, cmd_vel/web,
cmd_vel/ble, the LLM agent on cmd_vel/agent, and the hexapod's own controllers on
cmd_vel/heading, cmd_vel/circle and cmd_vel/scenario. The gait node walks only on the mux output
cmd_vel_safe. While the stop is active the gait freezes and lowers all feet, and the body node
holds its pose and arm; release it with the cmd_vel_mux_node ~/release_estop service.
"""
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Highest priority first: a person beats the LLM, which beats the automatic controllers
MUX_INPUTS = [
    'rc:cmd_vel/rc:100:0.5',
    'gamepad:cmd_vel/gamepad:90:0.5',
    'web:cmd_vel/web:80:0.5',
    'ble:cmd_vel/ble:70:0.5',
    'agent:cmd_vel/agent:50:1.0',
    'heading:cmd_vel/heading:30:0.5',
    'circle:cmd_vel/circle:25:0.5',
    'scenario:cmd_vel/scenario:20:1.0',
]


def generate_launch_description():
    nodes_dir = Path(__file__).resolve().parents[1] / 'nodes'

    return LaunchDescription([
        DeclareLaunchArgument('estop_gpio', default_value='-1',
                              description='BCM pin of a normally-closed stop button, -1 = none'),
        DeclareLaunchArgument('mock_hardware', default_value='false',
                              description='simulated GPIO for the stop button'),

        # 0. Velocity mux with the emergency stop (topic /estop, GPIO button, ~/release_estop)
        Node(package='xpi_actuators', executable='cmd_vel_mux_node', name='cmd_vel_mux_node',
             output='screen',
             parameters=[{'inputs': MUX_INPUTS,
                          'estop_gpio': LaunchConfiguration('estop_gpio'),
                          'mock_hardware': LaunchConfiguration('mock_hardware')}]),

        # 1. Global Controller Node (Body Kinematics)
        ExecuteProcess(
            cmd=[sys.executable, str(nodes_dir / 'hexapod_body_kinematics_node.py'), '--ros-args', '-r', '__node:=body_node'],
            output='screen'
        ),

        # 2. Gait Generator (Gait Engine)
        ExecuteProcess(
            cmd=[sys.executable, str(nodes_dir / 'hexapod_gait_node.py'), '--ros-args', '-r', '__node:=gait_node'],
            output='screen'
        ),

        # 3. Automatic Stabilization (Auto-Leveler)
        ExecuteProcess(
            cmd=[sys.executable, str(nodes_dir / 'auto_leveler_node.py'), '--ros-args', '-r', '__node:=leveler_node'],
            output='screen'
        ),

        # 5. Heading Controller (Turn to Angle)
        ExecuteProcess(
            cmd=[sys.executable, str(nodes_dir / 'heading_controller_node.py'), '--ros-args', '-r', '__node:=heading_node'],
            output='screen'
        ),

        # 6. Circular Motion Controller
        ExecuteProcess(
            cmd=[sys.executable, str(nodes_dir / 'circular_motion_node.py'), '--ros-args', '-r', '__node:=circular_motion_node'],
            output='screen'
        ),

        # 7. Contact Bridge (for Gazebo feedback)
        ExecuteProcess(
            cmd=[sys.executable, str(nodes_dir / 'contact_bridge_node.py'), '--ros-args', '-r', '__node:=contact_bridge_node'],
            output='screen'
        ),

        # 4. Viewer (link with Rviz2/Gazebo)
        ExecuteProcess(
            cmd=[sys.executable, str(nodes_dir / 'leg_ik_viewer_node.py'), '--ros-args', '-r', '__node:=ik_bridge'],
            output='screen'
        ),
    ])
