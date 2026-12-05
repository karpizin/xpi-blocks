"""Two-wheeled rover whose motors and encoders hang on an ESP32 / Pico (firmware/xpi_mcu).

    docker compose --profile mcu up -d          # the micro-ROS agent (or agent:=serial below)
    ros2 launch xpi_projects rover_mcu.launch.py wheel_separation:=0.16 max_wheel_speed:=0.6

The Pi does what it does for any rover: cmd_vel mux (priorities, e-stop) -> diff_drive_node.
diff_drive streams the wheel commands to the board (``/<mcu>/motor_a/cmd``, ``motor_b/cmd``),
the board runs the speed loop and the watchdogs, and sends the encoder counts back to
diff_drive_odometry_node (``/odom``). The stop button on the board also latches the mux.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    arg = LaunchConfiguration
    mcu = arg('mcu_name')

    def topic(suffix):
        return ['/', mcu, '/' + suffix]

    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument('mcu_name', default_value='xpi_mcu',
                              description='XPI_NODE_NAME of the firmware: prefix of its topics'),
        DeclareLaunchArgument('wheel_separation', default_value='0.15', description='m between the wheels'),
        DeclareLaunchArgument('max_wheel_speed', default_value='0.5',
                              description='m/s of a wheel at command 1.0 (closed loop: XPI_MAX_TICKS_PER_S)'),
        DeclareLaunchArgument('odometry', default_value='true', description='/odom from the encoder counts'),
        DeclareLaunchArgument('ticks_per_revolution', default_value='1440.0',
                              description='X4 counts per wheel turn, gearbox included'),
        DeclareLaunchArgument('wheel_radius', default_value='0.033', description='m'),
        DeclareLaunchArgument('web', default_value='false', description='also start the web joystick'),
        DeclareLaunchArgument('agent', default_value='none',
                              description='none (docker compose runs it), serial or udp: start '
                                          'micro_ros_agent from this launch (package must be installed)'),
        DeclareLaunchArgument('agent_device', default_value='/dev/ttyUSB0', description='serial port of the board'),
        DeclareLaunchArgument('agent_baud', default_value='115200', description='XPI_SERIAL_BAUD of the firmware'),
        DeclareLaunchArgument('agent_port', default_value='8888', description='UDP port (Wi-Fi firmware)'),

        Node(**RESPAWN, package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
             output='screen', condition=LaunchConfigurationEquals('agent', 'serial'),
             arguments=['serial', '--dev', arg('agent_device'), '-b', arg('agent_baud')]),
        Node(**RESPAWN, package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
             output='screen', condition=LaunchConfigurationEquals('agent', 'udp'),
             arguments=['udp4', '--port', arg('agent_port')]),

        Node(**RESPAWN, package='xpi_actuators', executable='diff_drive_node', name='diff_drive_node',
             output='screen',
             parameters=[{'wheel_separation': arg('wheel_separation'),
                          'max_wheel_speed': arg('max_wheel_speed'),
                          'left_topic': topic('motor_a/cmd'),
                          'right_topic': topic('motor_b/cmd')}]),
        Node(**RESPAWN, package='xpi_actuators', executable='cmd_vel_mux_node', name='cmd_vel_mux_node',
             output='screen',
             parameters=[{'estop_topic': topic('estop')}]),
        Node(**RESPAWN, package='xpi_navigation', executable='diff_drive_odometry_node', name='diff_drive_odometry_node',
             output='screen', condition=IfCondition(arg('odometry')),
             parameters=[{'left_ticks_topic': topic('motor_a/ticks'),
                          'right_ticks_topic': topic('motor_b/ticks'),
                          'ticks_per_revolution': arg('ticks_per_revolution'),
                          'wheel_radius': arg('wheel_radius'),
                          'wheel_separation': arg('wheel_separation')}]),
        Node(**RESPAWN, package='xpi_inputs', executable='web_joystick_node', name='web_joy',
             output='screen', condition=IfCondition(arg('web'))),
    ])
