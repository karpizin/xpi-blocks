"""MCP server over Streamable HTTP (for clients on other machines).

For a client that starts the server itself (Claude Desktop, Claude Code), use stdio instead:
    ros2 run xpi_llm mcp_server_node
See blocks/llm/mcp_server/README.md.
"""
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
        DeclareLaunchArgument('host', default_value='127.0.0.1',
                              description='0.0.0.0 to serve the LAN (then a token is required)'),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('auth_token', default_value='',
                              description="Bearer token ('' = the XPI_MCP_TOKEN environment variable)"),
        DeclareLaunchArgument('tools', default_value='[get_robot_state, look]',
                              description='Whitelist; stop and emergency_stop are always there'),
        DeclareLaunchArgument('max_linear_speed', default_value='0.2'),
        DeclareLaunchArgument('max_move_duration', default_value='3.0'),
        Node(**RESPAWN,
            package='xpi_llm',
            executable='mcp_server_node',
            name='mcp_server_node',
            output='screen',
            parameters=[{
                'transport': 'http',
                'host': LaunchConfiguration('host'),
                'port': LaunchConfiguration('port'),
                'auth_token': LaunchConfiguration('auth_token'),
                'tools': LaunchConfiguration('tools'),
                'max_linear_speed': LaunchConfiguration('max_linear_speed'),
                'max_move_duration': LaunchConfiguration('max_move_duration'),
            }],
        ),
    ])
