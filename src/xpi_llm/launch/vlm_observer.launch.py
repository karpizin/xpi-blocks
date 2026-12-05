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
        DeclareLaunchArgument(
            'provider',
            default_value='gemini',
            description='VLM Provider: gemini, openrouter, ollama'
        ),
        DeclareLaunchArgument(
            'model',
            default_value='',
            description="Model name; '' = the provider's default"
        ),
        DeclareLaunchArgument(
            'interval',
            default_value='60.0',
            description='Analysis interval in seconds'
        ),
        DeclareLaunchArgument(
            'api_key',
            default_value='',
            description="API key; '' = the provider's environment variable (GEMINI_API_KEY, ...)"
        ),

        Node(**RESPAWN,
            package='xpi_llm',
            executable='vlm_observer_node',
            name='vlm_observer_node',
            output='screen',
            parameters=[{
                'image_topic': '/camera/image_raw',
                'analysis_interval': LaunchConfiguration('interval'),
                'provider': LaunchConfiguration('provider'),
                'model': LaunchConfiguration('model'),
                'api_key': LaunchConfiguration('api_key'),
                'default_prompt': 'Describe the scene in front of the robot. List key objects and any potential hazards.'
            }]
        )
    ])
