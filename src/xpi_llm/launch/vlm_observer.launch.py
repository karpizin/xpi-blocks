from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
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

        Node(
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
