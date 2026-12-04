"""LED simulator in the browser: ws2812_driver (no hardware by default) + led_web_preview.

    ros2 launch xpi_actuators led_simulator.launch.py                      # 60-LED strip
    ros2 launch xpi_actuators led_simulator.launch.py matrix_width:=16 matrix_height:=16
    ros2 launch xpi_actuators led_simulator.launch.py mock_hardware:=false # real strip + preview

Open the URL with #token=... that led_web_preview prints. host:=0.0.0.0 to open it from a phone.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DRIVER = 'ws2812_sim'


def generate_launch_description():
    args = [
        ('mock_hardware', 'true', 'true: no strip, only the browser; false: drive the real strip too'),
        ('led_count', '60', 'LEDs on a strip (ignored for a matrix)'),
        ('matrix_width', '0', 'Matrix width; 0 = a strip'),
        ('matrix_height', '0', 'Matrix height'),
        ('matrix_start', 'top_left', 'Corner where the data enters'),
        ('matrix_serpentine', 'true', 'Every second row runs back'),
        ('initial_effect', 'rainbow_cycle', 'Effect at start'),
        ('strip_type', 'ws2812', 'ws2812, sk6812_rgbw, apa102, ...'),
        ('shape', 'auto', 'auto, line, ring or matrix (the page can change it)'),
        ('audio_mode', 'off', 'off, generator (test song) or client (browser microphone)'),
        ('host', '127.0.0.1', 'Web server address; 0.0.0.0 for other devices'),
        ('port', '8081', 'Web server port'),
    ]
    cfg = {name: LaunchConfiguration(name) for name, _, _ in args}
    return LaunchDescription([
        *[DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args],
        Node(
            package='xpi_actuators', executable='ws2812_driver', name=DRIVER, output='screen',
            parameters=[{k: cfg[k] for k in (
                'mock_hardware', 'led_count', 'matrix_width', 'matrix_height', 'matrix_start',
                'matrix_serpentine', 'initial_effect', 'strip_type')}],
        ),
        Node(
            package='xpi_actuators', executable='led_web_preview', name='led_web_preview',
            output='screen',
            parameters=[{'driver': f'/{DRIVER}', 'shape': cfg['shape'], 'audio_mode': cfg['audio_mode'],
                         'host': cfg['host'], 'port': cfg['port']}],
        ),
    ])
