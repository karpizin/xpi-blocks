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
        DeclareLaunchArgument('strip_type', default_value='ws2812',
                              description='ws2812, sk6812_rgbw, ws2812_spi, sk6812_rgbw_spi, apa102 or sk9822'),
        DeclareLaunchArgument('color_order', default_value='',
                              description="Chip channel order, e.g. GRB, RGB, BGR ('' = usual for the type)"),
        DeclareLaunchArgument('spi_bus', default_value='0', description='SPI strip types: SPI bus'),
        DeclareLaunchArgument('spi_device', default_value='0', description='SPI strip types: chip select'),
        DeclareLaunchArgument('spi_speed_hz', default_value='0',
                              description='SPI clock, 0 = usual for the type (APA102 4 MHz, WS2812 2.4 MHz)'),
        DeclareLaunchArgument('max_current_ma', default_value='0.0', description='Supply current limit, 0 = none'),
        DeclareLaunchArgument('matrix_width', default_value='0', description='Matrix width, 0 = plain strip'),
        DeclareLaunchArgument('matrix_height', default_value='0', description='Matrix height'),
        DeclareLaunchArgument('matrix_start', default_value='top_left',
                              description='Corner where the data enters'),
        DeclareLaunchArgument('matrix_serpentine', default_value='true',
                              description='Every second row runs back'),
        DeclareLaunchArgument('frame_topic', default_value='~/set_frame',
                              description='sensor_msgs/Image shown on the matrix'),
        DeclareLaunchArgument(
            'led_count',
            default_value='30',
            description='Number of LED pixels in the strip'
        ),
        DeclareLaunchArgument(
            'led_pin',
            default_value='18', # BCM GPIO pin (18 uses PWM, 10 uses PCM)
            description='GPIO pin connected to the pixels (BCM numbering)'
        ),
        DeclareLaunchArgument(
            'led_freq_hz',
            default_value='800000', # 800kHz
            description='LED signal frequency in hertz (usually 800khz)'
        ),
        DeclareLaunchArgument(
            'led_dma',
            default_value='10', # DMA channel to use
            description='DMA channel to use for generating signal'
        ),
        DeclareLaunchArgument(
            'led_brightness',
            default_value='255', # 0-255
            description='Brightness (0 for darkest and 255 for brightest)'
        ),
        DeclareLaunchArgument(
            'led_invert',
            default_value='false',
            description='Invert the signal (when using NPN transistor level shift)'
        ),
        DeclareLaunchArgument(
            'led_channel',
            default_value='0', # Set to '1' for GPIOs 13, 19, 40, 52.
            description='PWM channel to use (0 or 1)'
        ),
        DeclareLaunchArgument(
            'mock_hardware',
            default_value='false',
            description='Run in mock mode without real WS2812 hardware'
        ),
        DeclareLaunchArgument(
            'update_rate',
            default_value='30.0',
            description='Max rate in Hz to update LEDs (internal driver processing rate)'
        ),
        
        Node(**RESPAWN,
            package='xpi_actuators',
            executable='ws2812_driver_node',
            name='ws2812_strip_driver',
            parameters=[{
                'strip_type': LaunchConfiguration('strip_type'),
                'color_order': LaunchConfiguration('color_order'),
                'spi_bus': LaunchConfiguration('spi_bus'),
                'spi_device': LaunchConfiguration('spi_device'),
                'spi_speed_hz': LaunchConfiguration('spi_speed_hz'),
                'max_current_ma': LaunchConfiguration('max_current_ma'),
                'matrix_width': LaunchConfiguration('matrix_width'),
                'matrix_height': LaunchConfiguration('matrix_height'),
                'matrix_start': LaunchConfiguration('matrix_start'),
                'matrix_serpentine': LaunchConfiguration('matrix_serpentine'),
                'frame_topic': LaunchConfiguration('frame_topic'),
                'led_count': LaunchConfiguration('led_count'),
                'led_pin': LaunchConfiguration('led_pin'),
                'led_freq_hz': LaunchConfiguration('led_freq_hz'),
                'led_dma': LaunchConfiguration('led_dma'),
                'led_brightness': LaunchConfiguration('led_brightness'),
                'led_invert': LaunchConfiguration('led_invert'),
                'led_channel': LaunchConfiguration('led_channel'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
                'update_rate': LaunchConfiguration('update_rate')
            }],
            output='screen'
        )
    ])
