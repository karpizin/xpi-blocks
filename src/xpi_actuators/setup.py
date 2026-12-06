from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'xpi_actuators'

setup(
    name=package_name,
    version='0.5.0',
    # find_packages: also install subpackages (xpi_actuators.lib, .lib.led_effects)
    packages=find_packages(exclude=['test', 'test.*']),
    package_data={package_name: ['web/*.html']},   # led_web_preview page
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include all launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Viacheslav Karpizin',
    maintainer_email='viacheslav.karpizin@gmail.com',
    description='Output device blocks for XPI',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'buzzer_node = xpi_actuators.buzzer_node:main',
            'cmd_vel_mux_node = xpi_actuators.cmd_vel_mux_node:main',
            'estop_lifecycle_manager_node = xpi_actuators.estop_lifecycle_manager_node:main',
            'diff_drive_node = xpi_actuators.diff_drive_node:main',
            'esc_driver = xpi_actuators.esc_driver_node:main',
            'esc_driver_node = xpi_actuators.esc_driver_node:main',
            'l298_driver_node = xpi_actuators.l298_driver_node:main',
            'lcd1602_node = xpi_actuators.lcd1602_node:main',
            'led_bar = xpi_actuators.led_bar_node:main',
            'led_bar_node = xpi_actuators.led_bar_node:main',
            'led_matrix = xpi_actuators.led_matrix_node:main',
            'led_matrix_node = xpi_actuators.led_matrix_node:main',
            'mcp23017_node = xpi_actuators.mcp23017_node:main',
            'mcp4725_node = xpi_actuators.mcp4725_node:main',
            'pca9685_node = xpi_actuators.pca9685_node:main',
            'pca9685_motor_node = xpi_actuators.pca9685_motor_node:main',
            'relay_node = xpi_actuators.relay_node:main',
            'direct_servo_node = xpi_actuators.direct_servo_node:main',
            'ssd1306_node = xpi_actuators.ssd1306_node:main',
            'tm1637 = xpi_actuators.tm1637_node:main',
            'tm1637_node = xpi_actuators.tm1637_node:main',
            'ht16k33_node = xpi_actuators.ht16k33_node:main',
            'ws2812_driver = xpi_actuators.ws2812_driver_node:main',
            'led_web_preview = xpi_actuators.led_web_preview_node:main',
            'led_web_preview_node = xpi_actuators.led_web_preview_node:main',
            'ws2812_driver_node = xpi_actuators.ws2812_driver_node:main',
            'tb6612_driver = xpi_actuators.tb6612_driver_node:main',
            'tb6612_driver_node = xpi_actuators.tb6612_driver_node:main',
            'vnh2sp30_node = xpi_actuators.vnh2sp30_node:main',
            'tft_display_node = xpi_actuators.tft_display_node:main',
            'shift_register_595 = xpi_actuators.shift_register_595_node:main',
            'mcp23017 = xpi_actuators.mcp23017_node:main',
            'status_indicator_node = xpi_actuators.status_indicator_node:main',
        ],
    },
)
