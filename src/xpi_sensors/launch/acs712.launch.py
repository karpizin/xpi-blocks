import json
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    
    # 1. Config for ACS712-05B (5A Model) connected to A0
    sensor_config = [
        {
            "channel": 0,
            "type": "acs712",
            "sensitivity_mv_per_a": 185,  # 185mV/A for 5A model
            "offset_voltage": 2.5         # VCC/2 (Calibration point)
        }
    ]

    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        # 1. Start the ADC Driver (Reads raw voltage)
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='ads1115_node',
            name='ads1115_adc',
            output='screen',
            parameters=[{
                'i2c_bus': 1,
                'i2c_address': 0x48,
                'publish_rate': 10.0
            }]
        ),

        # 2. Start the Interpreter (Converts Voltage -> Amps)
        Node(**RESPAWN,
            package='xpi_sensors',
            executable='analog_sensor_interpreter_node',
            name='acs712_interpreter',
            output='screen',
            parameters=[{
                'adc_node_name': 'ads1115_adc',
                'publish_rate': 10.0,
                'sensor_configs_json': json.dumps(sensor_config)
            }]
        )
    ])
