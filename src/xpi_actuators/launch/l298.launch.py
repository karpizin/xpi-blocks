"""L298 / L293 dual H-bridge: two DC motors (Python node) or one bipolar stepper (C++ node
l298_stepper_node from xpi_realtime, real-time step thread). driver_mode picks the node; both
run under the name l298_motor_driver, so the topics do not change with the mode."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

STEPPER = PythonExpression(["'", LaunchConfiguration('driver_mode'), "' == 'stepper'"])
DC = PythonExpression(["'", LaunchConfiguration('driver_mode'), "' != 'stepper'"])

# A node that exits (a crash, a lost device) is started again after 3 s, so the robot does not
# lose the function until someone restarts it. respawn:=false turns it off.
RESPAWN = {'respawn': LaunchConfiguration('respawn'), 'respawn_delay': 3.0}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('respawn', default_value='true',
                              description='start a node again 3 s after it exits'),
        DeclareLaunchArgument(
            'driver_mode',
            default_value='stepper', # 'stepper' or 'dc_dual'
            description='Operating mode of the L298 driver (stepper or dc_dual)'
        ),
        DeclareLaunchArgument(
            'mock_hardware',
            default_value='false',
            description='Run in mock mode without real L298 driver'
        ),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='configure and activate at start; false: wait for a lifecycle manager'),

        # Stepper Parameters
        DeclareLaunchArgument(
            'stepper_in1_pin',
            default_value='17',
            description='GPIO BCM pin for Stepper IN1'
        ),
        DeclareLaunchArgument(
            'stepper_in2_pin',
            default_value='27',
            description='GPIO BCM pin for Stepper IN2'
        ),
        DeclareLaunchArgument(
            'stepper_in3_pin',
            default_value='22',
            description='GPIO BCM pin for Stepper IN3'
        ),
        DeclareLaunchArgument(
            'stepper_in4_pin',
            default_value='23',
            description='GPIO BCM pin for Stepper IN4'
        ),
        DeclareLaunchArgument(
            'stepper_enable_pin',
            default_value='None', # Set to actual GPIO if used, e.g., '5'
            description='Optional: GPIO BCM pin for Stepper ENABLE (active high)'
        ),
        DeclareLaunchArgument(
            'stepper_steps_per_revolution',
            default_value='200',
            description='Number of full steps per motor revolution for stepper mode'
        ),
        DeclareLaunchArgument(
            'stepper_step_delay_s',
            default_value='0.005',
            description='Minimum delay in seconds between each stepper step'
        ),
        DeclareLaunchArgument(
            'stepper_motor_max_rpm',
            default_value='60',
            description='Maximum RPM of the stepper motor for continuous speed calculation'
        ),
        DeclareLaunchArgument(
            'sequence',
            default_value='full',
            description="Stepper: 'full' (most torque), 'wave' (less current) or 'half' (half steps)"
        ),

        # DC Dual Motor Parameters
        DeclareLaunchArgument(
            'motor_a_in1_pin',
            default_value='17',
            description='GPIO BCM pin for Motor A IN1 (DC mode)'
        ),
        DeclareLaunchArgument(
            'motor_a_in2_pin',
            default_value='27',
            description='GPIO BCM pin for Motor A IN2 (DC mode)'
        ),
        DeclareLaunchArgument(
            'motor_a_pwm_pin',
            default_value='None', # Set to actual GPIO if using L298EN for speed
            description='Optional: GPIO BCM pin for Motor A PWM (DC mode)'
        ),
        DeclareLaunchArgument(
            'motor_b_in1_pin',
            default_value='22',
            description='GPIO BCM pin for Motor B IN1 (DC mode)'
        ),
        DeclareLaunchArgument(
            'motor_b_in2_pin',
            default_value='23',
            description='GPIO BCM pin for Motor B IN2 (DC mode)'
        ),
        DeclareLaunchArgument(
            'motor_b_pwm_pin',
            default_value='None', # Set to actual GPIO if using L298EN for speed
            description='Optional: GPIO BCM pin for Motor B PWM (DC mode)'
        ),
        DeclareLaunchArgument(
            'dc_pwm_frequency',
            default_value='1000',
            description='PWM Frequency in Hz for DC motor speed control'
        ),
        
        Node(**RESPAWN,
            package='xpi_realtime',
            executable='l298_stepper_node',
            name='l298_motor_driver',
            condition=IfCondition(STEPPER),
            parameters=[{
                'mock_hardware': LaunchConfiguration('mock_hardware'),
                'stepper_in1_pin': LaunchConfiguration('stepper_in1_pin'),
                'stepper_in2_pin': LaunchConfiguration('stepper_in2_pin'),
                'stepper_in3_pin': LaunchConfiguration('stepper_in3_pin'),
                'stepper_in4_pin': LaunchConfiguration('stepper_in4_pin'),
                'stepper_enable_pin': LaunchConfiguration('stepper_enable_pin'),
                'stepper_steps_per_revolution': LaunchConfiguration('stepper_steps_per_revolution'),
                'stepper_step_delay_s': LaunchConfiguration('stepper_step_delay_s'),
                'stepper_motor_max_rpm': LaunchConfiguration('stepper_motor_max_rpm'),
                'sequence': LaunchConfiguration('sequence'),
            }],
            output='screen'
        ),
        Node(**RESPAWN,
            package='xpi_actuators',
            executable='l298_driver_node',
            name='l298_motor_driver',
            condition=IfCondition(DC),
            parameters=[{
                'driver_mode': LaunchConfiguration('driver_mode'),
                'mock_hardware': LaunchConfiguration('mock_hardware'),
                'motor_a_in1_pin': LaunchConfiguration('motor_a_in1_pin'),
                'motor_a_in2_pin': LaunchConfiguration('motor_a_in2_pin'),
                'motor_a_pwm_pin': LaunchConfiguration('motor_a_pwm_pin'),
                'motor_b_in1_pin': LaunchConfiguration('motor_b_in1_pin'),
                'motor_b_in2_pin': LaunchConfiguration('motor_b_in2_pin'),
                'motor_b_pwm_pin': LaunchConfiguration('motor_b_pwm_pin'),
                'dc_pwm_frequency': LaunchConfiguration('dc_pwm_frequency'),
                'autostart': LaunchConfiguration('autostart'),
            }],
            output='screen'
        )
    ])
