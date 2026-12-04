# xpi_realtime

C++ nodes for blocks where Python's timing is not good enough:

| Executable | Block | Why C++ |
|---|---|---|
| `rotary_encoder_node` | [Rotary encoder](../../blocks/inputs/rotary_encoder/README.md) | edge events with kernel timestamps, decoded in order; no lost counts |
| `a4988_driver_node` | [A4988 / DRV8825](../../blocks/actuators/steppers/README.md) | real-time step thread, acceleration ramp |
| `unipolar_stepper_node` | [ULN2003 / 28BYJ-48](../../blocks/actuators/steppers/README.md) | same |
| `l298_stepper_node` | [L298 / L293 stepper](../../blocks/actuators/steppers/README.md) | same (was a Python thread with `time.sleep`) |
| `ld19_node` | [LD19 lidar](../../blocks/sensors/lidar/ldrobot_ld19/README.md) | CRC, fixed-size scans, blocking serial reader |
| `sonar_node` | [HC-SR04 sonar](../../blocks/sensors/range/README.md) | echo length from kernel edge timestamps (gpiozero timed it in Python callbacks) |
| `tcs3200_node` | [TCS3200 colour sensor](../../blocks/sensors/color/tcs3200/README.md) | frequency from edge timestamps instead of a pulse count (precise in dim light), rising edges only |
| `wheel_odometry_node` | [Wheel odometry](../../blocks/navigation/wheel_odometry/README.md) | both encoders from kernel edge events in one node; wheel speeds from edge timestamps, no aliasing between count topics and the odometry timer |
| `hx711_node` | [HX711 load cell](../../blocks/sensors/weight/hx711/README.md) | bit-banged clock with a 60 us limit: timed, disturbed readings rejected |

GPIO goes through libgpiod (`/dev/gpiochipN`), 1.6 (Ubuntu 22.04, Pi OS bookworm) or 2.x.
Real-time priority needs `CAP_SYS_NICE`; without it the nodes warn and run on the normal
scheduler. Every node has `mock_hardware` and refuses to start when the hardware is missing
otherwise.

The parts without ROS (`quadrature`, `motion_profile`, `ld19_protocol`, `stepper`, `hx711`, `sonar`, `frequency`, `odometry`, `gpio`) are
tested with gtest (`colcon test --packages-select xpi_realtime`), the nodes with a fake GPIO chip.
