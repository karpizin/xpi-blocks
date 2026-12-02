#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32, Int32

class JoyMapperNode(Node):
    def __init__(self):
        super().__init__('joy_mapper_node')

        # --- Parameters ---
        # 1. Drive Configuration
        self.declare_parameter('enable_drive', True)
        # arcade: axis_linear drives forward, axis_angular turns.
        # tank: axis_left / axis_right are the left and right track, mixed into a Twist.
        self.declare_parameter('drive_type', 'arcade')
        self.declare_parameter('axis_linear', 1)       # Left Stick Y
        self.declare_parameter('axis_angular', 3)      # Right Stick X (standard usually)
        self.declare_parameter('axis_left', 1)         # tank: Left Stick Y
        self.declare_parameter('axis_right', 4)        # tank: Right Stick Y (PS4/Xbox on Linux)
        self.declare_parameter('scale_linear', 1.0)
        self.declare_parameter('scale_angular', 1.0)
        self.declare_parameter('deadzone', 0.05)
        self.declare_parameter('input_topic', 'joy')
        # Without a Joy message for this long (gamepad out of range, joy_node gone) one zero
        # Twist is sent; then the input stays silent and cmd_vel_mux falls back. 0 = off.
        self.declare_parameter('signal_timeout', 0.5)

        # 2. Button/Axis Bindings
        # Format: List of strings "type:index:topic:msg_type:scale/toggle_state"
        # Ideally this would be a complex dict param, but ROS2 params are simpler as lists of strings
        # Examples:
        # "toggle_btn:0:light_switch:Bool"
        # "momentary_btn:1:horn:Bool"
        # "axis:5:gripper:Float32:180.0" (axis val * 180)
        # A [] default is typed BYTE_ARRAY by rclpy, so a list from YAML/launch would be
        # rejected (InvalidParameterTypeException); dynamic typing accepts the real list.
        self.declare_parameter('bindings', [], ParameterDescriptor(dynamic_typing=True))

        # --- State ---
        self.drive_enabled = self.get_parameter('enable_drive').value
        self.drive_type = self.get_parameter('drive_type').value
        if self.drive_type not in ('arcade', 'tank'):
            raise ValueError(f"drive_type must be 'arcade' or 'tank', got {self.drive_type!r}")
        self.bindings_config = self.get_parameter('bindings').value
        self.publishers_map = {}
        self.toggle_states = {} # Keep track of toggle button states (False/True)
        self.prev_buttons = []  # To detect rising edge
        self.axis_states = {}

        self.signal_timeout = float(self.get_parameter('signal_timeout').value)
        self.last_joy = None
        self.moving = False

        # --- Setup Drive Publisher ---
        if self.drive_enabled:
            self.pub_cmd_vel = self.create_publisher(Twist, 'cmd_vel/gamepad', 10)  # cmd_vel_mux input (blocks/actuators/cmd_vel_mux): the e-stop and the priorities apply
            self.get_logger().info("Drive mixing enabled (cmd_vel)")
            if self.signal_timeout > 0:
                self.create_timer(min(0.05, self.signal_timeout / 3.0), self._check_signal)

        # --- Subscribe to Joy input ---
        input_topic = self.get_parameter('input_topic').value
        self.create_subscription(Joy, input_topic, self.joy_callback, 10)
        self.get_logger().info(f"Listening for Joy messages on '{input_topic}'")

        # --- Parse Bindings ---
        self.parsed_bindings = []
        for binding in self.bindings_config:
            try:
                parts = binding.split(':')
                b_type = parts[0]
                index = int(parts[1])
                topic = parts[2]
                msg_type = parts[3]
                param = float(parts[4]) if len(parts) > 4 else 1.0

                # Create Publisher if not exists
                if topic not in self.publishers_map:
                    if msg_type == 'Bool':
                        pub = self.create_publisher(Bool, topic, 10)
                    elif msg_type == 'Float32':
                        pub = self.create_publisher(Float32, topic, 10)
                    elif msg_type == 'Int32':
                        pub = self.create_publisher(Int32, topic, 10)
                    else:
                        self.get_logger().warn(f"Unknown msg type {msg_type}")
                        continue
                    self.publishers_map[topic] = pub

                self.parsed_bindings.append({
                    'type': b_type,
                    'index': index,
                    'topic': topic,
                    'pub': self.publishers_map[topic],
                    'param': param
                })
                
                # Init toggle state
                if b_type == 'toggle_btn':
                    self.toggle_states[index] = False
                
                # Init axis as btn state
                if b_type == 'axis_as_btn':
                    self.axis_states[index] = False

            except Exception as e:
                self.get_logger().error(f"Failed to parse binding '{binding}': {e}")

    def _check_signal(self, now=None):
        now = time.monotonic() if now is None else now
        if self.moving and self.last_joy is not None and now - self.last_joy > self.signal_timeout:
            self.get_logger().warning(f'Gamepad: no input for {self.signal_timeout:.2f} s, stopping.')
            self.pub_cmd_vel.publish(Twist())
            self.moving = False

    def joy_callback(self, msg):
        self.last_joy = time.monotonic()
        # Init prev_buttons on first run
        if not self.prev_buttons:
            self.prev_buttons = [0] * len(msg.buttons)

        # --- 1. Drive Handling ---
        if self.drive_enabled:
            twist = Twist()
            
            # Read Axes
            names = ('axis_left', 'axis_right') if self.drive_type == 'tank' else ('axis_linear', 'axis_angular')
            first, second = (self.get_parameter(n).value for n in names)
            if first >= len(msg.axes) or second >= len(msg.axes):
                self.get_logger().warning('Configured drive axis index is out of range for incoming Joy message.')
                self.prev_buttons = list(msg.buttons)
                return

            # Deadzone
            dz = self.get_parameter('deadzone').value
            a, b = (0.0 if not math.isfinite(v) or abs(v) < dz else max(-1.0, min(1.0, v))
                    for v in (msg.axes[first], msg.axes[second]))
            if self.drive_type == 'tank':
                # Left/right track speeds -> forward speed and turn rate (left turn positive)
                lin_val, ang_val = (a + b) / 2.0, (b - a) / 2.0
            else:
                lin_val, ang_val = a, b

            # Scale
            twist.linear.x = lin_val * self.get_parameter('scale_linear').value
            twist.angular.z = ang_val * self.get_parameter('scale_angular').value
            
            self.pub_cmd_vel.publish(twist)
            self.moving = twist.linear.x != 0.0 or twist.angular.z != 0.0

        # --- 2. Bindings Handling ---
        for item in self.parsed_bindings:
            b_type = item['type']
            idx = item['index']
            pub = item['pub']
            param = item['param']

            # --- Buttons --- ('axis_as_btn' contains 'btn' too: it used to land here and was
            # never handled, because its index is an axis index)
            if b_type in ('momentary_btn', 'toggle_btn'):
                if idx >= len(msg.buttons):
                    continue
                
                current_state = msg.buttons[idx]
                prev_state = self.prev_buttons[idx] if idx < len(self.prev_buttons) else 0
                rising_edge = (current_state == 1 and prev_state == 0)

                if b_type == 'momentary_btn':
                    m = Bool()
                    m.data = bool(current_state)
                    pub.publish(m)

                elif b_type == 'toggle_btn':
                    if rising_edge:
                        self.toggle_states[idx] = not self.toggle_states[idx]
                        m = Bool()
                        m.data = self.toggle_states[idx]
                        pub.publish(m)
                        self.get_logger().info(f"Toggled {item['topic']} to {m.data}")

            # --- Axes ---
            elif b_type in ('axis', 'axis_as_btn'):
                if idx >= len(msg.axes):
                    continue
                val = msg.axes[idx]

                if b_type == 'axis':
                    # Scale output
                    out_val = val * param
                    m = Float32()
                    m.data = float(out_val)
                    pub.publish(m)
                
                elif b_type == 'axis_as_btn':
                    # Threshold check (param is threshold)
                    # Example: If stick > 0.5 -> True
                    new_state = (val > param)
                    
                    # Publish only on change to avoid spam, or continuous?
                    # Switches on RC stay in position.
                    # Let's publish on change.
                    if idx not in self.axis_states:
                        self.axis_states[idx] = not new_state # Force update first time
                    
                    if new_state != self.axis_states.get(idx):
                        self.axis_states[idx] = new_state
                        m = Bool()
                        m.data = new_state
                        pub.publish(m)
                        self.get_logger().info(f"Axis Switch {item['topic']} -> {new_state}")

        # Update History
        self.prev_buttons = list(msg.buttons)

def main(args=None):
    rclpy.init(args=args)
    node = JoyMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
