import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool, Float32, Int32
from sensor_msgs.msg import Temperature, RelativeHumidity, Illuminance, BatteryState
from xpi_llm.llm_clients import llm_client_factory, parse_think
from xpi_llm.command_queue import CommandQueue
from xpi_llm.estop import DEFAULT_ESTOP_TOPIC, REFUSAL, EstopMonitor
from xpi_llm.tool_args import as_bool, as_float, as_int, relay_topic
import json
import math
import re
import threading
import time

def _pct(msg):
    """sensor_msgs/RelativeHumidity carries 0.0-1.0; the model is told percent."""
    return round(msg.relative_humidity * 100.0, 1)


# (resource key, topic parameter, message type, value from the message)
SENSOR_RESOURCES = [
    ('co2_ppm', 'co2_topic', Int32, lambda m: m.data),
    ('noise_db', 'noise_topic', Float32, lambda m: round(m.data, 1)),
    ('temp_c', 'temperature_topic', Temperature, lambda m: round(m.temperature, 2)),
    ('hum_pct', 'humidity_topic', RelativeHumidity, _pct),
    ('light_lux', 'light_topic', Illuminance, lambda m: round(m.illuminance, 1)),
    ('uv_risk', 'uv_topic', String, lambda m: m.data),
    ('eco2_sgp30_ppm', 'eco2_topic', Int32, lambda m: m.data),
    ('tvoc_sgp30_ppb', 'tvoc_topic', Int32, lambda m: m.data),
    ('temp_c_precise', 'temperature_precise_topic', Temperature, lambda m: round(m.temperature, 2)),
    ('hum_pct_precise', 'humidity_precise_topic', RelativeHumidity, _pct),
]


class MCPAgentNode(Node):
    """
    ROS2 Node implementing Model Context Protocol logic.
    Aggregates sensor data (Resources) and provides actuator control (Tools).
    """

    def __init__(self):
        super().__init__('mcp_agent_node')

        # 1. Parameters
        # gemini, ollama, llamacpp, openai, qwen, openrouter (see llm_clients.CLIENT_TYPES).
        # Local, with tool calling: ollama + qwen3.5 / gemma4, or llama-server --jinja.
        self.declare_parameter('llm_client_type', 'gemini')
        self.declare_parameter('llm_model', '')       # '' = the client's default
        self.declare_parameter('api_key', '')         # '' = the provider's environment variable
        self.declare_parameter('llm_base_url', '')    # '' = the client's default server
        self.declare_parameter('llm_think', 'off')    # reasoning of Qwen 3.x / Gemma 4: auto | on | off
        self.declare_parameter('command_topic', '~/command')
        self.declare_parameter('response_topic', '~/response')
        # Motion safety: limits enforced in code, whatever the LLM asks for
        # Motion goes through cmd_vel_mux like every other source: its input 'agent'
        # (cmd_vel/agent, priority 50), so the e-stop and higher-priority sources win.
        self.declare_parameter('motion_output', 'twist')       # 'twist' (via the mux) | 'motors' (legacy)
        self.declare_parameter('cmd_vel_topic', 'cmd_vel/agent')
        self.declare_parameter('max_linear_speed', 0.2)        # m/s at speed 1.0
        self.declare_parameter('max_angular_speed', 1.0)       # rad/s at turn 1.0
        self.declare_parameter('estop_topic', DEFAULT_ESTOP_TOPIC)
        # 'motors' only: speed straight to the driver topics, NOT stopped by the e-stop.
        # Defaults match tb6612.launch.py / smart_motor.launch.py ('motor_driver').
        self.declare_parameter('motor_a_topic', '/motor_driver/motor_a/cmd_vel')
        self.declare_parameter('motor_b_topic', '/motor_driver/motor_b/cmd_vel')
        self.declare_parameter('max_move_speed', 0.5)      # |speed| limit for move_robot (0..1)
        self.declare_parameter('max_move_duration', 5.0)   # s, upper bound for one move_robot call
        self.declare_parameter('move_keepalive_hz', 10.0)  # re-publish rate; motor drivers stop if commands stop
        self.declare_parameter('max_dac_voltage', 3.3)     # V, upper bound for set_analog_voltage
        
        # 2. LLM Client
        self.llm = llm_client_factory(
            self.get_parameter('llm_client_type').value,
            api_key=self.get_parameter('api_key').value,
            model=self.get_parameter('llm_model').value,
            host=self.get_parameter('llm_base_url').value,
            think=parse_think(self.get_parameter('llm_think').value))
        self.llm_model = self.llm.get_model_name()

        # 3. Context (MCP Resources)
        self.robot_state = {
            "sensors": {},
            "perception": {"scene": "Unknown"},
            "actuators": {"relays": [False]*16}
        }
        
        # 4. Subscribers for Resources: one parameter per topic ('' = not used). The defaults
        # are where the repository's nodes publish when started with its launch files
        # (aht20, scd4x, veml6070, ina219, bh1750 name the node) or with ros2 run (node name).
        self.declare_parameter('co2_topic', '/scd4x/co2')
        self.declare_parameter('noise_topic', '/audio_level_node/db')
        self.declare_parameter('temperature_topic', '/aht20/temperature')
        self.declare_parameter('humidity_topic', '/aht20/humidity')
        self.declare_parameter('light_topic', '/bh1750/illuminance')
        self.declare_parameter('uv_topic', '/veml6070/uv_index_level')
        self.declare_parameter('eco2_topic', '/sgp30_node/eco2')
        self.declare_parameter('tvoc_topic', '/sgp30_node/tvoc')
        self.declare_parameter('temperature_precise_topic', '/htu21d_node/temperature')
        self.declare_parameter('humidity_precise_topic', '/htu21d_node/humidity')
        for key, param, msg_type, value in SENSOR_RESOURCES:
            topic = self.get_parameter(param).value
            if topic:
                self.create_subscription(msg_type, topic,
                                         lambda m, k=key, f=value: self._update_resource(k, f(m)), 10)
        self.declare_parameter('battery_topic', '/ina219/battery_state')
        if self.get_parameter('battery_topic').value:
            self.create_subscription(BatteryState, self.get_parameter('battery_topic').value,
                                     self._battery_callback, 10)
        self.declare_parameter('scene_topic', '/vlm/scene_description')
        if self.get_parameter('scene_topic').value:
            self.create_subscription(String, self.get_parameter('scene_topic').value,
                                     lambda m: self._update_perception('scene', m.data), 10)

        # 5. Publishers for Tools
        # Relay N -> /relay_node/cmd (N=0) or /relay_node_<N>/cmd, as in tool_calling_node
        self.relay_pubs = {i: self.create_publisher(Bool, relay_topic(i), 10) for i in range(16)}
        # ws2812.launch.py names the driver ws2812_strip_driver; it takes effect names on ~/set_effect
        self.declare_parameter('led_effect_topic', '/ws2812_strip_driver/set_effect')
        self.led_pub = self.create_publisher(String, self.get_parameter('led_effect_topic').value, 10)
        self.motion_output = self.get_parameter('motion_output').value
        if self.motion_output not in ('twist', 'motors'):
            raise ValueError(f"motion_output must be 'twist' or 'motors', not {self.motion_output!r}")
        self.max_linear = abs(float(self.get_parameter('max_linear_speed').value))
        self.max_angular = abs(float(self.get_parameter('max_angular_speed').value))
        if self.motion_output == 'twist':
            self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
            self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        else:
            self.motor_a_pub = self.create_publisher(Float32, self.get_parameter('motor_a_topic').value, 10)
            self.motor_b_pub = self.create_publisher(Float32, self.get_parameter('motor_b_topic').value, 10)
            self.get_logger().warn("motion_output 'motors': move_robot drives the motor topics directly; "
                                   "cmd_vel_mux and its emergency stop do NOT stop it.")
        self.estop = EstopMonitor(self, self.get_parameter('estop_topic').value, on_activate=self._on_estop)
        self.max_move_speed = min(1.0, abs(float(self.get_parameter('max_move_speed').value)))
        self.max_move_duration = max(0.0, float(self.get_parameter('max_move_duration').value))
        self.move_period = 1.0 / max(1.0, float(self.get_parameter('move_keepalive_hz').value))
        self._move_lock = threading.Lock()
        self._move_cancel = None   # threading.Event of the move in progress
        self.declare_parameter('dac_topic', '/mcp4725_node/cmd_voltage')
        self.dac_pub = self.create_publisher(Float32, self.get_parameter('dac_topic').value, 10)
        self.max_dac_voltage = max(0.0, float(self.get_parameter('max_dac_voltage').value))
        
        # VLM Trigger Tool
        self.declare_parameter('vlm_trigger_topic', '/vlm_observer_node/trigger')
        self.vlm_trigger_pub = self.create_publisher(String, self.get_parameter('vlm_trigger_topic').value, 10)

        # 6. User Interaction
        self.cmd_sub = self.create_subscription(String, self.get_parameter('command_topic').value, self.command_callback, 10)
        self.resp_pub = self.create_publisher(String, self.get_parameter('response_topic').value, 10)

        self.commands = CommandQueue(
            self._process, on_error=lambda e: self.get_logger().error(f"LLM Error: {e}"))

        self.get_logger().info(f"MCP Agent initialized using {self.llm.get_model_name()}")

    def _update_resource(self, name, value):
        self.robot_state["sensors"][name] = value

    def _update_perception(self, name, value):
        self.robot_state["perception"][name] = value

    def _battery_callback(self, msg):
        self.robot_state["sensors"]["battery"] = {
            "voltage": round(msg.voltage, 2),
            "current": round(msg.current, 3)
        }

    def _define_mcp_tools(self):
        return [
            {
                "type": "function",
                "function": {
                    "name": "control_relay",
                    "description": "Turn a specific relay ON or OFF.",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "relay_id": {"type": "integer", "description": "Relay number, 0 to 15.", "minimum": 0, "maximum": 15},
                            "state": {"type": "boolean", "description": "true = ON, false = OFF."}
                        },
                        "required": ["relay_id", "state"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "get_visual_update",
                    "description": "Ask the camera/VLM to analyze the current scene. Use this if you need to know what is in front of the robot.",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "custom_prompt": {"type": "string", "description": "Specific question for the VLM (e.g. 'Is there a person?')"}
                        }
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "move_robot",
                    "description": "Drive the robot. Refused while the emergency stop is active.",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "speed": {"type": "number", "description": "-1.0 (reverse) to 1.0 (forward); 0 stops. Limited by the robot's max_move_speed."},
                            "turn": {"type": "number", "description": "-1.0 (right) to 1.0 (left); 0 = straight (default)."},
                            "duration": {"type": "number", "description": "Seconds, 0 to max_move_duration (default 1.0)."}
                        },
                        "required": ["speed"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_led_effect",
                    "description": ("Set the animation of the WS2812 LED strip by name, e.g. solid, blink, "
                                    "rainbow_cycle, fire, breathe, larson_scanner, meteor_rain, police."),
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "effect": {"type": "string", "pattern": "^[a-z0-9_]{1,40}$"}
                        },
                        "required": ["effect"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_analog_voltage",
                    "description": "Output a specific analog voltage level using the DAC. Useful for audio level control or analog industrial equipment.",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "voltage": {"type": "number", "description": "Target voltage (0.0 to 3.3V)"}
                        },
                        "required": ["voltage"]
                    }
                }
            }
        ]

    def command_callback(self, msg):
        # One command at a time, in order: a "stop" is never overtaken by an earlier "go"
        if not self.commands.submit(msg.data):
            self.get_logger().warn("Too many commands waiting; dropping this one.")
            self.resp_pub.publish(String(data="Busy: too many commands waiting, try again."))

    def _process(self, user_text):
        system_prompt = (
            f"You are the brain of an XPI-based robot. Current State:\n"
            f"{json.dumps(self.robot_state, indent=2)}\n"
            f"Emergency stop: {self.estop.describe()}\n\n"
            f"Instructions: Use tools if needed. To see what's happening, call 'get_visual_update'."
        )
        
        full_prompt = f"{system_prompt}\n\nUser: {user_text}"
        
        try:
            text_resp, tool_call = self.llm.generate(full_prompt, tools=self._define_mcp_tools())

            if tool_call:
                result = self._execute_tool(tool_call)
                self.resp_pub.publish(String(data=f"Action: {result}"))
            else:
                self.resp_pub.publish(String(data=text_resp))
        except Exception as e:
            self.get_logger().error(f"LLM Error: {e}")
            self.resp_pub.publish(String(data=f"Error: {str(e)}"))

    def _execute_tool(self, tool_call):
        """Run one tool call. Arguments are validated here, whatever the model sent."""
        name = tool_call.get("name")
        args = tool_call.get("arguments") or {}
        if not isinstance(args, dict):
            return f"Rejected {name}: arguments must be an object."

        if name == "get_visual_update":
            prompt = args.get("custom_prompt", "")
            self.vlm_trigger_pub.publish(String(data=prompt if isinstance(prompt, str) else ""))
            return "Requested visual update from VLM."

        if name == "control_relay":
            relay_id = as_int(args.get("relay_id"), 0, 15)
            state = as_bool(args.get("state"))
            if relay_id is None or state is None:
                return (f"Rejected control_relay: relay_id must be an integer 0-15 and state true/false "
                        f"(got {args.get('relay_id')!r}, {args.get('state')!r}).")
            if state and self.estop.active:
                return f"Rejected control_relay ON: {REFUSAL}"
            self.relay_pubs[relay_id].publish(Bool(data=state))
            return f"Relay {relay_id} -> {'ON' if state else 'OFF'}"

        if name == "move_robot":
            return self._move_robot(args.get("speed"), args.get("duration", 1.0), args.get("turn", 0.0))

        if name == "set_led_effect":
            effect = args.get("effect")
            if not isinstance(effect, str) or not re.fullmatch(r'[a-z0-9_]{1,40}', effect):
                return f"Rejected set_led_effect: effect must be an effect name such as 'rainbow_cycle' (got {effect!r})."
            self.led_pub.publish(String(data=effect))
            return f"LED Effect -> {effect}"

        if name == "set_analog_voltage":
            voltage = as_float(args.get("voltage"), 0.0, self.max_dac_voltage)
            if voltage is None:
                return (f"Rejected set_analog_voltage: voltage must be 0-{self.max_dac_voltage} V "
                        f"(got {args.get('voltage')!r}).")
            self.dac_pub.publish(Float32(data=voltage))
            return f"DAC output set to {voltage}V"

        return f"Unknown tool: {name}"

    # --- Motion (move_robot) -------------------------------------------------
    @staticmethod
    def _finite(value):
        try:
            v = float(value)
        except (TypeError, ValueError):
            return None
        return v if math.isfinite(v) else None

    def _publish_motion(self, speed, turn=0.0):
        """speed, turn in -1..1 (already limited)."""
        if self.motion_output == 'twist':
            msg = Twist()
            msg.linear.x = float(speed) * self.max_linear
            msg.angular.z = float(turn) * self.max_angular
            self.cmd_vel_pub.publish(msg)
        else:
            left = max(-1.0, min(1.0, speed - turn))
            right = max(-1.0, min(1.0, speed + turn))
            self.motor_a_pub.publish(Float32(data=float(left)))
            self.motor_b_pub.publish(Float32(data=float(right)))

    def _stop(self):
        self._publish_motion(0.0, 0.0)

    def _on_estop(self):
        self.get_logger().warn('Emergency stop: cancelling move_robot')
        self._cancel_move()
        self._stop()

    def _cancel_move(self):
        with self._move_lock:
            if self._move_cancel is not None:
                self._move_cancel.set()
                self._move_cancel = None

    def _move_robot(self, speed, duration, turn=0.0):
        speed = self._finite(speed)
        turn = self._finite(turn if turn is not None else 0.0)
        duration = self._finite(duration if duration is not None else 1.0)
        if speed is None or duration is None or turn is None:
            self._cancel_move()
            self._stop()
            return "Rejected move_robot: speed, turn and duration must be finite numbers. Robot stopped."

        req = (speed, turn, duration)
        speed = max(-self.max_move_speed, min(self.max_move_speed, speed))
        turn = max(-1.0, min(1.0, turn))
        duration = max(0.0, min(self.max_move_duration, duration))

        # A new command always replaces the one in progress.
        self._cancel_move()
        if (speed == 0.0 and turn == 0.0) or duration == 0.0:
            self._stop()
            return "Robot stopped."
        if self.estop.active:
            self._stop()
            return f"Rejected move_robot: {REFUSAL}"
        if self.motion_output == 'twist' and self.cmd_vel_pub.get_subscription_count() == 0:
            return (f"Not moving: nothing subscribes to {self.cmd_vel_topic} "
                    "(start cmd_vel_mux_node, e.g. xpi_projects/rover_tb6612.launch.py).")

        cancel = threading.Event()
        with self._move_lock:
            self._move_cancel = cancel

        def drive():
            deadline = time.monotonic() + duration
            try:
                # Stream the command: the mux input times out and stops if it stops arriving.
                while not cancel.is_set() and time.monotonic() < deadline and not self.estop.active:
                    self._publish_motion(speed, turn)
                    cancel.wait(min(self.move_period, max(0.0, deadline - time.monotonic())))
            finally:
                # Only the move that still owns the motors sends the stop.
                with self._move_lock:
                    owner = self._move_cancel is cancel
                    if owner:
                        self._move_cancel = None
                if owner or not cancel.is_set():
                    self._stop()

        threading.Thread(target=drive, daemon=True).start()
        note = ""
        if req != (speed, turn, duration):
            note = (f" (requested speed {req[0]}, turn {req[1]} for {req[2]}s; limited to max speed "
                    f"{self.max_move_speed}, max {self.max_move_duration}s)")
        return f"Driving at speed {speed}, turn {turn} for {duration}s{note}"

    def destroy_node(self):
        self.commands.stop()
        self._cancel_move()
        self._stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MCPAgentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
