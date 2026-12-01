#!/usr/bin/env python3
"""A standard MCP server for the robot, with safety rules enforced in code.

Any MCP client (Claude Desktop / Claude Code, other agents and IDEs) connects and gets the
whitelisted tools: robot state, look (VLM), move, relays, LEDs, speech, DAC, plus stop and
emergency_stop, which are always there.

Safety rules (RobotBridge), whatever the client or the model behind it asks:

* Only the tools listed in ``tools`` exist for the client; ``stop`` and ``emergency_stop``
  always exist. Nothing here can release the emergency stop: a person does that.
* Motion goes through cmd_vel_mux (input ``cmd_vel/agent``), so the e-stop latch and every
  higher-priority source (RC, gamepad, web, ...) win. Speed and duration are clamped; a move
  is a stream that ends by itself; a new move replaces the one in progress. With
  ``require_mux`` (default) the robot does not move unless the mux is running and has
  reported the e-stop state.
* While the e-stop is active: no motion, no relay switched ON, no DAC voltage above 0.
* Relays: only the IDs in ``allowed_relays``.
* Rate limit on actuating tools; every call (also refused ones) is logged and published on
  ``~/audit``.

Transports:
  * stdio (default): the client starts the server, locally or over ssh / docker exec.
  * http: Streamable HTTP on host:port/mcp. Off the loopback interface a bearer token is
    required (auth_token, or the XPI_MCP_TOKEN environment variable).
"""
import asyncio
import collections
import hmac
import ipaddress
import json
import math
import os
import re
import threading
import time
from typing import Annotated

import rclpy
import rclpy.executors
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from pydantic import Field
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32, String

from xpi_llm.estop import DEFAULT_ESTOP_TOPIC, EstopMonitor
from xpi_llm.robot_resources import SENSOR_RESOURCES, SENSOR_TOPIC_DEFAULTS
from xpi_llm.tool_args import relay_topic

# Read-only tools, actuating tools, and the two that always exist.
READ_TOOLS = ('get_robot_state', 'look')
ACTION_TOOLS = ('move', 'set_relay', 'set_led_effect', 'say', 'set_analog_voltage')
ALWAYS_TOOLS = ('stop', 'emergency_stop')
ALL_TOOLS = READ_TOOLS + ACTION_TOOLS + ALWAYS_TOOLS
DEFAULT_TOOLS = ['get_robot_state', 'look']

LED_EFFECT_RE = re.compile(r'[a-z0-9_]{1,40}')
MAX_SAY_CHARS = 300
HEALTH_LEVELS = {0: 'OK', 1: 'WARN', 2: 'ERROR', 3: 'STALE'}   # diagnostic_msgs/DiagnosticStatus


class Refused(Exception):
    """A tool call the safety rules do not allow (reported to the client as a tool error)."""


def _num(value, name):
    try:
        v = float(value)
    except (TypeError, ValueError):
        raise Refused(f'{name} must be a number (got {value!r})')
    if not math.isfinite(v):
        raise Refused(f'{name} must be finite (got {value!r})')
    return v


class RobotBridge(Node):
    def __init__(self, node_name='mcp_server_node'):
        super().__init__(node_name)

        self.declare_parameter('tools', DEFAULT_TOOLS)
        # motion
        self.declare_parameter('cmd_vel_topic', 'cmd_vel/agent')
        self.declare_parameter('max_linear_speed', 0.2)     # m/s
        self.declare_parameter('max_angular_speed', 1.0)    # rad/s
        self.declare_parameter('max_move_duration', 3.0)    # s per move call
        self.declare_parameter('move_keepalive_hz', 10.0)
        self.declare_parameter('require_mux', True)
        self.declare_parameter('estop_topic', DEFAULT_ESTOP_TOPIC)          # state, from cmd_vel_mux_node
        self.declare_parameter('estop_command_topic', '/estop')             # engage (cmd_vel_mux_node 'estop')
        self.declare_parameter('active_input_topic', '/cmd_vel_mux_node/active_input')
        # other actuators
        self.declare_parameter('allowed_relays', [-1])                      # relay IDs the client may switch; [-1] = none
        self.declare_parameter('led_effect_topic', '/ws2812_strip_driver/set_effect')
        self.declare_parameter('say_topic', '/piper_tts/say')
        self.declare_parameter('dac_topic', '/mcp4725_node/cmd_voltage')
        self.declare_parameter('max_dac_voltage', 3.3)
        # perception and context
        self.declare_parameter('vlm_trigger_topic', '/vlm_observer_node/trigger')
        self.declare_parameter('scene_topic', '/vlm/scene_description')
        self.declare_parameter('look_timeout', 20.0)
        self.declare_parameter('battery_topic', '/ina219/battery_state')
        self.declare_parameter('diagnostics_topic', '/diagnostics')        # sensor health ('' = off)
        self.declare_parameter('diagnostics_stale', 5.0)                   # s without a report = node gone
        for param, topic in SENSOR_TOPIC_DEFAULTS.items():
            self.declare_parameter(param, topic)
        # abuse limits
        self.declare_parameter('max_calls_per_minute', 30)                  # actuating tools; stop/emergency_stop never limited
        # transport (read in main)
        self.declare_parameter('transport', 'stdio')                        # stdio | http
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8765)
        self.declare_parameter('auth_token', '')                            # '' = XPI_MCP_TOKEN environment variable
        self.declare_parameter('allowed_hosts', [''])                       # Host headers accepted off the loopback ('' = any)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        tools = [t for t in p('tools') if t]
        unknown = sorted(set(tools) - set(ALL_TOOLS))
        if unknown:
            raise ValueError(f'unknown tools {unknown}; available: {list(ALL_TOOLS)}')
        self.tools = [t for t in ALL_TOOLS if t in set(tools) | set(ALWAYS_TOOLS)]

        self.max_linear = abs(float(p('max_linear_speed')))
        self.max_angular = abs(float(p('max_angular_speed')))
        self.max_duration = max(0.0, float(p('max_move_duration')))
        self.move_period = 1.0 / max(1.0, float(p('move_keepalive_hz')))
        self.require_mux = bool(p('require_mux'))
        self.allowed_relays = sorted({int(r) for r in p('allowed_relays') if 0 <= int(r) <= 15})
        self.max_dac = max(0.0, float(p('max_dac_voltage')))
        self.look_timeout = max(1.0, float(p('look_timeout')))
        self.max_calls = int(p('max_calls_per_minute'))
        self._calls = collections.deque()
        self._calls_lock = threading.Lock()

        # context
        self.sensors = {}
        self.scene = None
        self._scene_event = threading.Event()
        self.active_input = None
        for key, param, msg_type, value in SENSOR_RESOURCES:
            if p(param):
                self.create_subscription(msg_type, p(param),
                                         lambda m, k=key, f=value: self.sensors.__setitem__(k, f(m)), 10)
        if p('battery_topic'):
            self.create_subscription(BatteryState, p('battery_topic'), self._on_battery, 10)
        if p('scene_topic'):
            self.create_subscription(String, p('scene_topic'), self._on_scene, 10)
        self.health = {}                 # status name -> (level name, message, time)
        self._health_lock = threading.Lock()
        self.diagnostics_stale = max(1.0, float(p('diagnostics_stale')))
        if p('diagnostics_topic'):
            self.create_subscription(DiagnosticArray, p('diagnostics_topic'), self._on_diagnostics, 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, p('active_input_topic'),
                                 lambda m: setattr(self, 'active_input', m.data), latched)
        self.estop = EstopMonitor(self, p('estop_topic'), on_activate=self._on_estop)

        # outputs (only the enabled tools get publishers)
        self.cmd_vel_topic = p('cmd_vel_topic')
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.estop_pub = self.create_publisher(Bool, p('estop_command_topic'), 10)
        on = set(self.tools)
        self.relay_pubs = ({i: self.create_publisher(Bool, relay_topic(i), 10) for i in self.allowed_relays}
                           if 'set_relay' in on else {})
        self.led_pub = self.create_publisher(String, p('led_effect_topic'), 10) if 'set_led_effect' in on else None
        self.say_pub = self.create_publisher(String, p('say_topic'), 10) if 'say' in on else None
        self.dac_pub = self.create_publisher(Float32, p('dac_topic'), 10) if 'set_analog_voltage' in on else None
        self.vlm_pub = self.create_publisher(String, p('vlm_trigger_topic'), 10) if 'look' in on else None
        self.audit_pub = self.create_publisher(String, '~/audit', 10)

        self._move_lock = threading.Lock()
        self._move_cancel = None

        self.get_logger().info(f'MCP tools: {", ".join(self.tools)}')

    # --- context ----------------------------------------------------------------------------

    def _on_battery(self, msg):
        self.sensors['battery'] = {'voltage': round(msg.voltage, 2), 'current': round(msg.current, 3)}

    def _on_diagnostics(self, msg):
        now = time.monotonic()
        with self._health_lock:
            for st in msg.status:
                level = st.level[0] if isinstance(st.level, (bytes, bytearray)) else int(st.level)
                self.health[st.name] = (HEALTH_LEVELS.get(level, 'STALE'), st.message, now)

    def sensor_health(self):
        """Which nodes report problems: {'ok': n, 'problems': {name: 'ERROR: no data for 7 s'}}."""
        now = time.monotonic()
        ok, problems = 0, {}
        with self._health_lock:
            items = sorted(self.health.items())
        for name, (level, message, seen) in items:
            if now - seen > self.diagnostics_stale:
                problems[name] = f'NO REPORT for {now - seen:.0f} s (node stopped?)'
            elif level == 'OK':
                ok += 1
            else:
                problems[name] = f'{level}: {message}'
        return {'ok': ok, 'problems': problems}

    def _on_scene(self, msg):
        self.scene = msg.data
        self._scene_event.set()

    def state(self):
        with self._move_lock:
            moving = self._move_cancel is not None
        return {
            'emergency_stop': self.estop.describe(),
            'active_drive_input': self.active_input,
            'moving': moving,
            'sensors': dict(self.sensors),
            'sensor_health': self.sensor_health(),
            'last_scene': self.scene,
            'limits': {'max_linear_speed_m_s': self.max_linear,
                       'max_angular_speed_rad_s': self.max_angular,
                       'max_move_duration_s': self.max_duration,
                       'allowed_relays': self.allowed_relays,
                       'max_dac_voltage': self.max_dac},
            'tools': self.tools,
        }

    # --- bookkeeping ----------------------------------------------------------------------

    def check_rate(self, tool):
        """Refuse an actuating call above max_calls_per_minute."""
        if tool in ALWAYS_TOOLS or tool in READ_TOOLS or self.max_calls <= 0:
            return
        now = time.monotonic()
        with self._calls_lock:
            while self._calls and now - self._calls[0] > 60.0:
                self._calls.popleft()
            if len(self._calls) >= self.max_calls:
                raise Refused(f'rate limit: at most {self.max_calls} actions per minute')
            self._calls.append(now)

    def audit(self, tool, args, ok, result):
        entry = {'time': round(time.time(), 3), 'tool': tool, 'args': args, 'ok': ok,
                 'result': result if isinstance(result, str) else json.dumps(result)[:500]}
        line = json.dumps(entry)
        if ok:   # rclpy: one severity per call site
            self.get_logger().info(f'MCP {line}')
        else:
            self.get_logger().warn(f'MCP {line}')
        self.audit_pub.publish(String(data=line))

    # --- safety -----------------------------------------------------------------------------

    def _refuse_if_estop(self, what):
        if self.estop.active:
            raise Refused(f'{what}: the emergency stop is active. A person has to release it '
                          '(cmd_vel_mux_node ~/release_estop); this server cannot.')

    def emergency_stop(self, reason=''):
        self._cancel_move()
        self._publish_twist(0.0, 0.0)
        self.estop_pub.publish(Bool(data=True))
        note = f' ({reason[:200]})' if reason else ''
        if self.estop_pub.get_subscription_count() == 0:
            return ('Emergency stop sent, but nothing listens on the e-stop topic (cmd_vel_mux_node '
                    f'not running?){note}. Motion from this server was stopped.')
        return f'Emergency stop engaged{note}. Only a person can release it.'

    def _on_estop(self):
        self.get_logger().warn('Emergency stop active: cancelling motion')
        self._cancel_move()
        self._publish_twist(0.0, 0.0)

    # --- motion ---------------------------------------------------------------------------

    def _publish_twist(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd_vel_pub.publish(msg)

    def _cancel_move(self):
        with self._move_lock:
            if self._move_cancel is not None:
                self._move_cancel.set()
                self._move_cancel = None

    def stop(self):
        self._cancel_move()
        self._publish_twist(0.0, 0.0)
        return 'Stopped.'

    def move(self, linear, angular, duration):
        """Drive at linear (m/s) and angular (rad/s) for duration (s), within the limits."""
        req = (_num(linear, 'linear'), _num(angular, 'angular'), _num(duration, 'duration'))
        v = max(-self.max_linear, min(self.max_linear, req[0]))
        w = max(-self.max_angular, min(self.max_angular, req[1]))
        t = max(0.0, min(self.max_duration, req[2]))
        self._cancel_move()                      # a new command replaces the move in progress
        if (v == 0.0 and w == 0.0) or t == 0.0:
            self._publish_twist(0.0, 0.0)
            return 'Stopped.'
        self._refuse_if_estop('Not moving')
        if self.require_mux and not self.estop.known:
            raise Refused('Not moving: cmd_vel_mux_node is not running (its e-stop state is unknown). '
                          'Motion is only allowed through the mux.')
        if self.cmd_vel_pub.get_subscription_count() == 0:
            raise Refused(f'Not moving: nothing subscribes to {self.cmd_vel_topic} (cmd_vel_mux_node input).')

        cancel = threading.Event()
        with self._move_lock:
            self._move_cancel = cancel

        def drive():
            deadline = time.monotonic() + t
            try:
                while not cancel.is_set() and time.monotonic() < deadline and not self.estop.active:
                    self._publish_twist(v, w)
                    cancel.wait(min(self.move_period, max(0.0, deadline - time.monotonic())))
            finally:
                with self._move_lock:
                    owner = self._move_cancel is cancel
                    if owner:
                        self._move_cancel = None
                if owner or not cancel.is_set():
                    self._publish_twist(0.0, 0.0)

        threading.Thread(target=drive, daemon=True).start()
        msg = f'Moving at {v:.3g} m/s, {w:.3g} rad/s for {t:.3g} s, then stopping.'
        if (v, w, t) != req:
            msg += (f' Requested {req[0]:.3g} m/s, {req[1]:.3g} rad/s, {req[2]:.3g} s; limits are '
                    f'{self.max_linear} m/s, {self.max_angular} rad/s, {self.max_duration} s.')
        return msg

    # --- other actuators --------------------------------------------------------------------

    def set_relay(self, relay_id, on):
        if isinstance(relay_id, bool) or not isinstance(relay_id, int) or relay_id not in self.relay_pubs:
            raise Refused(f'relay {relay_id!r} is not allowed; allowed relays: {self.allowed_relays or "none"}')
        if not isinstance(on, bool):
            raise Refused(f'on must be true or false (got {on!r})')
        if on:
            self._refuse_if_estop(f'Relay {relay_id} not switched on')
        self.relay_pubs[relay_id].publish(Bool(data=on))
        return f'Relay {relay_id} switched {"on" if on else "off"}.'

    def set_led_effect(self, effect):
        if not isinstance(effect, str) or not LED_EFFECT_RE.fullmatch(effect):
            raise Refused(f"effect must be an effect name such as 'rainbow_cycle' (got {effect!r})")
        self.led_pub.publish(String(data=effect))
        return f'LED effect: {effect}.'

    def say(self, text):
        if not isinstance(text, str) or not text.strip():
            raise Refused('text must be a non-empty string')
        text = ' '.join(text.split())
        if len(text) > MAX_SAY_CHARS:
            raise Refused(f'text is longer than {MAX_SAY_CHARS} characters')
        self.say_pub.publish(String(data=text))
        return 'Speaking.' if self.say_pub.get_subscription_count() else \
            'Sent, but no TTS node listens (start piper_tts).'

    def set_analog_voltage(self, voltage):
        v = _num(voltage, 'voltage')
        if not 0.0 <= v <= self.max_dac:
            raise Refused(f'voltage must be 0..{self.max_dac} V (got {v})')
        if v > 0.0:
            self._refuse_if_estop('DAC not set')
        self.dac_pub.publish(Float32(data=v))
        return f'DAC output {v:.3g} V.'

    # --- perception -------------------------------------------------------------------------

    def look_start(self, question=''):
        """Trigger the VLM; returns the event set when the next scene description arrives."""
        if not isinstance(question, str) or len(question) > 500:
            raise Refused('question must be a string of at most 500 characters')
        if self.vlm_pub.get_subscription_count() == 0:
            raise Refused('no VLM observer listens on the trigger topic (start vlm_observer_node).')
        self._scene_event.clear()
        self.vlm_pub.publish(String(data=question))
        return self._scene_event

    def destroy_node(self):
        self._cancel_move()
        self._publish_twist(0.0, 0.0)
        super().destroy_node()


# --- MCP side ------------------------------------------------------------------------------

INSTRUCTIONS = """\
You control a real robot. Its safety rules are enforced by this server, not by you:
- Motion is limited in speed and duration and always ends by itself; call `move` again to keep
  going. People with the RC transmitter, gamepad or web joystick override you.
- If anything looks unsafe, call `emergency_stop`. Only a person can release it; while it is
  active nothing moves and nothing is switched on.
- `stop` ends the current motion. Call `get_robot_state` to see the e-stop, sensors, their health
  (`sensor_health.problems` names sensors that fail or stopped reporting) and limits.
"""


def _is_loopback(host):
    if host == 'localhost':
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def build_server(bridge):
    """MCPServer with the tools enabled in bridge.tools."""
    from mcp.server.mcpserver import MCPServer
    from mcp.server.mcpserver.exceptions import ToolError
    from mcp.types import ToolAnnotations

    async def audit(ctx, call_next):
        """Every tool call is audited, also those refused by the schema or for an unknown tool."""
        if ctx.method != 'tools/call':
            return await call_next(ctx)
        params = ctx.params if isinstance(ctx.params, dict) else {}
        tool, args = params.get('name'), params.get('arguments') or {}
        try:
            result = await call_next(ctx)
        except Exception as e:
            bridge.audit(tool, args, False, f'{type(e).__name__}: {e}')
            raise
        res = result if isinstance(result, dict) else {}
        content = res.get('content') or [{}]
        bridge.audit(tool, args, not res.get('isError', False), str(content[0].get('text', ''))[:500])
        return result

    server = MCPServer(name='xpi-blocks robot', instructions=INSTRUCTIONS, middleware=[audit])

    def call(tool, args, fn):
        """Rate limit and run. A refusal becomes a tool error the model sees."""
        try:
            bridge.check_rate(tool)
            return fn()
        except Refused as e:
            raise ToolError(str(e))

    read_only = ToolAnnotations(read_only_hint=True, destructive_hint=False, open_world_hint=False)
    acts = ToolAnnotations(read_only_hint=False, destructive_hint=False, open_world_hint=False)
    physical = ToolAnnotations(read_only_hint=False, destructive_hint=True, open_world_hint=True)

    def get_robot_state() -> str:
        """Emergency-stop state, the drive input in control, sensor readings, the last scene
        description, the motion limits and the tools you have. JSON."""
        return call('get_robot_state', {}, lambda: json.dumps(bridge.state(), indent=1))

    async def look(question: Annotated[str, Field(max_length=500, description=(
            'What to look for, e.g. "Is there a person?". Empty: describe the scene.'))] = '') -> str:
        """Ask the camera's vision model what is in front of the robot. Takes a few seconds."""
        event = call('look', {'question': question}, lambda: bridge.look_start(question))
        deadline = time.monotonic() + bridge.look_timeout
        while not event.is_set() and time.monotonic() < deadline:
            await asyncio.sleep(0.1)
        if not event.is_set():
            raise ToolError(f'No answer from the vision model within {bridge.look_timeout:.0f} s.')
        return bridge.scene

    def move(linear: Annotated[float, Field(description='Forward speed in m/s (negative: backwards).')],
             angular: Annotated[float, Field(description='Turn rate in rad/s, positive = left.')] = 0.0,
             duration: Annotated[float, Field(ge=0, description='Seconds; the robot stops after it.')] = 1.0,
             ) -> str:
        """Drive the robot, then stop. Speed and duration are clamped to the robot's limits (see
        get_robot_state); a new move replaces the current one. Refused during an emergency stop."""
        args = {'linear': linear, 'angular': angular, 'duration': duration}
        return call('move', args, lambda: bridge.move(linear, angular, duration))

    def set_relay(relay_id: Annotated[int, Field(ge=0, le=15)], on: bool) -> str:
        """Switch a relay (fan, light, pump...) on or off. Only some relays are allowed."""
        return call('set_relay', {'relay_id': relay_id, 'on': on}, lambda: bridge.set_relay(relay_id, on))

    def set_led_effect(effect: Annotated[str, Field(pattern=r'^[a-z0-9_]{1,40}$', description=(
            'e.g. solid, blink, rainbow_cycle, fire, breathe, larson_scanner, police'))]) -> str:
        """Set the LED strip animation."""
        return call('set_led_effect', {'effect': effect}, lambda: bridge.set_led_effect(effect))

    def say(text: Annotated[str, Field(min_length=1, max_length=300)]) -> str:
        """Say a sentence out loud through the robot's speaker."""
        return call('say', {'text': text}, lambda: bridge.say(text))

    def set_analog_voltage(voltage: Annotated[float, Field(ge=0, description='Volts')]) -> str:
        """Set the DAC output voltage (0 to the robot's max_dac_voltage)."""
        return call('set_analog_voltage', {'voltage': voltage}, lambda: bridge.set_analog_voltage(voltage))

    def stop() -> str:
        """Stop moving now."""
        return call('stop', {}, bridge.stop)

    def emergency_stop(reason: Annotated[str, Field(max_length=200)] = '') -> str:
        """Engage the emergency stop: everything stops and stays stopped until a person releases
        it. Use it whenever something looks unsafe."""
        return call('emergency_stop', {'reason': reason}, lambda: bridge.emergency_stop(reason))

    tools = {
        'get_robot_state': (get_robot_state, read_only),
        'look': (look, read_only),
        'move': (move, physical),
        'set_relay': (set_relay, physical),
        'set_led_effect': (set_led_effect, acts),
        'say': (say, acts),
        'set_analog_voltage': (set_analog_voltage, physical),
        'stop': (stop, ToolAnnotations(read_only_hint=False, destructive_hint=False, idempotent_hint=True)),
        'emergency_stop': (emergency_stop, ToolAnnotations(read_only_hint=False, destructive_hint=False,
                                                           idempotent_hint=True)),
    }
    assert set(tools) == set(ALL_TOOLS)
    for name in bridge.tools:
        fn, annotations = tools[name]
        server.add_tool(fn, name=name, annotations=annotations)

    @server.resource('robot://state', name='robot_state', mime_type='application/json',
                     description='Emergency stop, sensors, limits and tools (same as get_robot_state).')
    def state_resource() -> str:
        return json.dumps(bridge.state())

    return server


class BearerAuth:
    """ASGI middleware: every HTTP request needs 'Authorization: Bearer <token>'."""

    def __init__(self, app, token):
        self.app, self.token = app, token.encode()

    async def __call__(self, scope, receive, send):
        if scope['type'] == 'http':
            headers = dict(scope.get('headers') or [])
            given = headers.get(b'authorization', b'')
            if not (given.startswith(b'Bearer ') and hmac.compare_digest(given[7:].strip(), self.token)):
                await send({'type': 'http.response.start', 'status': 401,
                            'headers': [(b'content-type', b'text/plain'),
                                        (b'www-authenticate', b'Bearer')]})
                await send({'type': 'http.response.body', 'body': b'unauthorized\n'})
                return
        await self.app(scope, receive, send)


def http_app(server, host, token, allowed_hosts=()):
    """The Streamable HTTP app; wrapped in BearerAuth when a token is set."""
    from mcp.server.transport_security import TransportSecuritySettings
    security = None
    if not _is_loopback(host):
        # DNS-rebinding protection checks the Host header; with a bearer token a browser page
        # cannot call the server anyway, so the allowlist is optional.
        security = TransportSecuritySettings(enable_dns_rebinding_protection=bool(allowed_hosts),
                                             allowed_hosts=list(allowed_hosts))
    app = server.streamable_http_app(host=host, transport_security=security)
    return BearerAuth(app, token) if token else app


def main(args=None):
    rclpy.init(args=args)
    bridge = RobotBridge()
    p = lambda name: bridge.get_parameter(name).value  # noqa: E731
    transport, host, port = p('transport'), p('host'), int(p('port'))
    token = p('auth_token') or os.environ.get('XPI_MCP_TOKEN', '')
    error = None
    if transport not in ('stdio', 'http'):
        error = f"transport must be 'stdio' or 'http', not {transport!r}"
    elif transport == 'http' and not _is_loopback(host) and len(token) < 16:
        error = (f'refusing to serve on {host} without a bearer token of 16+ characters: set auth_token '
                 'or XPI_MCP_TOKEN (e.g. `openssl rand -hex 24`), or keep host 127.0.0.1')
    if error:
        bridge.get_logger().fatal(error)
        bridge.destroy_node()
        rclpy.try_shutdown()
        return

    # ROS callbacks run in their own thread; the MCP transport owns the main thread.
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(bridge)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    server = build_server(bridge)
    try:
        if transport == 'stdio':
            bridge.get_logger().info('MCP server on stdio')
            asyncio.run(server.run_stdio_async())
        else:
            import uvicorn
            app = http_app(server, host, token, [h for h in p('allowed_hosts') if h])
            bridge.get_logger().info(f'MCP server on http://{host}:{port}/mcp'
                                     + (' (bearer token required)' if token else ''))
            uvicorn.run(app, host=host, port=port, log_level='warning')
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop()
        executor.shutdown()        # stop spinning before tearing the node down
        spinner.join(timeout=2.0)
        bridge.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
