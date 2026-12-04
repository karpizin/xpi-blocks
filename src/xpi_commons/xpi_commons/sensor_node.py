"""Base class for sensor nodes: ``/diagnostics`` and a threshold alert, with no code in the node.

A node derived from SensorNode instead of rclpy's Node gets:

* **Diagnostics** on ``/diagnostics`` (diagnostic_msgs/DiagnosticArray, every
  ``diagnostics_period`` s): OK / WARN / ERROR from what the node publishes and logs (see
  sensor_health.SensorHealth), the rate of each topic, the time since the last data, the number
  of warnings and errors and the last one. Shown by ``rqt_robot_monitor``; mcp_server_node passes
  it on to the model.
* **A threshold alert**: ``alert_source`` names one of the node's topics (``co2``,
  ``temperature``, ``~/range`` ...), ``alert_above`` / ``alert_below`` / ``alert_hysteresis`` the
  limits; ``topic.field`` picks a field (``battery_state.percentage``). ``~/alert`` (std_msgs/Bool) is published with every value of that topic, so it can
  switch a relay or act as a cmd_vel_mux safety input.

Parameters (declared before the node's own):
    diagnostics (bool, true), diagnostics_period (float, 1.0 s),
    stale_timeout (float, 0 = 3x the usual interval, at least 3 s),
    alert_source (string, '' = no alert), alert_above (float, NaN = none),
    alert_below (float, NaN = none), alert_hysteresis (float, 0.0)

``DIAGNOSTICS_EVENT_DRIVEN = True`` in a node class: it publishes only on change (a PIR, a
button), so silence is not an error.
"""
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from std_msgs.msg import Bool

from xpi_commons.log_counter import CountingLogger
from xpi_commons.sensor_health import (LEVEL_NAMES, SensorHealth, Threshold, split_source,
                                       topic_matches, value_field)

ALERT_TOPIC = '~/alert'
DIAGNOSTICS_TOPIC = '/diagnostics'
# declared by the sensor nodes themselves (not all have it): only read here when present
MOCK_PARAMETER = 'mock_hardware'


class SensorNode(Node):
    DIAGNOSTICS_EVENT_DRIVEN = False

    def __init__(self, node_name, **kwargs):
        self._xpi_ready = False
        super().__init__(node_name, **kwargs)
        self._xpi_logger = CountingLogger(super().get_logger(), self._on_problem)
        self.declare_parameter('diagnostics', True)
        self.declare_parameter('diagnostics_period', 1.0)
        self.declare_parameter('stale_timeout', 0.0)
        self.declare_parameter('alert_source', '')
        self.declare_parameter('alert_above', math.nan)
        self.declare_parameter('alert_below', math.nan)
        self.declare_parameter('alert_hysteresis', 0.0)

        period = float(self.get_parameter('diagnostics_period').value)
        stale = float(self.get_parameter('stale_timeout').value)
        if period <= 0 or stale < 0:
            raise ValueError('diagnostics_period must be > 0 and stale_timeout >= 0')
        self._health = SensorHealth(time.monotonic(), stale, self.DIAGNOSTICS_EVENT_DRIVEN)

        self._alert_source = str(self.get_parameter('alert_source').value).strip()
        self._alert_match, self._alert_wanted_field = split_source(self._alert_source)
        self._threshold = None
        self._alert_topic = None
        self._alert_field = None
        self._alert_value = None
        self._alert_pub = None
        if self._alert_source:
            self._threshold = Threshold(self.get_parameter('alert_above').value,
                                        self.get_parameter('alert_below').value,
                                        self.get_parameter('alert_hysteresis').value)
            self._alert_pub = super().create_publisher(Bool, ALERT_TOPIC, 10)
            self.create_timer(2.0, self._check_alert_source)

        self._diag_pub = None
        if self.get_parameter('diagnostics').value:
            self._diag_pub = super().create_publisher(DiagnosticArray, DIAGNOSTICS_TOPIC, 10)
            self.create_timer(period, self.publish_diagnostics)
        self._xpi_ready = True

    def expect_data_every(self, seconds):
        """A node that publishes rarely (a duty-cycled sensor) states its interval, so the
        diagnostics do not call it stale in between. An explicit stale_timeout wins."""
        if float(self.get_parameter('stale_timeout').value) <= 0:
            self._health.stale_timeout = float(seconds)

    # --- hooks -------------------------------------------------------------------------------
    def get_logger(self):
        logger = getattr(self, '_xpi_logger', None)
        return logger if logger is not None else super().get_logger()

    def create_publisher(self, msg_type, topic, *args, **kwargs):
        pub = super().create_publisher(msg_type, topic, *args, **kwargs)
        if not self._xpi_ready:
            return pub
        alert = topic_matches(topic, self._alert_match)
        if alert:
            if self._alert_topic is not None:
                raise ValueError(f"alert_source '{self._alert_source}' matches both "
                                 f"{self._alert_topic} and {topic}: give the full name, e.g. '{topic}'")
            field = value_field(msg_type, self._alert_wanted_field)
            if field is None and self._alert_wanted_field:
                raise ValueError(f"alert_source '{self._alert_source}': {msg_type.__name__} on {topic} "
                                 f"has no field '{self._alert_wanted_field}'")
            if field is None:
                raise ValueError(f"alert_source '{self._alert_source}': {topic} carries "
                                 f'{msg_type.__name__}, which has no single value to compare '
                                 f"(name a field: '{self._alert_match}.<field>')")
            self._alert_topic, self._alert_field = topic, field
        original = pub.publish

        def publish(msg, _original=original, _topic=topic, _alert=alert):
            _original(msg)
            self._health.on_publish(_topic, time.monotonic())
            if _alert:
                self._on_alert_value(msg)
        pub.publish = publish
        return pub

    def _on_problem(self, level, message):
        if getattr(self, '_health', None) is not None:
            self._health.on_problem(level, message, time.monotonic())

    # --- alert -------------------------------------------------------------------------------
    def _check_alert_source(self):
        if self._alert_topic is None and self._health.config_error is None:
            internal = (DIAGNOSTICS_TOPIC, '/parameter_events', '/rosout')
            topics = sorted(t for t in (getattr(p, 'topic_name', '') for p in self.publishers)
                            if t and t not in internal and not t.endswith('/alert'))
            self._health.config_error = (f"alert_source '{self._alert_source}' matches none of "
                                         f"this node's topics ({', '.join(topics)})")
            super().get_logger().error(self._health.config_error)

    def _on_alert_value(self, msg):
        value = getattr(msg, self._alert_field)
        try:
            value = float(value)
        except (TypeError, ValueError):
            return
        was = self._threshold.active
        active = self._threshold.update(value)
        self._alert_value = value
        self._alert_pub.publish(Bool(data=active))
        if active != was:
            state = 'ON' if active else 'off'
            super().get_logger().info(f'alert {state}: {self._alert_topic} = {value:g} '
                                      f'(limit {self._threshold.describe()})')

    # --- diagnostics -------------------------------------------------------------------------
    def extra_diagnostics(self):
        """Override to add device-specific state: (level, message, [(key, value), ...]) or None.

        The status takes the higher of the two levels (OK / WARN / ERROR); the message starts
        with this one and the values are listed first."""
        return None

    def diagnostic_status(self, now=None):
        now = time.monotonic() if now is None else now
        level, message = self._health.status(now)
        extra = self.extra_diagnostics()
        extra_values = []
        if extra is not None:
            x_level, x_message, extra_values = extra
            message = x_message if message in ('ok', 'starting') else f'{x_message}; {message}'
            level = max(level, x_level)
        mock = False
        try:
            mock = self.has_parameter(MOCK_PARAMETER) and bool(self.get_parameter(MOCK_PARAMETER).value)
        except Exception:      # noqa: BLE001 - parameter of another type
            pass
        if mock:
            message += ' (mock hardware)'
        st = DiagnosticStatus()
        st.level = bytes([level]) if isinstance(DiagnosticStatus().level, bytes) else level
        st.name = self.get_fully_qualified_name().lstrip('/')
        st.hardware_id = st.name
        st.message = message
        values = list(extra_values) + self._health.values(now)
        if self._threshold is not None:
            values.append(('alert', f"{'ON' if self._threshold.active else 'off'} "
                                    f'({self._alert_topic or self._alert_source} '
                                    f'{self._threshold.describe()}, last {self._alert_value})'))
        st.values = [KeyValue(key=k, value=v) for k, v in values]
        return st, LEVEL_NAMES[level]

    def publish_diagnostics(self):
        if self._diag_pub is None:
            return
        st, _ = self.diagnostic_status()
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self._diag_pub.publish(arr)
