"""Emergency-stop state for the LLM nodes.

cmd_vel_mux_node publishes ``~/estop_active`` (std_msgs/Bool, latched). While it is true the
LLM tools refuse anything that moves or powers something, and a move in progress is stopped.
When the mux is not running the state is unknown and treated as "not active": nothing that
goes through the mux can move then anyway, and the LLM is told the state is unknown.
"""
import threading

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

DEFAULT_ESTOP_TOPIC = '/cmd_vel_mux_node/estop_active'

REFUSAL = ('Emergency stop is active: the robot will not move or switch anything on. '
           'A person has to release it (cmd_vel_mux_node ~/release_estop).')


class EstopMonitor:

    def __init__(self, node, topic=DEFAULT_ESTOP_TOPIC, on_activate=None):
        self._lock = threading.Lock()
        self._active = False
        self._known = False
        self._on_activate = on_activate
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._sub = node.create_subscription(Bool, topic, self._callback, qos)

    def _callback(self, msg):
        with self._lock:
            was = self._active
            self._active = bool(msg.data)
            self._known = True
        if self._active and not was and self._on_activate:
            self._on_activate()

    @property
    def active(self):
        with self._lock:
            return self._active

    @property
    def known(self):
        with self._lock:
            return self._known

    def describe(self):
        if not self.known:
            return 'unknown (cmd_vel_mux not running)'
        return 'ACTIVE' if self.active else 'released'
