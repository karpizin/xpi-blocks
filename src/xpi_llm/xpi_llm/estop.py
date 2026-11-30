"""Emergency-stop state for the LLM nodes.

While cmd_vel_mux_node reports the stop as active the LLM tools refuse anything that moves or
powers something, and a move in progress is stopped. When the mux is not running the state is
unknown and treated as "not active": nothing that goes through the mux can move then anyway,
and the LLM is told the state is unknown.
"""
from xpi_commons.estop import DEFAULT_ESTOP_TOPIC, EstopMonitor

__all__ = ['DEFAULT_ESTOP_TOPIC', 'EstopMonitor', 'REFUSAL']

REFUSAL = ('Emergency stop is active: the robot will not move or switch anything on. '
           'A person has to release it (cmd_vel_mux_node ~/release_estop).')
