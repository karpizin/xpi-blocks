"""A node logger that also counts warnings and errors, for the sensor diagnostics.

rclpy identifies the call site of a log call (for ``throttle_duration_sec``, ``once`` and its
"one severity per call site" rule) by walking the stack to the first frame outside rclpy. A
wrapper would become that call site for every message, so this file adds itself to rclpy's
list of internal callers, which rclpy keeps open for third parties: the frame of the node's own
log call is found as before.

This module must stay small and only wrap the logger: every frame in it is skipped.
"""
import os

try:
    from rclpy.impl import rcutils_logger as _rcutils_logger
except ImportError:          # tests run on a stub without rclpy.impl
    _rcutils_logger = None

if _rcutils_logger is not None and hasattr(_rcutils_logger, '_internal_callers'):
    _here = os.path.realpath(__file__)
    if _here not in _rcutils_logger._internal_callers:
        _rcutils_logger._internal_callers.append(_here)


class CountingLogger:
    """Delegates to the node's logger; calls on_problem(level, message) for warnings and worse."""

    def __init__(self, logger, on_problem):
        self._logger = logger
        self._on_problem = on_problem

    def warning(self, message, **kwargs):
        self._on_problem('warn', message)
        return self._logger.warning(message, **kwargs)

    def warn(self, message, **kwargs):
        self._on_problem('warn', message)
        return self._logger.warning(message, **kwargs)

    def error(self, message, **kwargs):
        self._on_problem('error', message)
        return self._logger.error(message, **kwargs)

    def fatal(self, message, **kwargs):
        self._on_problem('error', message)
        return self._logger.fatal(message, **kwargs)

    def __getattr__(self, name):           # info, debug, get_child, set_level, ...
        return getattr(self._logger, name)
