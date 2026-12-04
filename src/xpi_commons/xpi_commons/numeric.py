"""Safe numbers from messages.

``max(lo, min(hi, x))`` is not a safe clamp: with ``x = NaN`` it returns ``lo`` or ``hi``
depending on the argument order (``max(0.0, min(1.0, nan))`` is 1.0, full output) or NaN
itself, and ``int(nan)`` raises. Use ``clamp_finite`` for every value that reaches hardware.
"""
import math


def finite_or_none(value):
    """``value`` as a float, or None when it is not a finite number (NaN, +-inf, not a number)."""
    try:
        x = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return x if math.isfinite(x) else None


def clamp_finite(value, lo, hi, default=None):
    """``value`` clamped to [lo, hi]; ``default`` when it is not a finite number.

    ``default=None`` lets the caller drop the message (keep the last good output); pass a safe
    value (stop, 0 V) to act on bad input instead.
    """
    x = finite_or_none(value)
    if x is None:
        return default
    if lo > hi:
        raise ValueError(f'clamp_finite: lo ({lo}) > hi ({hi})')
    return lo if x < lo else hi if x > hi else x
