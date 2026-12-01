"""Presence from a motion detector (PIR, Doppler radar): motion that stays "present" for a hold time.

A motion sensor's output is high only while something moves (or for the module's own delay);
a person sitting still at a desk drops it to low within seconds. ``~/presence`` stays true until
there has been no motion for ``hold_time`` seconds, which is what lights, alarms and "is
anyone here" logic want.

Against false triggers (RCWL-0516 radars react to fans, rain, vibration; PIRs to warm air),
``trigger_count`` motion onsets within ``trigger_window`` seconds can be required before presence
turns on. Once on, any motion keeps it on.

``~/presence`` is published on change, latched (transient local), so a node that starts later
gets the current state at once.
"""
import math
import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


class PresenceTracker:
    def __init__(self, hold_time=30.0, trigger_count=1, trigger_window=10.0):
        if hold_time < 0 or trigger_count < 1 or trigger_window <= 0:
            raise ValueError('hold_time must be >= 0, trigger_count >= 1, trigger_window > 0')
        self.hold_time, self.trigger_count, self.trigger_window = hold_time, int(trigger_count), trigger_window
        self.present = False
        self.motion = False
        self.last_motion = -math.inf
        self.onsets = []
        self.since = None                    # when presence turned on

    def update(self, now, motion):
        """Feed a sample; returns True when ``present`` changed."""
        if motion:
            if not self.motion:
                self.onsets = [t for t in self.onsets if now - t <= self.trigger_window] + [now]
            self.last_motion = now
        self.motion = bool(motion)
        was = self.present
        if not self.present:
            if motion and len(self.onsets) >= self.trigger_count:
                self.present, self.since = True, now
        elif not motion and now - self.last_motion >= self.hold_time:
            self.present, self.onsets = False, []
        return self.present != was


class PresenceOutput:
    """Presence publisher (``~/presence``) driven by a PresenceTracker; logs the transitions."""

    def __init__(self, node, topic, hold_time, trigger_count, trigger_window, clock=time.monotonic):
        self.node, self.clock = node, clock
        self.tracker = PresenceTracker(hold_time, trigger_count, trigger_window)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = node.create_publisher(Bool, topic, latched)
        self.pub.publish(Bool(data=False))

    def update(self, motion):
        t = self.tracker
        now = self.clock()
        start = t.since
        if t.update(now, motion):
            self.pub.publish(Bool(data=t.present))
            if t.present:
                self.node.get_logger().info('presence: someone is here')
            else:
                self.node.get_logger().info(
                    f'presence: nobody for {t.hold_time:g} s (was present {now - start:.0f} s)')
        return t.present
