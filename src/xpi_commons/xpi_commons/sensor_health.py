"""Health of a sensor node and threshold alerts, without ROS (see sensor_node.SensorNode).

SensorHealth watches what a node publishes and what it logs:
* OK     data keeps coming;
* WARN   data comes, but the node logged warnings/errors in the last ``WARN_WINDOW`` seconds
         (failed reads, CRC errors, an obstructed sensor ...);
* ERROR  no data for longer than the stale time (``stale_timeout``, or 3x the usual interval,
         at least 3 s), or none at all ``STARTUP_GRACE`` s after start; or a broken alert setup.
Event-driven nodes (a PIR, a button) publish only on change: they are never stale.

Threshold: ``above``/``below`` with hysteresis. Above 1000 with hysteresis 50: on when the value
goes over 1000, off again below 950.
"""
import collections
import math
import statistics

OK, WARN, ERROR = 0, 1, 2
LEVEL_NAMES = {OK: 'OK', WARN: 'WARN', ERROR: 'ERROR'}
WARN_WINDOW = 10.0           # s: warnings this recent make the status WARN
STARTUP_GRACE = 15.0         # s: first data may take a while (SCD4x 5 s, PMS5003 fan spin-up)
MIN_STALE = 3.0              # s
VALUE_FIELDS = ('data', 'temperature', 'relative_humidity', 'fluid_pressure', 'illuminance',
                'range')
# fields that describe a value rather than being one (Temperature.variance, Range limits ...)
METADATA_FIELDS = {'header', 'variance', 'radiation_type', 'field_of_view', 'min_range', 'max_range'}


def split_source(source):
    """'battery_state.percentage' -> ('battery_state', 'percentage'); 'co2' -> ('co2', None).

    ROS topic names cannot contain a dot, so a dot always starts the field name.
    """
    topic, _, field = str(source).strip().partition('.')
    return topic, (field or None)


def value_field(msg_type, field=None):
    """The numeric field an alert reads from this message type (or checks ``field``), or None."""
    names = set(getattr(msg_type, '_fields_and_field_types', None) or ())   # rclpy message classes
    if not names and hasattr(msg_type, 'get_fields_and_field_types'):
        names = set(msg_type.get_fields_and_field_types())
    if field is not None:
        return field if field in names else None
    values = names - METADATA_FIELDS
    if len(values) == 1 and next(iter(values)) in VALUE_FIELDS:
        return next(iter(values))
    return None          # several values (BatteryState: voltage, percentage, temperature ...)


def topic_matches(topic, source):
    """'co2' matches '~/co2', '/scd4x/co2' and 'co2'; '~/co2' only '~/co2'."""
    if not source:
        return False
    if topic == source:
        return True
    if '/' in source:
        return False
    return topic.endswith('/' + source)


class Threshold:
    def __init__(self, above=math.nan, below=math.nan, hysteresis=0.0):
        above, below, hysteresis = float(above), float(below), float(hysteresis)
        if math.isnan(above) and math.isnan(below):
            raise ValueError('an alert needs alert_above and/or alert_below')
        if hysteresis < 0 or not math.isfinite(hysteresis):
            raise ValueError(f'alert_hysteresis must be >= 0, got {hysteresis}')
        if not math.isnan(above) and not math.isnan(below) and below >= above:
            raise ValueError(f'alert_below ({below}) must be lower than alert_above ({above}): '
                             'the alert is on outside the range [below, above]')
        self.above, self.below, self.hysteresis = above, below, hysteresis
        self.high = self.low = False

    @property
    def active(self):
        return self.high or self.low

    def update(self, value):
        """New value -> alert state. NaN leaves the state as it is; +/-inf (REP 117: no target
        within range / too close) counts as beyond every limit on its side."""
        value = float(value)
        if math.isnan(value):
            return self.active
        if not math.isnan(self.above):
            self.high = value > self.above if not self.high else value >= self.above - self.hysteresis
        if not math.isnan(self.below):
            self.low = value < self.below if not self.low else value <= self.below + self.hysteresis
        return self.active

    def describe(self):
        parts = []
        if not math.isnan(self.above):
            parts.append(f'> {self.above:g}')
        if not math.isnan(self.below):
            parts.append(f'< {self.below:g}')
        return ' or '.join(parts)


class SensorHealth:
    def __init__(self, now, stale_timeout=0.0, event_driven=False):
        self.start = now
        self.stale_timeout = float(stale_timeout)
        self.event_driven = event_driven
        self.times = {}                      # topic -> deque of publish times
        self.counts = collections.Counter()
        self.last_data = None
        self.problems = collections.deque()  # times of warnings/errors (WARN_WINDOW)
        self.problem_total = 0
        self.last_problem = None
        self.config_error = None

    def on_publish(self, topic, now):
        self.times.setdefault(topic, collections.deque(maxlen=20)).append(now)
        self.counts[topic] += 1
        self.last_data = now

    def on_problem(self, level, message, now):
        self.problems.append(now)
        self.problem_total += 1
        self.last_problem = f'[{level}] {message}'

    def rate(self, topic):
        t = self.times.get(topic)
        if not t or len(t) < 2 or t[-1] <= t[0]:
            return 0.0
        return (len(t) - 1) / (t[-1] - t[0])

    def usual_interval(self):
        """Median interval of the most frequent topic, or None."""
        if not self.counts:
            return None
        t = self.times[self.counts.most_common(1)[0][0]]
        if len(t) < 3:
            return None
        return statistics.median(b - a for a, b in zip(t, list(t)[1:]))

    def stale_time(self):
        if self.stale_timeout > 0:
            return self.stale_timeout
        interval = self.usual_interval()
        return max(MIN_STALE, 3 * interval) if interval else STARTUP_GRACE

    def status(self, now):
        """(level, message)."""
        while self.problems and now - self.problems[0] > WARN_WINDOW:
            self.problems.popleft()
        if self.config_error:
            return ERROR, self.config_error
        if self.last_data is None:
            if not self.event_driven and now - self.start > max(STARTUP_GRACE, self.stale_timeout):
                return ERROR, f'no data since start ({now - self.start:.0f} s)'
            if self.problems:
                return WARN, f'{len(self.problems)} warning(s) before the first data: {self.last_problem}'
            return OK, 'waiting for events' if self.event_driven else 'starting'
        age = now - self.last_data
        if not self.event_driven and age > self.stale_time():
            return ERROR, f'no data for {age:.1f} s'
        if self.problems:
            return WARN, f'{len(self.problems)} warning(s) in the last {WARN_WINDOW:g} s: {self.last_problem}'
        return OK, 'ok'

    def values(self, now):
        out = [(f'rate {topic}', f'{self.rate(topic):.2f} Hz') for topic in sorted(self.times)]
        out.append(('last data', 'never' if self.last_data is None else f'{now - self.last_data:.1f} s ago'))
        out.append(('warnings and errors', str(self.problem_total)))
        if self.last_problem:
            out.append(('last warning', self.last_problem))
        return out
