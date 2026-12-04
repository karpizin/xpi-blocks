import inspect
import math
import time

from .base import EffectBase
from .basic import BasicEffectsMixin
from .rainbows import RainbowEffectsMixin
from .chases import ChaseEffectsMixin
from .sparkles import SparkleEffectsMixin
from .physics import PhysicsEffectsMixin
from .meditative import MeditativeEffectsMixin
from .rhythmic import RhythmicEffectsMixin
from .reactive import ReactiveEffectsMixin
from .utility import UtilityEffectsMixin
from .palettes import PaletteEffectsMixin
from .special import SpecialEffectsMixin
from .indication import IndicationEffectsMixin
from .extra import ExtraEffectsMixin
from .matrix2d import Matrix2DEffectsMixin

# Speed is a multiplier of the animation clock: 1.0 = the effect's normal pace, 2.0 twice as
# fast, 0 = frozen, negative = backwards (the moving effects run the other way, the time-based
# ones play back). |speed| above MAX_SPEED is clamped.
MAX_SPEED = 100.0

# Effects whose frame is a pure function of the animation time (self.t): drawn once per output
# frame. Every other effect keeps state between frames (positions, fades, random sparks, heat)
# and advances in fixed ticks of 1/TICK_HZ animation seconds, as many per output frame as time
# has passed. So the pace no longer depends on the driver's update_rate; TICK_HZ = 30, the old
# default rate, keeps the look the effects were tuned for.
TICK_HZ = 30.0
MAX_TICKS_PER_FRAME = 16         # a stalled frame does not trigger a burst of catch-up ticks
MAX_FRAME_DT = 0.25              # s: longer gaps (paused process) count as this much
TIME_EFFECTS = frozenset('''
    alternating ambulance aurora_borealis aurora_fast battery_charge beat_blink beat_pulse
    beat_strobe blink bpm_snake breathe calm_ocean center_out_beat color_switch disco_strobe dna
    double_blink energy_bar error_alert fade_in fade_out fast_blink heartbeat_bpm lava metronome
    morning_mist morse_code off plasma police rainbow_breathe rainbow_strobe rhythmic_alternating
    rhythmic_bounce rhythmic_chase rhythmic_fade rhythmic_rainbow side_to_side solid sos
    starry_night static_rainbow status_pulse strobe sunny_forest traffic_light vu_meter_beat
    water zen_pulse
    plasma_2d text_scroll clock
'''.split())


class LedEffects(EffectBase, BasicEffectsMixin, RainbowEffectsMixin, ChaseEffectsMixin, SparkleEffectsMixin, PhysicsEffectsMixin, MeditativeEffectsMixin, RhythmicEffectsMixin, ReactiveEffectsMixin, UtilityEffectsMixin, PaletteEffectsMixin, SpecialEffectsMixin, IndicationEffectsMixin, ExtraEffectsMixin, Matrix2DEffectsMixin):
    def __init__(self, num_pixels, width=None, height=None):
        """width x height: the matrix the pixels form in reading order (the 2D effects draw on
        it); default a 1-row matrix, i.e. the strip."""
        super().__init__(num_pixels)
        if width is None or height is None:
            width, height = num_pixels, 1
        if width * height != num_pixels:
            raise ValueError(f'{width} x {height} is not {num_pixels} pixels')
        self.width, self.height = width, height
        self.text = ''          # text_scroll
        self.spectrum = None    # equalizer: bands 0..1, None = no audio
        self._last_now = None
        self._tick_acc = 0.0
        self._fresh = True
        self._params = {}

    def reset_state(self):
        super().reset_state()
        for state in ('_rain2d', '_eq'):
            self.__dict__.pop(state, None)
        self._tick_acc = 0.0
        self._fresh = True

    def update(self, effect_name, color, speed, now=None):
        """
        Draw one output frame.
        effect_name: str
        color: tuple (r,g,b)
        speed: multiplier of the animation clock (1.0 = normal)
        now: time in seconds (monotonic); default time.monotonic()

        A NaN / infinite speed or colour channel would reach int() inside the effects and raise
        on every frame, stopping the driver's timer: speed falls back to 0 (still) and a channel
        to 0. Callers should not send those, but one bad message must not kill the strip.
        """
        speed = max(-MAX_SPEED, min(MAX_SPEED, _finite(speed)))
        color = _pixel(color)
        now = time.monotonic() if now is None else now
        dt = 0.0 if self._last_now is None else min(max(now - self._last_now, 0.0), MAX_FRAME_DT)
        self._last_now = now
        self.t += dt * speed

        if not self.has_effect(effect_name):
            effect_name = 'solid'                 # unknown: the colour
        method = getattr(self, f'effect_{effect_name}')
        if effect_name in TIME_EFFECTS:
            self._call(effect_name, method, color, 1.0)
        else:
            self._tick_acc += dt * abs(speed) * TICK_HZ
            ticks = int(self._tick_acc)
            self._tick_acc -= ticks
            if ticks > MAX_TICKS_PER_FRAME:
                ticks = MAX_TICKS_PER_FRAME
            if self._fresh and ticks == 0:
                ticks = 1                          # draw the first frame even when frozen
            step = math.copysign(1.0, speed) if speed else 0.0
            for _ in range(ticks):
                self._call(effect_name, method, color, step)
        self._fresh = False

        # Every effect's output as (r, g, b) ints in 0..255: a float or an out-of-range value
        # from one effect would otherwise reach the driver (rpi_ws281x packs it into garbage bits).
        self.pixels = [_pixel(p) for p in self.pixels]
        return self.pixels

    def _call(self, name, method, color, speed):
        params = self._params.get(name)
        if params is None:                           # signature once per effect, not per frame
            params = self._params[name] = inspect.signature(method).parameters
        kwargs = {}
        if 'color' in params:
            kwargs['color'] = color
        if 'speed' in params:
            kwargs['speed'] = speed
        method(**kwargs)

    @classmethod
    def effect_names(cls):
        """Sorted names of every effect."""
        return sorted(n[len('effect_'):] for n in dir(cls)
                      if n.startswith('effect_') and n != 'effect_names')

    @classmethod
    def has_effect(cls, name):
        return isinstance(name, str) and callable(getattr(cls, f'effect_{name}', None))


def _finite(v, default=0.0):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _channel(v):
    v = _finite(v)
    return max(0, min(255, int(v)))


def _pixel(p):
    return tuple(_channel(c) for c in p[:3])
