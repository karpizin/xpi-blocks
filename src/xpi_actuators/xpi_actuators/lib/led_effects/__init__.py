import inspect
import math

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

# |speed| above this is clamped: no effect needs more (the BPM effects take ~60..200), and a
# huge value made the frame-stepping effects loop for seconds per frame.
MAX_SPEED = 1000.0


class LedEffects(EffectBase, BasicEffectsMixin, RainbowEffectsMixin, ChaseEffectsMixin, SparkleEffectsMixin, PhysicsEffectsMixin, MeditativeEffectsMixin, RhythmicEffectsMixin, ReactiveEffectsMixin, UtilityEffectsMixin, PaletteEffectsMixin, SpecialEffectsMixin, IndicationEffectsMixin, ExtraEffectsMixin):
    def __init__(self, num_pixels):
        super().__init__(num_pixels)

    def update(self, effect_name, color, speed):
        """
        Main update loop.
        effect_name: str
        color: tuple (r,g,b)
        speed: float

        A NaN / infinite speed or colour channel would reach int() inside the effects and raise
        on every frame, stopping the driver's timer: speed falls back to 0 (still) and a channel
        to 0. Callers should not send those, but one bad message must not kill the strip.
        """
        speed = max(-MAX_SPEED, min(MAX_SPEED, _finite(speed)))
        color = _pixel(color)
        method_name = f"effect_{effect_name}"
        if self.has_effect(effect_name):
            method = getattr(self, method_name)
            sig = inspect.signature(method)
            params = sig.parameters
            
            kwargs = {}
            if 'color' in params:
                kwargs['color'] = color
            if 'speed' in params:
                kwargs['speed'] = speed
                
            method(**kwargs)
        else:
            # Fallback to solid color if effect not found
            self.effect_solid(color)

        # Every effect's output as (r, g, b) ints in 0..255: a float or an out-of-range value
        # from one effect would otherwise reach the driver (rpi_ws281x packs it into garbage bits).
        self.pixels = [_pixel(p) for p in self.pixels]
        return self.pixels

    @classmethod
    def effect_names(cls):
        """Sorted names of every effect."""
        return sorted(n[len('effect_'):] for n in dir(cls) if n.startswith('effect_'))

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
