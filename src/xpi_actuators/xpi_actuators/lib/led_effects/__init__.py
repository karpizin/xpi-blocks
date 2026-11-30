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

class LedEffects(EffectBase, BasicEffectsMixin, RainbowEffectsMixin, ChaseEffectsMixin, SparkleEffectsMixin, PhysicsEffectsMixin, MeditativeEffectsMixin, RhythmicEffectsMixin, ReactiveEffectsMixin, UtilityEffectsMixin, PaletteEffectsMixin, SpecialEffectsMixin, IndicationEffectsMixin, ExtraEffectsMixin):
    def __init__(self, num_pixels):
        super().__init__(num_pixels)

    def update(self, effect_name, color, speed):
        """
        Main update loop. 
        effect_name: str
        color: tuple (r,g,b)
        speed: float
        """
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


def _channel(v):
    v = float(v)
    return 0 if math.isnan(v) else max(0, min(255, int(v)))


def _pixel(p):
    return tuple(_channel(c) for c in p[:3])
