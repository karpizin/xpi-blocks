
def wheel(pos):
    """Generate rainbow colors across 0-255 positions."""
    if pos < 85:
        return (pos * 3, 255 - pos * 3, 0)
    elif pos < 170:
        pos -= 85
        return (255 - pos * 3, 0, pos * 3)
    else:
        pos -= 170
        return (0, pos * 3, 255 - pos * 3)

def hsv_to_rgb(h, s, v):
    """Convert HSV (0-1, 0-1, 0-1) to RGB (0-255, 0-255, 0-255)."""
    if s == 0.0:
        return (int(v*255), int(v*255), int(v*255))
    i = int(h*6.0)
    f = (h*6.0) - i
    p, q, t = v*(1.0 - s), v*(1.0 - s*f), v*(1.0 - s*(1.0-f))
    p, q, t = int(p*255), int(q*255), int(t*255)
    v = int(v*255)
    i %= 6
    if i == 0:
        return (v, t, p)
    if i == 1:
        return (q, v, p)
    if i == 2:
        return (p, v, t)
    if i == 3:
        return (p, q, v)
    if i == 4:
        return (t, p, v)
    return (v, p, q)

class EffectBase:
    def __init__(self, num_pixels):
        self.num_pixels = num_pixels
        self.pixels = [(0, 0, 0)] * num_pixels
        self.step = 0
        self.t = 0.0             # animation time (s), advanced by update() at `speed` x real time
        self.last_update = 0.0   # self.t when the effect started
        self.level = 1.0         # 0..1 for level effects (battery_charge)
        self.fire_cooling = 55   # fire_2012: how fast the flames cool (higher = shorter flames)
        self.fire_sparking = 120 # fire_2012: chance of a new spark per tick, out of 255

        # State variables for effects
        self.pos = 0
        self.direction = 1
        self.color_idx = 0
        self.fade_val = 0
        self.balls = [] 
        
        # Audio / Beat state
        self.beat_triggered = False
        self.beat_intensity = 0.0

    def clear(self):
        self.pixels = [(0, 0, 0)] * self.num_pixels

    def set_pixel(self, i, color):
        if 0 <= i < self.num_pixels:
            self.pixels[i] = color

    def bounce_pos(self, step):
        """Position going 0..n-1 and back (a single pixel stays at 0)."""
        period = self.num_pixels * 2 - 2
        if period <= 0:
            return 0
        pos = int(step) % period
        return period - pos if pos >= self.num_pixels else pos

    def fill(self, color):
        self.pixels = [color] * self.num_pixels

    def fade_to_black(self, scale=10):
        """Dim every pixel by scale/255 of its value. Each call takes at least 1 off a lit
        channel, so a fade always reaches black, but dim colours are not cut off: before, any
        channel at 10 or below went black at the first call."""
        scale = max(0, min(255, int(scale)))
        if scale == 0:
            return
        keep = 255 - scale

        def dim(v):
            n = v * keep // 255
            return n if n < v else max(0, v - 1)
        self.pixels = [(dim(r), dim(g), dim(b)) for r, g, b in self.pixels]

    def reset_state(self):
        """Call this when changing effects to clear internal counters."""
        self.step = 0
        self.t = 0.0
        self.last_update = 0.0
        self.__dict__.pop('_drops', None)
        self.clear()

    def trigger_beat(self, intensity=1.0):
        """Called by the ROS2 node when an audio beat is detected."""
        self.beat_triggered = True
        self.beat_intensity = intensity
