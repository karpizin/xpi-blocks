"""Effects for LED matrices: they draw in x / y (self.width x self.height, reading order, y = 0
at the top) instead of along the strip. On a plain strip they still run, as a 1-row matrix."""
import math
import random
import time

from .base import hsv_to_rgb
from .font import FONT_HEIGHT, render

TEXT_SPEED = 15.0      # px/s of scrolling text at speed 1.0
WHITE = (255, 255, 255)


class Matrix2DEffectsMixin:

    # ----------------------------------------------------------------------------- helpers
    def set_xy(self, x, y, color):
        if 0 <= x < self.width and 0 <= y < self.height:
            self.pixels[y * self.width + x] = color

    def _blit(self, cols, x0, y0, color, rows):
        """Draw font columns (bit y = row) with their left edge at x0."""
        for i, bits in enumerate(cols):
            x = x0 + i
            if 0 <= x < self.width and bits:
                for y in range(rows):
                    if bits >> y & 1:
                        self.set_xy(x, y0 + y, color)

    # ----------------------------------------------------------------------------- fire
    def effect_fire_2d(self, speed=1.0):
        """Fire2012 in every column: heat rises from the bottom row and cools on the way up.
        Shape from fire_cooling / fire_sparking, like fire_2012."""
        w, h = self.width, self.height
        heat = getattr(self, '_heat2d', None)
        if heat is None or len(heat) != w or len(heat[0]) != h:
            heat = self._heat2d = [[0] * h for _ in range(w)]
        cool = int(self.fire_cooling * 20 / h) + 2   # stronger than fire_2012: dark above the flames
        for x, col in enumerate(heat):
            for i in range(h):
                col[i] = max(0, col[i] - random.randint(0, cool))
            for i in range(h - 1, 1, -1):
                col[i] = (col[i - 1] + 2 * col[i - 2]) // 3
            if random.randint(0, 255) < self.fire_sparking:
                y = random.randint(0, min(1, h - 1))
                col[y] = min(255, col[y] + random.randint(160, 255))
        for x, col in enumerate(heat):
            for i in range(h):
                self.set_xy(x, h - 1 - i, self._heat_to_color(col[i]))

    # ----------------------------------------------------------------------------- plasma
    def effect_plasma_2d(self, speed=1.0):
        """Flowing rainbow plasma: a sum of sine waves over x, y and the distance from the centre."""
        t = self.t
        cx, cy = (self.width - 1) / 2.0, (self.height - 1) / 2.0
        for y in range(self.height):
            for x in range(self.width):
                v = (math.sin(x / 4.0 + t) + math.sin(y / 3.0 + 1.3 * t)
                     + math.sin((x + y) / 5.0 + 0.7 * t)
                     + math.sin(math.hypot(x - cx, y - cy) / 2.0 - 1.5 * t))
                self.set_xy(x, y, hsv_to_rgb((v / 8.0 + 0.5 + 0.05 * t) % 1.0, 1.0, 1.0))

    # ----------------------------------------------------------------------------- rain
    def effect_rain_2d(self, speed=1.0):
        """Digital rain: drops fall down the columns at their own speed, pale heads, green tails."""
        w, h = self.width, self.height
        drops = getattr(self, '_rain2d', None)
        if drops is None or len(drops) != w:
            drops = self._rain2d = [[] for _ in range(w)]
        self.fade_to_black(45)
        self.pixels = [(r // 2, g, b // 2) for r, g, b in self.pixels]
        for x, col in enumerate(drops):
            if random.random() < 0.04 and len(col) < 2:
                col.append([0.0, random.uniform(0.25, 0.8)])
            alive = []
            for d in col:
                d[0] += d[1]
                if d[0] < h:
                    self.set_xy(x, int(d[0]), (170, 255, 170))
                    alive.append(d)
            col[:] = alive

    # ----------------------------------------------------------------------------- text
    def effect_text_scroll(self, color=WHITE, speed=1.0):
        """`self.text` (the driver's ~/set_text) in the 5x7 font: centred when it fits, else
        scrolling right to left at 15 px/s x speed. Colour black (the default) shows white."""
        self.clear()
        cols = self._text_columns(self.text, '5x7')
        if not cols:
            return
        color = color if any(color) else WHITE
        rows = FONT_HEIGHT['5x7']
        y0 = max(0, (self.height - rows) // 2)
        if len(cols) <= self.width:
            self._blit(cols, (self.width - len(cols)) // 2, y0, color, rows)
            return
        period = len(cols) + self.width              # enters on the right, leaves on the left
        offset = int(self.t * TEXT_SPEED) % period
        self._blit(cols, self.width - offset, y0, color, rows)

    def _text_columns(self, text, font):
        cache = getattr(self, '_text_cache', None)
        if cache is None or cache[0] != (text, font):
            cache = self._text_cache = ((text, font), render(text or '', font))
        return cache[1]

    # ----------------------------------------------------------------------------- equalizer
    def effect_equalizer(self, speed=1.0):
        """Spectrum bars from `self.spectrum` (bands 0..1, the driver's spectrum_topic): bars rise
        at once and fall slowly, a peak dot falls slower still. Green, yellow near the top, red at it."""
        w, h = self.width, self.height
        bands = self.spectrum or []
        levels = getattr(self, '_eq', None)
        if levels is None or len(levels[0]) != w:
            levels = self._eq = ([0.0] * w, [0.0] * w)
        bars, peaks = levels
        for x in range(w):
            target = 0.0
            if bands:
                target = bands[min(len(bands) - 1, x * len(bands) // w)]
                target = 0.0 if not math.isfinite(target) else min(1.0, max(0.0, target))
            bars[x] = target if target > bars[x] else max(0.0, bars[x] - 0.06)
            peaks[x] = bars[x] if bars[x] >= peaks[x] else max(0.0, peaks[x] - 0.015)
        self.clear()
        for x in range(w):
            n = int(round(bars[x] * h))
            for i in range(n):
                frac = (i + 1) / h
                c = (0, 255, 0) if frac <= 0.6 else ((255, 200, 0) if frac <= 0.85 else (255, 0, 0))
                self.set_xy(x, h - 1 - i, c)
            p = int(round(peaks[x] * h)) - 1
            if p >= n and peaks[x] > 0.02:            # above a falling bar
                self.set_xy(x, h - 1 - p, WHITE)

    # ----------------------------------------------------------------------------- clock
    def effect_clock(self, color=WHITE, speed=1.0):
        """Local time HH:MM in the 3x5 digits (one line from 17 px wide, two lines HH / MM from
        11 px high, else the 5x7 font scrolling); the colon blinks once a second."""
        self.clear()
        color = color if any(color) else WHITE
        now = self.wall_clock()
        hh, mm = '%02d' % now.tm_hour, '%02d' % now.tm_min
        colon = (self.t % 1.0) < 0.5
        line = render(hh + (':' if colon else ' ') + mm, '3x5')
        if len(line) <= self.width and self.height >= 5:
            self._blit(line, (self.width - len(line)) // 2, (self.height - 5) // 2, color, 5)
        elif self.height >= 11 and self.width >= 7:
            top, bottom = render(hh, '3x5'), render(mm, '3x5')
            y0 = (self.height - 11) // 2
            self._blit(top, (self.width - len(top)) // 2, y0, color, 5)
            self._blit(bottom, (self.width - len(bottom)) // 2, y0 + 6, color, 5)
        else:
            saved = self.text
            self.text = f'{hh}:{mm}'
            self.effect_text_scroll(color=color)
            self.text = saved

    def wall_clock(self):
        """Local time (tests replace it)."""
        return time.localtime()
