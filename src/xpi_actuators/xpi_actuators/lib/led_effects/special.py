import random
import math

class SpecialEffectsMixin:
    def effect_matrix(self, speed=1.0):
        # Green digital rain: drops start at LED 0 and run along the strip, one LED per tick
        # (some every second tick), a pale head and a green tail that fades behind them
        drops = self.__dict__.setdefault('_drops', [])
        self.fade_to_black(40)
        for i in range(self.num_pixels):          # the tail turns green as it fades
            r, g, b = self.pixels[i]
            self.pixels[i] = (r // 2, g, b // 2)
        if random.random() < 0.12 and len(drops) < max(1, self.num_pixels // 4):
            drops.append([0.0, random.choice((0.5, 1.0))])
        alive = []
        for d in drops:
            d[0] += d[1]
            i = int(d[0])
            if i < self.num_pixels:
                self.set_pixel(i, (170, 255, 170))
                alive.append(d)
        drops[:] = alive

    def effect_dna(self, speed=2.0):
        # Two intertwining sine waves
        t = self.t
        self.clear()
        for i in range(self.num_pixels):
            # Wave 1 (Blue)
            w1 = math.sin(i * 0.5 + t)
            if w1 > 0.8:
                self.set_pixel(i, (0, 0, 255))
            
            # Wave 2 (Red)
            w2 = math.sin(i * 0.5 + t + math.pi)
            if w2 > 0.8:
                self.set_pixel(i, (255, 0, 0))

    def effect_radar(self, color=(0, 255, 0), speed=10.0):
        # Sweeping beam with tail
        self.step += speed
        pos = int(self.step) % self.num_pixels
        self.fade_to_black(100)
        self.set_pixel(pos, color)

    def effect_tv_static(self, speed=1.0):
        # Black/White/Grey noise
        for i in range(self.num_pixels):
            val = random.randint(0, 255)
            # Thresholding for contrast
            if val > 200:
                self.set_pixel(i, (255, 255, 255))
            elif val > 100:
                self.set_pixel(i, (100, 100, 100))
            else:
                self.set_pixel(i, (0, 0, 0))

    def effect_heartbeat(self, color=(255, 0, 0), speed=1.0):
        # ECG P-QRS-T wave traveling
        self.step += speed * 2
        pos = int(self.step) % self.num_pixels
        self.clear()
        
        # Draw the pulse shape
        # QRS complex (the sharp peak)
        def dim(k):                      # the whole colour, not just its red channel
            return tuple(int(c * k) for c in color)
        self.set_pixel(pos, color)
        self.set_pixel((pos-1)%self.num_pixels, dim(0.5))
        # P and T waves (small bumps)
        self.set_pixel((pos-5)%self.num_pixels, dim(0.2))
        self.set_pixel((pos+3)%self.num_pixels, dim(0.2))

    def effect_morse_code(self, color=(255, 255, 255), speed=1.0):
        # "XPI" (-..- .--. ..) with standard Morse timing (dashes were as short as dots before)
        if self._morse_on('XPI', self.t):
            self.fill(color)
        else:
            self.clear()

    def effect_off(self):
        self.clear()