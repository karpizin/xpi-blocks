
MORSE = {'S': '...', 'O': '---', 'X': '-..-', 'P': '.--.', 'I': '..'}
MORSE_UNIT = 0.2   # s at speed 1.0


def morse_timeline(text):
    """[(on, units)] of a word: dot 1, dash 3, gap 1 inside a letter, 3 between letters, 7
    after the word (before it repeats)."""
    out = []
    for li, letter in enumerate(text):
        for si, sym in enumerate(MORSE[letter]):
            out.append((True, 1 if sym == '.' else 3))
            if si < len(MORSE[letter]) - 1:
                out.append((False, 1))
        out.append((False, 3 if li < len(text) - 1 else 7))
    return out


class IndicationEffectsMixin:
    def effect_double_blink(self, color=(255, 100, 0), speed=1.0):
        # speed: cycle frequency
        t = (self.t) % 2.0
        if 0.0 < t < 0.2 or 0.4 < t < 0.6:
            self.fill(color)
        else:
            self.clear()

    def effect_sos(self, color=(255, 0, 0), speed=1.0):
        # ... --- ... with standard Morse timing, 0.2 s per unit at speed 1.0 (6.8 s per cycle)
        if self._morse_on('SOS', self.t):
            self.fill(color)
        else:
            self.clear()

    def effect_fast_blink(self, color=(255, 255, 255), speed=5.0):
        if (self.t) % 1 < 0.5:
            self.fill(color)
        else:
            self.clear()
            
    def effect_status_pulse(self, color=(0, 255, 0), speed=1.0):
        # Short blip every second
        if (self.t) % 1.0 < 0.1:
            self.fill(color)
        else:
            self.clear()

    def _morse_on(self, text, t):
        timeline = morse_timeline(text)
        total = sum(u for _, u in timeline)
        pos = (t / MORSE_UNIT) % total
        for on, units in timeline:
            if pos < units:
                return on
            pos -= units
        return False
