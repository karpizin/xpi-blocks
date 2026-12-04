"""A synthetic "song" for trying the audio-reactive LED effects without a microphone.

``SyntheticAudio(bpm, bands).step(now)`` returns ``(beat, bands)``: ``beat`` is the intensity 0..1
when a beat falls in this step (else None), ``bands`` the spectrum 0..1, low to high, in the
format of beat_detector_node's /audio/spectrum. Kick on every beat (stronger on the first of
four), a hi-hat on the off-beats, a slowly moving melody in the mids. Deterministic for a seed.
"""
import math
import random

MIN_BPM, MAX_BPM = 30.0, 300.0


class SyntheticAudio:

    def __init__(self, bpm=120.0, bands=16, seed=1):
        self.bpm = 120.0
        self.set_bpm(bpm)
        if not 1 <= int(bands) <= 128:
            raise ValueError(f'bands must be 1..128, not {bands}')
        self.bands = int(bands)
        self._rng = random.Random(seed)
        self._start = None
        self._beat_index = -1

    def set_bpm(self, bpm):
        bpm = float(bpm)
        if not math.isfinite(bpm):
            raise ValueError(f'bpm must be a number, not {bpm}')
        self.bpm = min(MAX_BPM, max(MIN_BPM, bpm))

    def step(self, now):
        if self._start is None:
            self._start = now
        period = 60.0 / self.bpm
        t = now - self._start
        index = int(t // period)
        phase = (t % period) / period                    # 0 at the beat .. 1 just before the next
        beat = None
        if index != self._beat_index:
            self._beat_index = index
            beat = 1.0 if index % 4 == 0 else 0.7
        kick = math.exp(-phase * 6.0) * (1.0 if index % 4 == 0 else 0.75)
        hat = math.exp(-abs(phase - 0.5) * 18.0)
        bands = []
        n = self.bands
        for i in range(n):
            x = i / max(1, n - 1)                       # 0 = lowest band, 1 = highest
            low = kick * max(0.0, 1.0 - x * 3.0)
            melody = 0.45 * (0.5 + 0.5 * math.sin(t * 1.3 + x * 9.0)) * math.exp(-((x - 0.45) / 0.25) ** 2)
            high = hat * 0.6 * max(0.0, (x - 0.6) / 0.4)
            noise = 0.06 * self._rng.random()
            bands.append(min(1.0, low + melody + high + noise))
        return beat, bands
