"""Spectrum bands for an LED equalizer (beat_detector_node -> /audio/spectrum). No audio
library needed: numpy only."""
import numpy as np


def spectrum_bands(samples, rate, n_bands, fmin=60.0, fmax=None):
    """Level of `n_bands` log-spaced frequency bands (dB of the mean power, Hann window), from
    fmin to fmax (default: Nyquist, at most 16 kHz). Bands too narrow to hold an FFT bin take the
    bin at their centre."""
    samples = np.asarray(samples, dtype=np.float64)
    n = len(samples)
    if n < 16 or n_bands < 1:
        return np.full(max(0, n_bands), -120.0)
    fmax = min(fmax or rate / 2.0, rate / 2.0, 16000.0)
    power = np.abs(np.fft.rfft(samples * np.hanning(n))) ** 2 / n
    freqs = np.fft.rfftfreq(n, 1.0 / rate)
    edges = np.geomspace(fmin, fmax, n_bands + 1)
    out = np.empty(n_bands)
    for i in range(n_bands):
        sel = power[(freqs >= edges[i]) & (freqs < edges[i + 1])]
        if sel.size == 0:
            centre = np.sqrt(edges[i] * edges[i + 1])
            sel = power[[int(np.argmin(np.abs(freqs - centre)))]]
        out[i] = 10.0 * np.log10(np.mean(sel) + 1e-12)
    return out


class AutoGain:
    """dB levels to 0..1 for a display: the loudest band of the last seconds is 1, `range_db`
    below it is 0. The reference follows a louder sound at once and a quieter one slowly, so the
    bars use the display whether the music is loud or soft."""

    def __init__(self, range_db=45.0, decay_db_per_s=6.0, floor_db=-70.0):
        self.range_db, self.decay, self.floor = range_db, decay_db_per_s, floor_db
        self.ref = None

    def __call__(self, levels_db, dt):
        top = float(np.max(levels_db))
        if self.ref is None or top > self.ref:
            self.ref = top
        else:
            self.ref = max(top, self.ref - self.decay * dt)
        ref = max(self.ref, self.floor + self.range_db)     # silence stays dark
        return np.clip((np.asarray(levels_db) - (ref - self.range_db)) / self.range_db, 0.0, 1.0)
