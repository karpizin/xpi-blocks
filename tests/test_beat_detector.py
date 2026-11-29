"""beat_detector: audio is read in its own thread, not in a timer of the executor."""
import importlib
import sys
import time
import types

import numpy as np


def _fake_pyaudio(hop_reads):
    mod = types.ModuleType('pyaudio')
    mod.paFloat32 = 1

    class Stream:
        def read(self, n, exception_on_overflow=False):
            hop_reads.append(n)
            time.sleep(0.005)                    # like a real blocking read of one hop
            loud = len(hop_reads) % 20 == 0      # a "beat" every 20 hops
            return (np.full(n, 0.5 if loud else 0.001, dtype=np.float32)).tobytes()

        def stop_stream(self):
            pass

        def close(self):
            pass

    class PyAudio:
        def open(self, **_kw):
            return Stream()

        def terminate(self):
            pass

    mod.PyAudio = PyAudio
    return mod


def test_reads_in_thread_and_detects_energy_beats(ros, monkeypatch):
    reads = []
    monkeypatch.setitem(sys.modules, 'pyaudio', _fake_pyaudio(reads))
    monkeypatch.setitem(sys.modules, 'aubio', None)      # energy fallback
    mod = importlib.reload(importlib.import_module('xpi_audio.beat_detector_node'))
    node = mod.BeatDetectorNode()
    try:
        assert not node.timers_, 'no timer: the executor must not block on audio'
        end = time.monotonic() + 2.0
        pub = next(p for p in node.publishers_ if p.topic == '/audio/is_beat')
        while time.monotonic() < end and not pub.messages:
            time.sleep(0.01)
        assert reads and pub.messages
    finally:
        node.destroy_node()
    assert not node._thread.is_alive()
