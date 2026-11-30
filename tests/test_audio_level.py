"""audio_level_node: starts (sample_rate is declared), measures, fails loudly without audio."""
import sys
import types

import numpy as np
import pytest


def _fake_sounddevice(fail=None):
    mod = types.ModuleType('sounddevice')

    class InputStream:
        def __init__(self, samplerate, blocksize, callback, **_kw):
            if fail:
                raise fail
            self.samplerate, self.blocksize, self.callback = samplerate, blocksize, callback
            mod.last = self

        def start(self):
            pass

        def stop(self):
            pass

        def close(self):
            pass

    mod.InputStream = InputStream
    return mod


def _pub(node, topic):
    return next(p for p in node.publishers_ if p.topic == topic)


def test_starts_with_declared_rate_and_measures(ros, monkeypatch):
    sd = _fake_sounddevice()
    monkeypatch.setitem(sys.modules, 'sounddevice', sd)
    from xpi_sensors.audio_level_node import AudioLevelNode
    ros.OVERRIDES.update({'sample_rate': 48000, 'block_size': 4800})
    node = AudioLevelNode()
    assert (sd.last.samplerate, sd.last.blocksize) == (48000, 4800)
    sd.last.callback(np.full((4800, 1), 0.5, dtype=np.float32), 4800, None, None)
    assert _pub(node, '~/rms').messages[-1].data == pytest.approx(0.5)
    assert _pub(node, '~/db').messages[-1].data == pytest.approx(20 * np.log10(0.5))
    node.destroy_node()


def test_default_rate(ros, monkeypatch):
    sd = _fake_sounddevice()
    monkeypatch.setitem(sys.modules, 'sounddevice', sd)
    from xpi_sensors.audio_level_node import AudioLevelNode
    AudioLevelNode().destroy_node()
    assert sd.last.samplerate == 16000


def test_no_audio_device_is_fatal(ros, monkeypatch):
    from xpi_commons.hardware import HardwareUnavailableError
    monkeypatch.setitem(sys.modules, 'sounddevice', _fake_sounddevice(fail=OSError('PortAudio library not found')))
    from xpi_sensors.audio_level_node import AudioLevelNode
    with pytest.raises(HardwareUnavailableError):
        AudioLevelNode()


def test_mock_mode_needs_no_sounddevice(ros, monkeypatch):
    monkeypatch.setitem(sys.modules, 'sounddevice', None)    # import would fail
    from xpi_sensors.audio_level_node import AudioLevelNode
    ros.OVERRIDES.update({'mock_hardware': True})
    node = AudioLevelNode()
    node.tick(3)
    assert _pub(node, '~/db').messages
    node.destroy_node()
