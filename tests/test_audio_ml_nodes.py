"""Audio nodes with heavy ML models and a microphone, on fakes: yamnet_node (TFLite),
whisper_stt_node (faster-whisper, PyAudio), audio_analyzer_node (sounddevice + an LLM)."""
import hashlib
import json
import sys
import zipfile
import threading
import time
import types

import numpy as np
import pytest
from std_msgs.msg import Float32


def pub(node, suffix):
    return next(p for p in node.publishers_ if p.topic.endswith(suffix))


# --- YAMNet -----------------------------------------------------------------------------------

class FakeInterpreter:
    """tflite_runtime Interpreter: returns the scores the test sets."""
    scores = np.zeros(4, dtype=np.float32)
    created = []

    def __init__(self, model_path):
        self.model_path = model_path
        self.tensor = None
        FakeInterpreter.created.append(self)

    def allocate_tensors(self):
        pass

    def get_input_details(self):
        return [{'index': 0}]

    def get_output_details(self):
        return [{'index': 1}]

    def set_tensor(self, index, value):
        assert index == 0 and value.dtype == np.float32 and value.ndim == 1
        self.tensor = value

    def invoke(self):
        pass

    def get_tensor(self, index):
        return np.array([FakeInterpreter.scores])


class FakeInputStream:
    fail = False

    def __init__(self, **kw):
        if FakeInputStream.fail:
            raise OSError('no audio device')
        self.kw = kw
        self.started = self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True


LABELS = ['Speech', 'Dog', 'Bark', 'Music']


def model_bytes(labels=LABELS):
    """A stand-in .tflite: some bytes with the label list packed as TFLite metadata does
    (a zip at the end of the file)."""
    import io
    buf = io.BytesIO()
    buf.write(b'\x1c\x00\x00\x00TFL3' + b'\x00' * 64)
    with zipfile.ZipFile(buf, 'a') as z:
        if labels is not None:
            z.writestr('yamnet_label_list.txt', '\n'.join(labels) + '\n')
    return buf.getvalue()


@pytest.fixture
def yamnet(ros, monkeypatch, tmp_path):
    tflite = types.ModuleType('tflite_runtime')
    interp = types.ModuleType('tflite_runtime.interpreter')
    interp.Interpreter = FakeInterpreter
    tflite.interpreter = interp
    monkeypatch.setitem(sys.modules, 'tflite_runtime', tflite)
    monkeypatch.setitem(sys.modules, 'tflite_runtime.interpreter', interp)
    monkeypatch.setitem(sys.modules, 'sounddevice', types.SimpleNamespace(InputStream=FakeInputStream))
    monkeypatch.delitem(sys.modules, 'xpi_sensors.yamnet_node', raising=False)
    import xpi_sensors.yamnet_node as mod
    downloads = []
    monkeypatch.setattr(mod.urllib.request, 'urlretrieve', lambda url, path: downloads.append(url))
    model = tmp_path / 'yamnet.tflite'
    model.write_bytes(model_bytes())
    FakeInputStream.fail = False
    FakeInterpreter.created.clear()

    def make(**params):
        ros.OVERRIDES.update(dict(model_path=str(model), model_sha256=hashlib.sha256(
            model.read_bytes()).hexdigest() if model.exists() else ''), **params)
        return mod, mod.YamnetNode(), downloads
    return make


def test_yamnet_publishes_top_classes(yamnet):
    _, node, downloads = yamnet(threshold=0.3)
    assert downloads == []                                   # model and labels present: no download
    assert node.stream.started and node.stream.kw['samplerate'] == 16000
    FakeInterpreter.scores = np.array([0.1, 0.8, 0.5, 0.2], dtype=np.float32)
    node.audio_callback(np.zeros((15600, 1), dtype=np.float32), 15600, None, None)
    assert pub(node, '/detections').messages[-1].data == 'Dog'
    raw = json.loads(pub(node, '/raw_detections').messages[-1].data)
    assert [r['class'] for r in raw] == ['Dog', 'Bark']      # above the threshold, best first
    assert raw[0]['score'] == pytest.approx(0.8)


def test_yamnet_quiet_scene_publishes_nothing(yamnet):
    _, node, _ = yamnet(threshold=0.9)
    FakeInterpreter.scores = np.array([0.2, 0.3, 0.1, 0.4], dtype=np.float32)
    node.audio_callback(np.zeros((15600, 1), dtype=np.float32), 15600, None, None)
    assert pub(node, '/detections').messages == []


def test_yamnet_class_map_shorter_than_the_model(yamnet):
    _, node, _ = yamnet(threshold=0.1)
    FakeInterpreter.scores = np.array([0.2, 0.1, 0.1, 0.1, 0.9], dtype=np.float32)   # class 4 unknown
    node.audio_callback(np.zeros((15600, 1), dtype=np.float32), 15600, None, None)
    assert pub(node, '/detections').messages[-1].data == 'Speech'


def test_yamnet_official_model_by_default():
    import xpi_sensors.yamnet_node as mod
    assert mod.MODEL_URL.startswith('https://storage.googleapis.com/mediapipe-models/audio_classifier/yamnet/')
    assert '/1/' in mod.MODEL_URL                      # a pinned version, not 'latest'
    assert len(mod.MODEL_SHA256) == 64 and int(mod.MODEL_SHA256, 16) >= 0


def test_yamnet_labels_come_from_the_model(yamnet):
    _, node, downloads = yamnet()
    assert node.classes == LABELS and downloads == []


def test_yamnet_own_model_with_a_class_map(yamnet, tmp_path):
    (tmp_path / 'yamnet.tflite').write_bytes(model_bytes(labels=None))
    (tmp_path / 'yamnet_class_map.csv').write_text('index,mid,display_name\n0,/m/a,Siren\n1,/m/b,Cat\n')
    _, node, _ = yamnet(model_sha256='')
    assert node.classes == ['Siren', 'Cat']


def test_yamnet_own_model_without_labels(yamnet, tmp_path):
    (tmp_path / 'yamnet.tflite').write_bytes(model_bytes(labels=None))
    with pytest.raises(ValueError, match='no packed labels'):
        yamnet(model_sha256='')


def test_yamnet_downloads_and_checks_the_model(yamnet, tmp_path, monkeypatch):
    good = model_bytes()
    (tmp_path / 'yamnet.tflite').unlink()
    import xpi_sensors.yamnet_node as mod
    got = []

    def fetch(url, path):
        got.append(url)
        with open(path, 'wb') as f:
            f.write(good)
    monkeypatch.setattr(mod.urllib.request, 'urlretrieve', fetch)
    _, node, _ = yamnet(model_url='https://example.test/yamnet.tflite',
                        model_sha256=hashlib.sha256(good).hexdigest())
    assert got == ['https://example.test/yamnet.tflite']
    assert node.classes == LABELS
    assert not (tmp_path / 'yamnet.tflite.part').exists()


def test_yamnet_refuses_a_download_with_the_wrong_hash(yamnet, tmp_path, monkeypatch):
    (tmp_path / 'yamnet.tflite').unlink()
    import xpi_sensors.yamnet_node as mod
    monkeypatch.setattr(mod.urllib.request, 'urlretrieve',
                        lambda url, path: open(path, 'wb').write(b'tampered'))
    with pytest.raises(ValueError, match='expected SHA-256'):
        yamnet(model_sha256='0' * 64)
    assert list(tmp_path.iterdir()) == []                 # nothing left behind to be used later


def test_yamnet_refuses_an_old_unofficial_download(yamnet, tmp_path):
    with pytest.raises(ValueError, match='Delete it'):
        yamnet(model_sha256='0' * 64)                     # the cached file is another model


def test_yamnet_without_audio_device_shuts_down(yamnet, monkeypatch):
    FakeInputStream.fail = True
    mod, node, _ = yamnet()
    assert node.stream is None
    captured = {}
    monkeypatch.setattr(mod, 'run_node', lambda cls, args, cleanup=None: captured.update(cleanup=cleanup))
    mod.main()
    captured['cleanup'](node)            # used to raise AttributeError: no stream


# --- Whisper ----------------------------------------------------------------------------------

class FakeStream:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.closed = threading.Event()

    def read(self, n, exception_on_overflow=False):
        if self.closed.is_set():
            raise OSError('Stream closed')
        if not self.chunks:
            time.sleep(0.005)
            return np.zeros(n, dtype=np.float32).tobytes()
        return self.chunks.pop(0)

    def stop_stream(self):
        self.closed.set()

    def close(self):
        self.closed.set()


class FakePyAudio:
    paFloat32 = 1
    chunks = []

    def __init__(self):
        self.terminated = False

    def open(self, **kw):
        self.stream = FakeStream(FakePyAudio.chunks)
        return self.stream

    def terminate(self):
        self.terminated = True


class FakeWhisper:
    calls = []
    text = 'hello robot'

    def __init__(self, size, device='cpu', compute_type='int8'):
        self.size = size

    def transcribe(self, audio, beam_size=5):
        FakeWhisper.calls.append(len(audio))
        seg = [types.SimpleNamespace(text=w) for w in FakeWhisper.text.split()]
        return iter(seg), types.SimpleNamespace(language='en')


@pytest.fixture
def whisper(ros, monkeypatch):
    monkeypatch.setitem(sys.modules, 'pyaudio', types.SimpleNamespace(PyAudio=FakePyAudio, paFloat32=1))
    monkeypatch.setitem(sys.modules, 'faster_whisper', types.SimpleNamespace(WhisperModel=FakeWhisper))
    monkeypatch.delitem(sys.modules, 'xpi_audio.whisper_stt_node', raising=False)
    import xpi_audio.whisper_stt_node as mod
    FakeWhisper.calls.clear()
    FakeWhisper.text = 'hello robot'
    FakePyAudio.chunks = []
    nodes = []

    def make(**params):
        ros.OVERRIDES.update(params)
        node = mod.WhisperSttNode()
        nodes.append(node)
        return node
    yield make
    for n in nodes:
        if not n.destroyed:
            n.destroy_node()


def loud(n=1024):
    return (0.2 * np.sin(np.arange(n) / 5.0)).astype(np.float32)


def test_whisper_transcribes_after_silence(whisper):
    node = whisper(energy_threshold=0.01, silence_duration=1.0)
    node._stop.set()                                  # drive handle_chunk by hand
    quiet = np.zeros(1024, dtype=np.float32)
    node.handle_chunk(quiet, now=0.0)
    assert not node.is_recording
    node.handle_chunk(loud(), now=0.1)
    node.handle_chunk(loud(), now=0.2)
    node.handle_chunk(quiet, now=0.7)                 # a pause shorter than silence_duration
    assert FakeWhisper.calls == []
    node.handle_chunk(quiet, now=1.3)                 # 1.1 s of quiet: transcribe
    assert FakeWhisper.calls == [4 * 1024]
    assert pub(node, '/text').messages[-1].data == 'hello robot'
    assert not node.is_recording and node.audio_buffer == []


def test_whisper_empty_text_is_not_published(whisper):
    node = whisper()
    node._stop.set()
    FakeWhisper.text = ''
    node.handle_chunk(loud(), now=0.0)
    node.handle_chunk(np.zeros(1024, dtype=np.float32), now=2.0)
    assert FakeWhisper.calls and pub(node, '/text').messages == []


def test_whisper_thread_listens_and_stops(whisper):
    FakePyAudio.chunks = [loud().tobytes()] * 3
    node = whisper(silence_duration=0.05)
    deadline = time.monotonic() + 3.0
    while not pub(node, '/text').messages and time.monotonic() < deadline:
        time.sleep(0.01)
    assert pub(node, '/text').messages[-1].data == 'hello robot'
    node.destroy_node()
    assert not node.thread.is_alive()                 # used to run until rclpy shut down
    assert node.p.terminated


def test_whisper_capture_errors_are_throttled(ros, whisper):
    node = whisper()
    node.stream.closed.set()                          # every read fails now
    time.sleep(0.3)
    errors = [r for r in ros.LOG if 'Audio capture error' in r['msg']]
    assert 1 <= len(errors) <= 2                      # not thousands of lines a second
    node.destroy_node()
    assert not node.thread.is_alive()


# --- Audio analyzer (LLM) ---------------------------------------------------------------------

class FakeLlm:
    reply = 'Category: Animal | Detail: A dog barking | Urgency: Low | Action: Ignore'

    def __init__(self):
        self.calls = []

    def get_model_name(self):
        return 'fake-model'

    def generate(self, prompt, media_data=None, mime_type=None):
        self.calls.append((mime_type, media_data))
        return FakeLlm.reply, {}


@pytest.fixture
def analyzer(ros, monkeypatch):
    recorded = []
    release = threading.Event()        # the "recording" lasts until the test releases it
    release.set()
    sd = types.SimpleNamespace(
        rec=lambda frames, samplerate, channels: recorded.append(frames) or np.zeros((frames, 1), np.float32),
        wait=lambda: release.wait(5.0))
    monkeypatch.setitem(sys.modules, 'sounddevice', sd)
    monkeypatch.delitem(sys.modules, 'xpi_llm.audio_analyzer_node', raising=False)
    import xpi_llm.audio_analyzer_node as mod
    llm = FakeLlm()
    monkeypatch.setattr(mod, 'llm_client_factory', lambda provider, api_key='', model='': llm)

    def make(**params):
        ros.OVERRIDES.update(params)
        node = mod.AudioPatternAnalyzer()
        node.release = release
        return node, llm, recorded
    yield make
    release.set()


def _wait(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        time.sleep(0.01)
    return cond()


def test_analyzer_records_and_classifies(analyzer):
    node, llm, recorded = analyzer(db_threshold=-30.0, record_duration=2.0, sample_rate=8000)
    node.db_sub.callback(Float32(data=-40.0))               # below the threshold
    assert recorded == []
    node.db_sub.callback(Float32(data=-10.0))
    assert _wait(lambda: pub(node, '/summary').messages)
    assert recorded == [16000]
    mime, wav_bytes = llm.calls[0]
    assert mime == 'audio/wav' and wav_bytes[:4] == b'RIFF'
    assert pub(node, '/classification').messages[-1].data == 'Animal'
    assert pub(node, '/summary').messages[-1].data == FakeLlm.reply


def test_analyzer_one_recording_per_sound(analyzer, monkeypatch):
    """A burst of loud dB messages used to start a recording for each one: is_recording was set
    by the recording thread, which had not run yet when the next message came."""
    import xpi_llm.audio_analyzer_node as mod
    pending = []

    class LateThread:                 # starts only when the test says so
        def __init__(self, target, daemon=None):
            pending.append(target)

        def start(self):
            pass
    monkeypatch.setattr(mod.threading, 'Thread', LateThread)
    node, llm, recorded = analyzer(cooldown=0.0)
    for _ in range(10):
        node.db_sub.callback(Float32(data=0.0))
    assert len(pending) == 1
    pending[0]()
    assert len(recorded) == 1 and not node.is_recording


def test_analyzer_cooldown_and_free_text_reply(analyzer):
    node, llm, recorded = analyzer(cooldown=60.0)
    FakeLlm.reply = 'Probably rain on the roof'
    try:
        node.db_sub.callback(Float32(data=0.0))
        assert _wait(lambda: not node.is_recording and llm.calls)
        node.db_sub.callback(Float32(data=0.0))            # within the cooldown
        time.sleep(0.05)
        assert len(recorded) == 1
        assert pub(node, '/classification').messages[-1].data == 'Probably rain on the roof'
    finally:
        FakeLlm.reply = 'Category: Animal | Detail: A dog barking | Urgency: Low | Action: Ignore'


def test_analyzer_llm_error_is_logged_and_recovers(ros, analyzer):
    node, llm, _ = analyzer(cooldown=0.0)

    def boom(*a, **k):
        raise RuntimeError('quota exceeded')
    llm.generate = boom
    node.db_sub.callback(Float32(data=0.0))
    assert _wait(lambda: any('quota exceeded' in r['msg'] for r in ros.LOG))
    assert _wait(lambda: not node.is_recording)
    assert pub(node, '/summary').messages == []
