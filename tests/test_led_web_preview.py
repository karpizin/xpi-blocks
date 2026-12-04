"""LED simulator: the driver's ~/pixels and ~/layout, led_web_preview (web page, commands,
audio) and the synthetic test song."""
import json
import re
import shutil
import subprocess

import pytest
from std_msgs.msg import Float32, String, UInt8MultiArray

from xpi_actuators.lib.synthetic_audio import SyntheticAudio

pytest.importorskip('fastapi')
pytest.importorskip('httpx')
from starlette.testclient import TestClient  # noqa: E402
from starlette.websockets import WebSocketDisconnect  # noqa: E402

TOKEN = 'led-preview-token'
DRIVER = '/ws2812_driver_node'


def pub(node, suffix):
    return next(p for p in node.publishers_ if p.topic.endswith(suffix))


def sub(node, suffix):
    return next(s for s in node.subscriptions_ if s.topic.endswith(suffix))


@pytest.fixture
def preview(ros, monkeypatch):
    import xpi_actuators.led_web_preview_node as mod
    monkeypatch.setattr(mod.LedWebPreviewNode, 'run_server', lambda self: None)
    monkeypatch.delenv(mod.TOKEN_ENV, raising=False)

    def make(**params):
        ros.OVERRIDES.update(dict(token=TOKEN), **params)
        node = mod.LedWebPreviewNode()
        node.server_thread.join(1)
        return node
    return make


@pytest.fixture
def driver(ros):
    from xpi_actuators.ws2812_driver_node import WS2812DriverNode

    def make(**params):
        ros.OVERRIDES.update(dict(mock_hardware=True, transition_time=0.0), **params)
        return WS2812DriverNode()
    return make


# --- driver: layout and frames ----------------------------------------------------------------

def test_driver_publishes_layout(driver):
    node = driver(led_count=12)
    layout = json.loads(pub(node, '/layout').messages[-1].data)
    assert layout == {'count': 12, 'strip_type': 'ws2812', 'rgbw': False, 'matrix': None,
                      'update_rate': 30.0}
    m = driver(matrix_width=8, matrix_height=4, matrix_start='bottom_right', matrix_serpentine=False)
    layout = json.loads(pub(m, '/layout').messages[-1].data)
    assert layout['count'] == 32
    assert layout['matrix'] == {'width': 8, 'height': 4, 'start': 'bottom_right',
                                'serpentine': False, 'vertical': False}


def test_driver_frames_only_with_a_subscriber(ros, driver):
    node = driver(led_count=5, initial_effect='solid', initial_color=[255, 0, 0], preview_rate=30.0)
    pixels = pub(node, '/pixels')
    node.update_loop()
    assert pixels.messages == []                 # nobody listens: no copying of frames
    from rclpy.node import Node
    listener = Node('listener')
    listener.create_subscription(UInt8MultiArray, f'{DRIVER}/pixels', lambda m: None, 1)
    node.update_loop()
    data = bytes(pixels.messages[-1].data)
    assert len(data) == 15
    assert data == bytes(b for p in node.strip.frame for b in p)   # what the strip shows


def test_driver_preview_rate(ros, driver):
    node = driver(led_count=3, update_rate=30.0, preview_rate=10.0)
    from rclpy.node import Node
    Node('listener').create_subscription(UInt8MultiArray, f'{DRIVER}/pixels', lambda m: None, 1)
    for _ in range(30):
        node.update_loop()
    assert len(pub(node, '/pixels').messages) == 10


def test_driver_preview_off(ros, driver):
    node = driver(preview_topic='')
    assert not any(p.topic.endswith('/pixels') for p in node.publishers_)


@pytest.mark.parametrize('rate', [0.0, -1.0, float('nan')])
def test_driver_bad_preview_rate(driver, rate):
    with pytest.raises(ValueError, match='preview_rate'):
        driver(preview_rate=rate)


# --- preview node -----------------------------------------------------------------------------

def test_preview_gets_layout_effects_and_frames(ros, preview, driver):
    node = preview()
    drv = driver(led_count=6, initial_effect='solid', initial_color=[0, 0, 255])
    drv.update_loop()
    info = node.info()
    assert info['layout']['count'] == 6
    assert 'rainbow_cycle' in info['effects']
    assert node._frame == bytes((0, 0, 255) * 6)


def test_commands_reach_the_driver(ros, preview, driver):
    node = preview()
    drv = driver(led_count=4)
    assert node.handle_command({'effect': 'rainbow_cycle', 'speed': 2.5, 'brightness': 0.4,
                                'color': [255, 128, 0], 'level': 0.3, 'text': 'HI'}) is None
    assert drv.current_effect == 'rainbow_cycle'
    assert drv.effect_speed == 2.5
    assert drv.brightness_target == pytest.approx(0.4)
    assert drv.current_color == (255, 128, 0)
    assert drv.effects_lib.level == pytest.approx(0.3)
    assert drv.effects_lib.text == 'HI'
    st = node.info()['state']
    assert st['effect'] == 'rainbow_cycle' and st['color'] == [255, 128, 0] and st['speed'] == 2.5


@pytest.mark.parametrize('cmd,error', [
    ({'effect': 'no_such_effect'}, 'unknown effect'),
    ({'effect': 5}, 'effect'),
    ({'speed': float('nan')}, 'speed'),
    ({'speed': 'fast'}, 'speed'),
    ({'color': [1, 2]}, 'color'),
    ({'color': [1, 2, float('inf')]}, 'color'),
    ({'brightness': None}, 'brightness'),
    ({'text': 42}, 'text'),
    ({'shape': 'cube'}, 'shape'),
    ({'audio': {'mode': 'loud'}}, 'mode'),
    ({'audio': {'bpm': float('nan')}}, 'bpm'),
    ({'jump': 1}, 'unknown command'),
    ([1, 2], 'JSON object'),
    ({'bands': [0.5]}, "audio mode 'client'"),
])
def test_bad_commands_are_refused(ros, preview, driver, cmd, error):
    node = preview()
    drv = driver()
    before = (drv.current_effect, drv.effect_speed, drv.current_color)
    err = node.handle_command(cmd)
    assert err and error in err
    assert (drv.current_effect, drv.effect_speed, drv.current_color) == before


def test_values_are_clamped(ros, preview, driver):
    node = preview()
    drv = driver()
    node.handle_command({'speed': 1e9, 'brightness': 7, 'color': [300, -5, 10]})
    assert drv.effect_speed == 100.0 and drv.brightness_target == 1.0
    assert drv.current_color == (255, 0, 10)


def test_generator_publishes_beats_and_spectrum(ros, preview, driver):
    node = preview(audio_mode='generator', bpm=240.0, audio_bands=8)
    drv = driver()
    beats, spectrum = pub(node, '/audio/beat'), pub(node, '/audio/spectrum')
    node.tick(8)
    assert beats.messages and all(0 < m.data <= 1 for m in beats.messages)
    assert spectrum.messages and len(spectrum.messages[-1].data) == 8
    assert drv.effects_lib.spectrum is not None and len(drv.effects_lib.spectrum) == 8


def test_audio_off_silences_and_stops(ros, preview):
    node = preview(audio_mode='generator')
    node.tick(2)
    spectrum = pub(node, '/audio/spectrum')
    assert node.handle_command({'audio': {'mode': 'off'}}) is None
    assert set(spectrum.messages[-1].data) == {0.0}
    n = len(spectrum.messages)
    node.tick(3)
    assert len(spectrum.messages) == n


def test_client_audio(ros, preview):
    node = preview()
    beats, spectrum = pub(node, '/audio/beat'), pub(node, '/audio/spectrum')
    assert node.handle_command({'audio': {'mode': 'client'}}) is None
    assert node.handle_command({'bands': [0.2, 1.7, -1], 'beat': 0.9}) is None
    assert list(spectrum.messages[-1].data) == pytest.approx([0.2, 1.0, 0.0])
    assert beats.messages[-1].data == pytest.approx(0.9)
    assert 'bands' in node.handle_command({'bands': [float('nan')]})
    assert 'bands' in node.handle_command({'bands': [0.1] * 200})
    assert 'beat' in node.handle_command({'beat': 'x'})


def test_audio_topics_can_be_off(ros, preview):
    node = preview(beat_topic='', spectrum_topic='', audio_mode='generator')
    node.tick(3)
    assert not any('audio' in p.topic for p in node.publishers_)


@pytest.mark.parametrize('params,match', [
    (dict(shape='cube'), 'shape'), (dict(max_fps=0.0), 'max_fps'), (dict(audio_mode='x'), 'audio_mode'),
    (dict(audio_bands=0), 'audio_bands'), (dict(driver=''), 'driver'),
])
def test_bad_parameters(preview, params, match):
    with pytest.raises(ValueError, match=match):
        preview(**params)


def test_bad_driver_messages_ignored(ros, preview):
    node = preview()
    sub(node, '/layout').callback(String(data='not json'))
    sub(node, '/available_effects').callback(String(data='{"a": 1}'))
    sub(node, '/pixels').callback(UInt8MultiArray(data=b'\x01\x02'))
    sub(node, '/current_ma').callback(Float32(data=float('nan')))
    info = node.info()
    assert info['layout'] is None and info['effects'] == [] and info['current_ma'] is None
    assert node._frame is None


# --- web --------------------------------------------------------------------------------------

def test_page_is_served(preview):
    client = TestClient(preview().app)
    r = client.get('/')
    assert r.status_code == 200 and 'LED preview' in r.text
    assert r.headers['cache-control'] == 'no-store'


@pytest.mark.parametrize('url', ['/ws', '/ws?token=wrong'])
def test_websocket_needs_the_token(preview, url):
    client = TestClient(preview().app)
    with pytest.raises(WebSocketDisconnect) as e:
        with client.websocket_connect(url) as ws:
            ws.receive_text()
    assert e.value.code == 1008


def test_websocket_refuses_foreign_origin(preview):
    client = TestClient(preview().app)
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect(f'/ws?token={TOKEN}', headers={'origin': 'http://evil.example'}) as ws:
            ws.receive_text()


def test_websocket_info_frames_and_commands(ros, preview, driver):
    node = preview(max_fps=60.0)
    drv = driver(led_count=3, initial_effect='solid', initial_color=[10, 20, 30])
    drv.update_loop()
    client = TestClient(node.app)
    with client.websocket_connect(f'/ws?token={TOKEN}') as ws:
        info = json.loads(ws.receive_text())
        assert info['type'] == 'info' and info['layout']['count'] == 3
        assert ws.receive_bytes() == bytes(b for p in drv.strip.frame for b in p)   # after gamma
        ws.send_text(json.dumps({'effect': 'rainbow_cycle'}))
        ws.send_text('{"speed": "x"}')
        msgs = [ws.receive_text() for _ in range(2)]
        assert any(json.loads(m).get('type') == 'error' for m in msgs)
        ws.send_text('not json')
        while True:
            m = json.loads(ws.receive_text())
            if m['type'] == 'error' and 'JSON object' in m['error']:
                break
    assert drv.current_effect == 'rainbow_cycle'


def test_destroy_silences_audio(ros, preview):
    node = preview(audio_mode='generator')
    node.tick(2)
    spectrum = pub(node, '/audio/spectrum')
    node.destroy_node()
    assert set(spectrum.messages[-1].data) == {0.0}


# --- synthetic song ---------------------------------------------------------------------------

def test_synthetic_audio_tempo_and_range():
    a = SyntheticAudio(bpm=120, bands=12)
    beats = [b for b, _ in (a.step(i / 100) for i in range(400)) if b is not None]
    assert len(beats) == 8                     # 4 s at 120 bpm
    assert beats[0] == 1.0 and beats[1] == 0.7  # the first of four is stronger
    _, bands = a.step(4.0)
    assert len(bands) == 12 and all(0.0 <= b <= 1.0 for b in bands)


def test_synthetic_audio_bass_follows_the_kick():
    a = SyntheticAudio(bpm=60, bands=10)
    _, on_beat = a.step(0.0)
    _, late = a.step(0.9)
    assert on_beat[0] > late[0] + 0.3


def test_synthetic_audio_limits():
    a = SyntheticAudio(bpm=1000)
    assert a.bpm == 300.0
    with pytest.raises(ValueError):
        a.set_bpm(float('nan'))
    with pytest.raises(ValueError):
        SyntheticAudio(bands=0)


# --- the page's matrix mapping is the driver's --------------------------------------------------

@pytest.mark.skipif(shutil.which('node') is None, reason='node.js not installed')
def test_page_matrix_mapping_matches_driver():
    from xpi_actuators.led_web_preview_node import PAGE
    from xpi_actuators.lib.led_strips import MATRIX_STARTS, MatrixLayout
    js = re.search(r'function matrixIndex\(m, x, y\) \{.*?\n\}', open(PAGE).read(), re.S).group(0)
    cases = [(w, h, s, sp, v) for w, h in ((8, 8), (5, 3), (1, 4)) for s in MATRIX_STARTS
             for sp in (True, False) for v in (True, False)]
    script = js + f'''
const cases = {json.dumps(cases)};
const out = cases.map(([w, h, s, sp, v]) => {{
  const m = {{width: w, height: h, start: s, serpentine: sp, vertical: v}}, r = [];
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) r.push(matrixIndex(m, x, y));
  return r;
}});
console.log(JSON.stringify(out));'''
    out = json.loads(subprocess.run(['node', '-e', script], capture_output=True, text=True,
                                    check=True, timeout=30).stdout)
    for (w, h, s, sp, v), got in zip(cases, out):
        assert got == MatrixLayout(w, h, s, sp, v).map, (w, h, s, sp, v)


def test_page_has_no_external_resources():
    from xpi_actuators.led_web_preview_node import PAGE
    html = open(PAGE).read()
    assert not re.search(r'(src|href)=["\']https?://', html)     # works offline, token stays local


def test_driver_state_reaches_the_page(ros, preview, driver):
    node = preview()
    drv = driver(initial_effect='solid', initial_color=[1, 2, 3])
    st = node.info()['state']
    assert st['effect'] == 'solid' and st['color'] == [1, 2, 3]
    # changed by another node, not by the page
    sub(drv, '/set_effect').callback(String(data='rainbow_cycle'))
    sub(drv, '/set_brightness').callback(Float32(data=0.25))
    st = node.info()['state']
    assert st['effect'] == 'rainbow_cycle' and st['brightness'] == 0.25
    sub(node, '/state').callback(String(data='[]'))       # junk from the topic: ignored
    assert node.info()['state']['effect'] == 'rainbow_cycle'


def test_missing_web_server_is_a_clear_error(ros, monkeypatch):
    import builtins
    import xpi_actuators.led_web_preview_node as mod
    from xpi_commons.hardware import HardwareUnavailableError
    real = builtins.__import__

    def no_fastapi(name, *a, **kw):
        if name in ('fastapi', 'uvicorn'):
            raise ImportError(f'No module named {name!r}')
        return real(name, *a, **kw)
    monkeypatch.setattr(builtins, '__import__', no_fastapi)
    with pytest.raises(HardwareUnavailableError, match='pip install fastapi uvicorn'):
        mod.LedWebPreviewNode()
