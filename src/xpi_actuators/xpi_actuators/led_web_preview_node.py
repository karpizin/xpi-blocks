#!/usr/bin/env python3
"""LED simulator and remote in the browser, for ws2812_driver_node.

The page shows what the driver puts on the LEDs (its ~/pixels topic) as a strip, a ring or a
matrix, and sends effect, speed, colour, brightness, text and level to the driver's topics.
With the driver in mock_hardware mode this is a complete simulator: no strip needed.

Audio for the reactive effects (beat and spectrum, the topics of beat_detector_node):
  off        nothing is published (use beat_detector_node with a real microphone)
  generator  a synthetic song at `bpm`, published by this node
  client     the browser's microphone: the page computes bands and beats and sends them
             (browsers allow the microphone only on http://localhost or https)

Access: as web_joystick (xpi_commons.web_access) - loopback by default, a token always,
foreign browser origins refused.
"""
import asyncio
import json
import logging
import math
import os
import threading
import time

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, Float32, Float32MultiArray, String, UInt8MultiArray

from xpi_actuators.lib.led_effects import MAX_SPEED
from xpi_actuators.lib.synthetic_audio import MAX_BPM, MIN_BPM, SyntheticAudio
from xpi_commons.hardware import HardwareUnavailableError
from xpi_commons.numeric import clamp_finite, finite_or_none
from xpi_commons.run import run_node
from xpi_commons.web_access import WebAccess

TOKEN_ENV = 'XPI_LED_PREVIEW_TOKEN'
MAX_MESSAGE_BYTES = 8192      # a command is < 100 bytes; microphone bands ~ 1 kB
MAX_TEXT = 500
MAX_BANDS = 128
SHAPES = ('auto', 'line', 'ring', 'matrix')
AUDIO_MODES = ('off', 'generator', 'client')
PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web', 'led_preview.html')

logging.getLogger('uvicorn').setLevel(logging.WARNING)


class LedWebPreviewNode(Node):
    def __init__(self):
        super().__init__('led_web_preview_node')
        try:
            import fastapi, uvicorn  # noqa: F401, E401 - the web server
        except ImportError as e:
            msg = f'LED preview needs fastapi and uvicorn ({e}): pip install fastapi uvicorn'
            self.get_logger().fatal(msg)
            raise HardwareUnavailableError(msg) from e   # run_node: exit 1, already logged
        self.declare_parameter('host', '127.0.0.1')     # 0.0.0.0: open from a phone
        self.declare_parameter('port', 8081)
        self.declare_parameter('token', '')            # XPI_LED_PREVIEW_TOKEN wins; '' = random
        self.declare_parameter('allowed_origins', '')
        self.declare_parameter('driver', '/ws2812_driver_node')   # the driver node's name
        self.declare_parameter('shape', 'auto')        # auto | line | ring | matrix
        self.declare_parameter('max_fps', 30.0)        # frames sent to each browser
        self.declare_parameter('audio_mode', 'off')    # off | generator | client
        self.declare_parameter('bpm', 120.0)           # generator tempo
        self.declare_parameter('audio_bands', 16)      # bands of the generator and the microphone
        self.declare_parameter('beat_topic', '/audio/beat')
        self.declare_parameter('spectrum_topic', '/audio/spectrum')

        self.access = WebAccess(self.get_parameter('host').value, self.get_parameter('port').value,
                                self.get_parameter('token').value, TOKEN_ENV,
                                self.get_parameter('allowed_origins').value)
        driver = str(self.get_parameter('driver').value).rstrip('/')
        if not driver:
            raise ValueError("driver must name the ws2812_driver node, e.g. '/ws2812_driver_node'")
        shape = self.get_parameter('shape').value
        if shape not in SHAPES:
            raise ValueError(f"shape must be one of {', '.join(SHAPES)}, not '{shape}'")
        self.max_fps = finite_or_none(self.get_parameter('max_fps').value)
        if self.max_fps is None or not 1 <= self.max_fps <= 120:
            raise ValueError(f"max_fps must be 1..120, not {self.get_parameter('max_fps').value}")
        audio_mode = self.get_parameter('audio_mode').value
        if audio_mode not in AUDIO_MODES:
            raise ValueError(f"audio_mode must be one of {', '.join(AUDIO_MODES)}, not '{audio_mode}'")
        bands = self.get_parameter('audio_bands').value
        if not (isinstance(bands, int) and 1 <= bands <= MAX_BANDS):
            raise ValueError(f'audio_bands must be 1..{MAX_BANDS}, not {bands}')
        self.generator = SyntheticAudio(self.get_parameter('bpm').value, bands)

        self._lock = threading.Lock()
        self._frame, self._frame_seq = None, 0
        self._info_seq = 0
        self._layout, self._effects, self._current = None, [], None
        # What the page last asked for (the driver does not report its state); shared by
        # all browsers so a second one sees the same controls
        self.ui = {'effect': None, 'speed': None, 'color': None, 'brightness': None,
                   'level': None, 'text': None, 'shape': shape,
                   'audio': {'mode': audio_mode, 'bpm': self.generator.bpm, 'bands': bands}}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(UInt8MultiArray, f'{driver}/pixels', self._on_pixels, 2)
        self.create_subscription(String, f'{driver}/layout', self._on_layout, latched)
        self.create_subscription(String, f'{driver}/available_effects', self._on_effects, latched)
        self.create_subscription(Float32, f'{driver}/current_ma', self._on_current, 5)
        self.create_subscription(String, f'{driver}/state', self._on_state, latched)
        self.pubs = {
            'effect': self.create_publisher(String, f'{driver}/set_effect', 10),
            'speed': self.create_publisher(Float32, f'{driver}/set_speed', 10),
            'color': self.create_publisher(ColorRGBA, f'{driver}/set_color', 10),
            'brightness': self.create_publisher(Float32, f'{driver}/set_brightness', 10),
            'level': self.create_publisher(Float32, f'{driver}/set_level', 10),
            'text': self.create_publisher(String, f'{driver}/set_text', 10),
        }
        beat_topic = self.get_parameter('beat_topic').value
        spectrum_topic = self.get_parameter('spectrum_topic').value
        self.beat_pub = self.create_publisher(Float32, beat_topic, 10) if beat_topic else None
        self.spectrum_pub = self.create_publisher(Float32MultiArray, spectrum_topic, 5) \
            if spectrum_topic else None
        self.create_timer(1.0 / 30.0, self._audio_tick)

        self.app = self._make_app()
        self.server_thread = threading.Thread(target=self.run_server, daemon=True)
        self.server_thread.start()
        self.access.log_access_url(self.get_logger(), 'LED preview',
                                   'change the LED effects and send audio data')

    # --- from the driver ------------------------------------------------------------------

    def _on_pixels(self, msg):
        data = bytes(msg.data)
        if len(data) % 3:
            self.get_logger().warning(f'~/pixels: {len(data)} bytes is not r, g, b per LED',
                                      throttle_duration_sec=5.0)
            return
        with self._lock:
            self._frame = data
            self._frame_seq += 1

    def _on_layout(self, msg):
        try:
            layout = json.loads(msg.data)
            if not isinstance(layout, dict) or not isinstance(layout.get('count'), int):
                raise ValueError('no LED count')
        except ValueError as e:
            self.get_logger().warning(f'driver layout ignored: {e}', throttle_duration_sec=5.0)
            return
        with self._lock:
            self._layout = layout
            self._info_seq += 1

    def _on_effects(self, msg):
        try:
            names = json.loads(msg.data)
            if not (isinstance(names, list) and all(isinstance(n, str) for n in names)):
                raise ValueError('expected a list of names')
        except ValueError as e:
            self.get_logger().warning(f'effect list ignored: {e}', throttle_duration_sec=5.0)
            return
        with self._lock:
            self._effects = names
            self._info_seq += 1

    def _on_state(self, msg):
        """The driver's own state wins over what a page asked for (another node may set it)."""
        try:
            st = json.loads(msg.data)
            if not isinstance(st, dict):
                raise ValueError('expected an object')
        except ValueError as e:
            self.get_logger().warning(f'driver state ignored: {e}', throttle_duration_sec=5.0)
            return
        with self._lock:
            for key in ('effect', 'speed', 'color', 'brightness', 'level', 'text'):
                if key in st:
                    self.ui[key] = st[key]
            self._info_seq += 1

    def _on_current(self, msg):
        if math.isfinite(msg.data):
            with self._lock:
                self._current = float(msg.data)
                self._info_seq += 1

    # --- audio ----------------------------------------------------------------------------

    def _audio_tick(self):
        mode = self.ui['audio']['mode']
        if mode == 'generator':
            beat, bands = self.generator.step(time.monotonic())
            self._publish_audio(beat, bands)

    def _publish_audio(self, beat, bands):
        if beat is not None and self.beat_pub is not None:
            self.beat_pub.publish(Float32(data=float(beat)))
        if bands is not None and self.spectrum_pub is not None:
            self.spectrum_pub.publish(Float32MultiArray(data=[float(b) for b in bands]))

    # --- from the page --------------------------------------------------------------------

    def info(self):
        """Everything the page shows besides the pixels (JSON)."""
        with self._lock:
            return {'type': 'info', 'layout': self._layout, 'effects': self._effects,
                    'current_ma': self._current, 'state': json.loads(json.dumps(self.ui)),
                    'max_fps': self.max_fps}

    def handle_command(self, cmd):
        """One JSON object from the page. Returns an error text, or None."""
        if not isinstance(cmd, dict):
            return 'expected a JSON object'
        if 'bands' in cmd or 'beat' in cmd:
            return self._client_audio(cmd)
        errors = []
        for key, value in cmd.items():
            handler = getattr(self, f'_cmd_{key}', None)
            if handler is None:
                errors.append(f'unknown command {key!r}')
                continue
            err = handler(value)
            if err:
                errors.append(f'{key}: {err}')
            else:
                with self._lock:
                    self._info_seq += 1
        return '; '.join(errors) or None

    def _cmd_effect(self, value):
        if not isinstance(value, str):
            return 'a name'
        with self._lock:
            known = self._effects
        if known and value not in known:
            return f'unknown effect {value!r}'
        self.pubs['effect'].publish(String(data=value))
        self.ui['effect'] = value

    def _cmd_speed(self, value):
        v = clamp_finite(value, -MAX_SPEED, MAX_SPEED)
        if v is None:
            return 'a number'
        self.pubs['speed'].publish(Float32(data=v))
        self.ui['speed'] = v

    def _cmd_color(self, value):
        if not (isinstance(value, (list, tuple)) and len(value) == 3):
            return '[r, g, b] with 0..255'
        rgb = [clamp_finite(c, 0, 255) for c in value]
        if None in rgb:
            return '[r, g, b] with 0..255'
        self.pubs['color'].publish(ColorRGBA(r=rgb[0] / 255, g=rgb[1] / 255, b=rgb[2] / 255, a=1.0))
        self.ui['color'] = [int(round(c)) for c in rgb]

    def _level(self, key, value):
        v = clamp_finite(value, 0.0, 1.0)
        if v is None:
            return 'a number 0..1'
        self.pubs[key].publish(Float32(data=v))
        self.ui[key] = v

    def _cmd_brightness(self, value):
        return self._level('brightness', value)

    def _cmd_level(self, value):
        return self._level('level', value)

    def _cmd_text(self, value):
        if not isinstance(value, str):
            return 'a string'
        value = value[:MAX_TEXT]
        self.pubs['text'].publish(String(data=value))
        self.ui['text'] = value

    def _cmd_shape(self, value):
        if value not in SHAPES:
            return f"one of {', '.join(SHAPES)}"
        self.ui['shape'] = value

    def _cmd_audio(self, value):
        if not isinstance(value, dict):
            return '{"mode": ..., "bpm": ...}'
        mode = value.get('mode', self.ui['audio']['mode'])
        if mode not in AUDIO_MODES:
            return f"mode: one of {', '.join(AUDIO_MODES)}"
        if 'bpm' in value:
            bpm = clamp_finite(value['bpm'], MIN_BPM, MAX_BPM)
            if bpm is None:
                return f'bpm: a number {MIN_BPM:g}..{MAX_BPM:g}'
            self.generator.set_bpm(bpm)
        self.ui['audio'] = dict(self.ui['audio'], mode=mode, bpm=self.generator.bpm)
        if mode != 'generator':
            self._publish_audio(None, [0.0] * self.ui['audio']['bands'])   # silence the equalizer

    def _client_audio(self, cmd):
        if self.ui['audio']['mode'] != 'client':
            return "audio data needs audio mode 'client'"
        bands = cmd.get('bands')
        if bands is not None:
            if not isinstance(bands, list) or not 1 <= len(bands) <= MAX_BANDS:
                return f'bands: a list of 1..{MAX_BANDS} numbers'
            bands = [clamp_finite(b, 0.0, 1.0) for b in bands]
            if None in bands:
                return 'bands: numbers 0..1'
        beat = cmd.get('beat')
        if beat is not None:
            beat = clamp_finite(beat, 0.0, 1.0)
            if beat is None:
                return 'beat: a number 0..1'
        self._publish_audio(beat, bands)
        return None

    # --- web server -----------------------------------------------------------------------

    def _make_app(self):
        from fastapi import FastAPI, WebSocket, WebSocketDisconnect
        from fastapi.responses import HTMLResponse

        app = FastAPI()
        try:
            with open(PAGE, encoding='utf-8') as f:
                page = f.read()
        except OSError as e:
            self.get_logger().error(f'LED preview page missing ({e}); reinstall xpi_actuators')
            page = '<h1>led_preview.html is missing</h1>'

        @app.get('/')
        async def index():
            return HTMLResponse(page, headers={'Cache-Control': 'no-store',
                                               'Referrer-Policy': 'no-referrer'})

        @app.websocket('/ws')
        async def ws_endpoint(websocket: WebSocket):
            reason = self.access.reject_reason(websocket.headers,
                                               websocket.query_params.get('token', ''))
            if reason:
                client = websocket.client.host if websocket.client else '?'
                self.get_logger().warn(f'LED preview: rejected connection from {client}: {reason}')
                await websocket.close(code=1008)
                return
            await websocket.accept()
            sender = asyncio.ensure_future(self._send_loop(websocket))
            try:
                while True:
                    text = await websocket.receive_text()
                    try:
                        cmd = json.loads(text)
                    except ValueError:
                        cmd = None
                    err = self.handle_command(cmd)
                    if err:
                        await websocket.send_text(json.dumps({'type': 'error', 'error': err}))
            except WebSocketDisconnect:
                pass
            finally:
                sender.cancel()

        return app

    async def _send_loop(self, websocket):
        """Info when it changes, the newest frame at most max_fps times a second."""
        sent_frame, sent_info = -1, -1
        period = 1.0 / self.max_fps
        try:
            while True:
                with self._lock:
                    info_seq, frame_seq, frame = self._info_seq, self._frame_seq, self._frame
                if info_seq != sent_info:
                    await websocket.send_text(json.dumps(self.info()))
                    sent_info = info_seq
                if frame is not None and frame_seq != sent_frame:
                    await websocket.send_bytes(frame)
                    sent_frame = frame_seq
                await asyncio.sleep(period)
        except asyncio.CancelledError:
            pass
        except Exception as e:  # noqa: BLE001 - the browser went away mid-send
            self.get_logger().debug(f'LED preview send: {e}')

    def run_server(self):
        import uvicorn
        try:
            uvicorn.run(self.app, host=self.access.host, port=self.access.port, log_level='warning',
                        ws_max_size=MAX_MESSAGE_BYTES)
        except SystemExit:      # uvicorn exits when it cannot bind (port in use, bad address)
            self.get_logger().error(f'LED preview: cannot serve on {self.access.host}:{self.access.port} '
                                    '(port in use?); set the port parameter')

    def destroy_node(self):
        if self.ui['audio']['mode'] != 'off':
            self._publish_audio(None, [0.0] * self.ui['audio']['bands'])
        super().destroy_node()


def main(args=None):
    return run_node(LedWebPreviewNode, args)


if __name__ == '__main__':
    main()
