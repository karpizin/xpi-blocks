"""telegram_bot_node: actions from the keyboard to ROS topics, access control, camera photos."""
import asyncio
import types

import numpy as np
import pytest
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, Float32, Int32, String

pytest.importorskip('telegram')

ACTIONS = ['Light ON:light:Bool:True', 'Light OFF:light:Bool:false', 'Say:speech:String:hello there',
           'Speed:speed:Float32:0.5', 'Mode:mode:Int32:3', 'Beep:beep:Empty', 'Photo:internal:photo',
           'Bad:x:Twist:1', 'broken']


class FakeMessage:
    def __init__(self, text=''):
        self.text = text
        self.replies = []

    async def reply_text(self, text, reply_markup=None):
        self.replies.append(('text', text, reply_markup))

    async def reply_photo(self, photo):
        self.replies.append(('photo', photo, None))


def update(user_id, text=''):
    return types.SimpleNamespace(effective_user=types.SimpleNamespace(id=user_id), message=FakeMessage(text))


def run(coro):
    return asyncio.run(coro)


@pytest.fixture
def bot(ros):
    from xpi_inputs.telegram_bot_node import TelegramBotNode

    def make(**params):
        params.setdefault('allowed_users', [111])
        params.setdefault('actions', ACTIONS)
        ros.OVERRIDES.update(params)                  # no token: no bot thread
        return TelegramBotNode()
    return make


def pub(node, topic):
    return node.pubs[topic]


def test_actions_parsed(bot, ros):
    node = bot()
    assert set(node.action_map) == {'Light ON', 'Light OFF', 'Say', 'Speed', 'Mode', 'Beep', 'Photo'}
    assert pub(node, 'light').msg_type is Bool and pub(node, 'mode').msg_type is Int32
    assert node.action_map['Photo'] == {'type': 'photo'}
    assert 'Bad' not in node.action_map                          # unknown type: skipped
    assert any("Failed to parse action 'broken'" in r['msg'] for r in ros.LOG)


@pytest.mark.parametrize('button,topic,expected', [
    ('Light ON', 'light', Bool(data=True)), ('Light OFF', 'light', Bool(data=False)),
    ('Say', 'speech', String(data='hello there')), ('Speed', 'speed', Float32(data=0.5)),
    ('Mode', 'mode', Int32(data=3)), ('Beep', 'beep', Empty()),
])
def test_button_publishes(bot, button, topic, expected):
    node = bot()
    u = update(111, button)
    run(node.handle_message(u, None))
    assert pub(node, topic).messages == [expected]
    assert u.message.replies == [('text', f'✅ Sent: {button}', None)]


def test_unknown_text(bot):
    node = bot()
    u = update(111, 'hello?')
    run(node.handle_message(u, None))
    assert u.message.replies[0][1] == '❓ Unknown command.'


@pytest.mark.parametrize('users,uid,reply', [([], 111, 'No allowed users configured'),
                                             ([111], 999, 'Access denied')])
def test_access_denied(bot, ros, users, uid, reply):
    node = bot(allowed_users=users)
    u = update(uid, 'Light ON')
    run(node.handle_message(u, None))
    assert reply in u.message.replies[0][1]
    assert pub(node, 'light').messages == []


def test_user_ids_given_as_strings(bot):
    node = bot(allowed_users=['111', ' 222 '])
    assert node.allowed_users == [111, 222]
    u = update(222, 'Beep')
    run(node.handle_message(u, None))
    assert pub(node, 'beep').messages == [Empty()]


def test_user_id_that_is_not_a_number(bot):
    with pytest.raises(ValueError, match="'@slava' is not a numeric"):
        bot(allowed_users=['@slava'])


def test_start_shows_the_keyboard(bot):
    node = bot(menu_layout=['Light ON | Light OFF', 'Photo'])
    u = update(111)
    run(node.cmd_start(u, None))
    kind, text, markup = u.message.replies[0]
    assert [[b.text for b in row] for row in markup.keyboard] == [['Light ON', 'Light OFF'], ['Photo']]
    u = update(111)
    run(bot(menu_layout=[]).cmd_start(u, None))
    assert [[b.text for b in row] for row in u.message.replies[0][2].keyboard] == [['ℹ️ Status']]


def test_start_needs_access(bot):
    u = update(5)
    run(bot().cmd_start(u, None))
    assert u.message.replies == [('text', '⛔ Access denied.', None)]


def image(encoding, w=4, h=2, pad=0):
    ch = 1 if encoding == 'mono8' else 3
    step = w * ch + pad
    data = np.zeros((h, step), np.uint8)
    data[:, :w * ch] = np.arange(w * ch, dtype=np.uint8) * 10
    return Image(width=w, height=h, encoding=encoding, step=step, data=data.tobytes())


@pytest.mark.parametrize('encoding,pad', [('rgb8', 0), ('bgr8', 4), ('mono8', 2)])
def test_photo(bot, encoding, pad):
    import cv2
    node = bot()
    node.image_callback(image(encoding, pad=pad))
    u = update(111, 'Photo')
    run(node.handle_message(u, None))
    kind, jpeg, _ = u.message.replies[0]
    assert kind == 'photo' and jpeg[:2] == b'\xff\xd8'
    decoded = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_UNCHANGED)
    assert decoded.shape[:2] == (2, 4)


def test_photo_without_a_camera(bot):
    u = update(111, 'Photo')
    run(bot().handle_message(u, None))
    assert 'No image available' in u.message.replies[0][1]


def test_photo_unsupported_encoding(bot):
    node = bot()
    node.image_callback(Image(width=2, height=2, encoding='yuv422', step=4, data=bytes(8)))
    u = update(111, 'Photo')
    run(node.handle_message(u, None))
    assert "Unsupported image encoding 'yuv422'" in u.message.replies[0][1]


def test_photo_with_a_wrong_size_is_an_error(bot, ros):
    node = bot()
    node.image_callback(Image(width=4, height=4, encoding='rgb8', step=12, data=bytes(10)))
    u = update(111, 'Photo')
    run(node.handle_message(u, None))
    assert u.message.replies[0][1] == '❌ Image processing error.'
    assert any('Image processing error' in r['msg'] for r in ros.LOG)


def test_bot_thread_builds_the_app(bot, ros, monkeypatch):
    from xpi_inputs import telegram_bot_node as mod

    class FakeApp:
        def __init__(self):
            self.handlers, self.polled = [], False

        def add_handler(self, h):
            self.handlers.append(h)

        def run_polling(self, stop_signals='default'):
            self.polled = stop_signals is None          # no signal handlers in a thread

    class Builder:
        def token(self, t):
            self.t = t
            return self

        def build(self):
            Builder.app = FakeApp()
            return Builder.app
    monkeypatch.setattr(mod, 'ApplicationBuilder', Builder)
    node = bot(token='123:abc')
    node.bot_thread.join(2)
    assert Builder.app.polled and len(Builder.app.handlers) == 2
    assert node.bot_app is Builder.app and node.bot_loop is not None
    assert any('Telegram Bot started' in r['msg'] for r in ros.LOG)


def test_no_token(bot, ros):
    node = bot()
    assert not hasattr(node, 'bot_thread')
    assert any('Token not provided' in r['msg'] for r in ros.LOG)
