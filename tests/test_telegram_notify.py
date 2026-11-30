"""Telegram ~/notify sends the text to every allowed user through the bot's asyncio loop."""
import asyncio
import threading
import types

import pytest
from std_msgs.msg import String

pytest.importorskip('telegram')


class FakeBot:
    def __init__(self, fail_for=()):
        self.sent, self.fail_for = [], set(fail_for)

    async def send_message(self, chat_id, text):
        if chat_id in self.fail_for:
            raise RuntimeError('Forbidden: bot was blocked by the user')
        self.sent.append((chat_id, text))


@pytest.fixture
def bot_loop():
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever, daemon=True)
    thread.start()
    yield loop
    loop.call_soon_threadsafe(loop.stop)
    thread.join(2)
    loop.close()


def _node(ros, users):
    from xpi_inputs.telegram_bot_node import TelegramBotNode
    ros.OVERRIDES.update(allowed_users=users)      # no token: no bot thread is started
    return TelegramBotNode()


def _connect(node, loop, bot):
    node.bot_loop, node.bot_app = loop, types.SimpleNamespace(bot=bot)


def _wait(cond):
    for _ in range(200):
        if cond():
            return
        threading.Event().wait(0.01)


def test_notify_sends_to_every_allowed_user(ros, bot_loop):
    node, bot = _node(ros, [111, 222]), FakeBot()
    _connect(node, bot_loop, bot)
    node.notify_callback(String(data='Battery low'))
    _wait(lambda: len(bot.sent) == 2)
    assert sorted(bot.sent) == [(111, 'Battery low'), (222, 'Battery low')]


def test_notify_cuts_long_text(ros, bot_loop):
    node, bot = _node(ros, [111]), FakeBot()
    _connect(node, bot_loop, bot)
    node.notify_callback(String(data='x' * 5000))
    _wait(lambda: bot.sent)
    assert len(bot.sent[0][1]) == 4096


def test_notify_failure_is_logged_not_raised(ros, bot_loop):
    node, bot = _node(ros, [111, 222]), FakeBot(fail_for=[111])
    _connect(node, bot_loop, bot)
    node.notify_callback(String(data='hi'))
    _wait(lambda: bot.sent and any('failed' in str(m) for m in ros.LOG))
    assert bot.sent == [(222, 'hi')]
    assert any('111' in str(m) and 'failed' in str(m) for m in ros.LOG)


def test_notify_before_connect_is_dropped(ros):
    node = _node(ros, [111])
    node.notify_callback(String(data='hi'))          # bot_app is None: no exception
    assert any('not connected' in str(m) for m in ros.LOG)


def test_notify_without_users(ros, bot_loop):
    node, bot = _node(ros, []), FakeBot()
    _connect(node, bot_loop, bot)
    node.notify_callback(String(data='hi'))
    assert bot.sent == []
