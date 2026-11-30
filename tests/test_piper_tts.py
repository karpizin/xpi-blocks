"""Piper TTS: speech in its own thread, queue, interrupt and stop."""
import threading
import time

import pytest
from std_msgs.msg import Empty, String


class FakeProc:
    """A process that 'plays' until released or killed."""
    def __init__(self, log, name):
        self.log, self.name = log, name
        self.done = threading.Event()
        self.stdin = self
        self.stdout = self
        self.killed = False

    # file-like for stdin / stdout
    def write(self, data):
        self.log.append((self.name, data.decode().strip()))

    def close(self):
        pass

    def poll(self):
        return 0 if self.done.is_set() else None

    def wait(self, timeout=None):
        self.done.wait(timeout)
        return 0

    def kill(self):
        self.killed = True
        self.done.set()


@pytest.fixture
def tts(ros, monkeypatch):
    import xpi_audio.piper_tts_node as mod
    monkeypatch.setattr(mod.PiperTtsNode, 'check_piper', lambda self: True)
    log, procs = [], []

    def popen(cmd, **kw):
        proc = FakeProc(log, cmd[0])
        procs.append(proc)
        return proc
    monkeypatch.setattr(mod.subprocess, 'Popen', popen)
    node = mod.PiperTtsNode()
    yield node, log, procs
    for p in procs:
        p.done.set()
    node.destroy_node()


def _until(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return False


def _spoken(log):
    return [text for name, text in log]


def test_callback_returns_while_speaking(tts):
    node, log, procs = tts
    start = time.monotonic()
    node.say_callback(String(data='hello'))
    assert time.monotonic() - start < 0.05                  # did not wait for the audio
    assert _until(lambda: _spoken(log) == ['hello'])
    assert node.speaking_pub.messages[-1].data is True


def test_queue_plays_in_order(tts):
    node, log, procs = tts
    for text in ('one', 'two'):
        node.say_callback(String(data=text))
    assert _until(lambda: len(procs) == 2)
    for p in procs[:2]:                                     # first phrase finished
        p.done.set()
    assert _until(lambda: _spoken(log) == ['one', 'two'])
    for p in procs[2:4]:
        p.done.set()
    assert _until(lambda: node.speaking_pub.messages[-1].data is False)


def test_say_now_interrupts_and_drops_queue(tts):
    node, log, procs = tts
    node.say_callback(String(data='long story'))
    node.say_callback(String(data='queued'))
    assert _until(lambda: len(procs) == 2)
    node.say_now_callback(String(data='STOP!'))
    assert procs[0].killed and procs[1].killed
    assert _until(lambda: _spoken(log)[-1:] == ['STOP!'])
    assert 'queued' not in _spoken(log)


def test_stop_topic(tts):
    node, log, procs = tts
    node.say_callback(String(data='blah'))
    assert _until(lambda: len(procs) == 2)
    stop = next(s for s in node.subscriptions_ if s.topic == '~/stop')
    stop.callback(Empty())
    assert procs[1].killed
    assert _until(lambda: node.speaking_pub.messages[-1].data is False)


def test_queue_limit_drops_oldest(tts, ros):
    node, log, procs = tts
    node.say_callback(String(data='playing'))
    assert _until(lambda: len(procs) == 2)
    for i in range(7):                                      # queue_size 5
        node.say_callback(String(data=f'q{i}'))
    assert list(node.queue) == ['q2', 'q3', 'q4', 'q5', 'q6']
