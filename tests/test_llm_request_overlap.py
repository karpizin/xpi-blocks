"""LLM analyzers send one request at a time: a slow model must not pile up requests."""
import importlib
import threading

import pytest
from sensor_msgs.msg import Range


def wait_until(cond, timeout=2.0):
    for _ in range(int(timeout / 0.01)):
        if cond():
            return True
        threading.Event().wait(0.01)
    return cond()


class SlowClient:
    """An LLM client whose generate() blocks until released."""

    def __init__(self):
        self.calls = 0
        self.running = 0
        self.max_running = 0
        self.release = threading.Event()
        self.lock = threading.Lock()

    def get_model_name(self):
        return 'slow'

    def generate(self, prompt, **kwargs):
        with self.lock:
            self.calls += 1
            self.running += 1
            self.max_running = max(self.max_running, self.running)
        self.release.wait(5)
        with self.lock:
            self.running -= 1
        return 'approaching', None


@pytest.mark.parametrize('module_name,cls_name,tick', [
    ('xpi_llm.sonar_trend_analyzer_node', 'SonarTrendAnalyzerNode', 'analyze_trend_callback'),
    ('xpi_llm.sonar_pattern_analyzer_node', 'SonarPatternAnalyzerNode', 'analyze_pattern_callback'),
])
def test_sonar_analyzers_one_request_at_a_time(ros, monkeypatch, module_name, cls_name, tick):
    mod = importlib.import_module(module_name)
    client = SlowClient()
    monkeypatch.setattr(mod, 'llm_client_from_parameters', lambda node: client)
    node = getattr(mod, cls_name)()
    for i in range(20):                      # the pattern analyzer wants half its history
        node.range_callback(Range(range=1.0 - 0.01 * i))

    getattr(node, tick)()
    assert wait_until(lambda: client.calls == 1)
    for _ in range(4):                       # four more intervals while the model is still thinking
        getattr(node, tick)()
    assert client.calls == 1 and client.max_running == 1
    assert any('still running' in r['msg'] for r in ros.LOG)

    client.release.set()
    assert wait_until(lambda: not node.request_lock.locked())
    getattr(node, tick)()                    # the next interval sends again
    assert wait_until(lambda: client.calls == 2 and not node.request_lock.locked())
    assert client.calls == 2 and client.max_running == 1
    assert [m.data for m in node.analysis_publisher.messages] == ['approaching', 'approaching']


def test_lock_released_when_the_request_fails(ros, monkeypatch):
    mod = importlib.import_module('xpi_llm.sonar_trend_analyzer_node')

    class Failing(SlowClient):
        def generate(self, prompt, **kwargs):
            raise RuntimeError('timeout')
    monkeypatch.setattr(mod, 'llm_client_from_parameters', lambda node: Failing())
    node = mod.SonarTrendAnalyzerNode()
    node.range_callback(Range(range=1.0))
    node.range_callback(Range(range=1.1))
    node.analyze_trend_callback()
    assert wait_until(lambda: not node.request_lock.locked())
    assert any('timeout' in r['msg'] for r in ros.LOG)
