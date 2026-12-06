"""Sonar trend / pattern analyzers: range history, prompt, LLM answer to a topic, failures."""
import importlib
import math

import pytest
from sensor_msgs.msg import Range

ANALYZERS = [
    ('xpi_llm.sonar_trend_analyzer_node', 'SonarTrendAnalyzerNode', 'analyze_trend_callback', 2),
    ('xpi_llm.sonar_pattern_analyzer_node', 'SonarPatternAnalyzerNode', 'analyze_pattern_callback', 15),
]


class Client:
    def __init__(self, answer='approaching an object', error=None):
        self.answer, self.error, self.prompts, self.kwargs = answer, error, [], []

    def get_model_name(self):
        return 'fake'

    def generate(self, prompt, **kwargs):
        self.prompts.append(prompt)
        self.kwargs.append(kwargs)
        if self.error:
            raise self.error
        return self.answer, None


@pytest.fixture(params=ANALYZERS, ids=['trend', 'pattern'])
def analyzer(request, ros, monkeypatch):
    module, cls, tick, needed = request.param
    mod = importlib.import_module(module)

    def make(client=None, factory=None, **params):
        client = client or Client()
        monkeypatch.setattr(mod, 'llm_client_from_parameters', factory or (lambda node: client))
        ros.OVERRIDES.update(params)
        node = getattr(mod, cls)()
        return node, client, tick, needed
    return make


def feed(node, values):
    for v in values:
        node.range_callback(Range(range=v))


def analyze_now(node, tick):
    """Run the timer callback with the request done inline (no thread)."""
    import threading

    class Inline:
        def __init__(self, target, args=(), daemon=None):
            self.target, self.args = target, args

        def start(self):
            self.target(*self.args)
    real = threading.Thread
    threading.Thread = Inline
    try:
        getattr(node, tick)()
    finally:
        threading.Thread = real


def test_infinite_ranges_ignored_and_history_capped(analyzer):
    node, *_ = analyzer(history_size=5)
    feed(node, [math.inf, 1.0, -math.inf, 2.0])
    assert [r for _, r in node.sonar_history] == [1.0, 2.0]
    feed(node, [3.0, 4.0, 5.0, 6.0, 7.0])
    assert [r for _, r in node.sonar_history] == [3.0, 4.0, 5.0, 6.0, 7.0]


def test_answer_is_published(analyzer):
    node, client, tick, needed = analyzer(llm_temperature=0.2, llm_max_tokens=40)
    feed(node, [2.0 - 0.1 * i for i in range(needed)])
    analyze_now(node, tick)
    assert [m.data for m in node.analysis_publisher.messages] == ['approaching an object']
    assert client.kwargs == [{'temperature': 0.2, 'max_tokens': 40}]
    assert f'({needed} points)' in client.prompts[0] and 'at 0.00s: 2.00m' in client.prompts[0]


def test_not_enough_data(analyzer):
    node, client, tick, needed = analyzer()
    feed(node, [1.0] * (needed - 1))
    analyze_now(node, tick)
    assert client.prompts == []


def test_empty_answer(analyzer, ros):
    node, client, tick, needed = analyzer(Client(answer=''))
    feed(node, [1.0] * needed)
    analyze_now(node, tick)
    assert node.analysis_publisher.messages == []
    assert any('empty response' in r['msg'] for r in ros.LOG)


def test_llm_error_is_logged(analyzer, ros):
    node, client, tick, needed = analyzer(Client(error=TimeoutError('read timed out')))
    feed(node, [1.0] * needed)
    analyze_now(node, tick)
    assert node.analysis_publisher.messages == [] and not node.request_lock.locked()
    assert any('read timed out' in r['msg'] and r['level'] == 'error' for r in ros.LOG)


@pytest.mark.parametrize('error,text', [(ValueError('no API key'), 'Failed to initialize LLM client'),
                                        (ImportError('google.genai'), 'Missing LLM library')])
def test_client_that_cannot_start(analyzer, ros, error, text):
    def factory(node):
        raise error
    node, client, tick, needed = analyzer(factory=factory)
    assert node.llm_client is None
    assert any(text in r['msg'] for r in ros.LOG)
    feed(node, [1.0] * needed)
    analyze_now(node, tick)
    assert any('LLM client not initialized' in r['msg'] for r in ros.LOG)
