"""vlm_observer: one VLM request at a time, also when a timer tick and a trigger coincide."""
import threading


def wait_until(cond, timeout=2.0):
    for _ in range(int(timeout / 0.01)):
        if cond():
            return True
        threading.Event().wait(0.01)
    return cond()


class SlowClient:
    """A VLM client whose generate() blocks until released."""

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
        return 'a table', None
# ---------------------------------------------------------------- vlm_observer

def test_vlm_observer_timer_and_trigger_do_not_overlap(ros, monkeypatch):
    import numpy as np
    from std_msgs.msg import String
    from xpi_llm import vlm_observer_node as mod

    client = SlowClient()
    monkeypatch.setattr(mod, 'llm_client_factory', lambda *a, **k: client)
    ros.OVERRIDES.update(analysis_interval=60.0)
    node = mod.VLMObserverNode()
    node.timer_callback()                                   # no image yet: nothing sent
    assert client.calls == 0 and not node.is_processing

    node.image_callback(node.bridge.cv2_to_imgmsg(np.zeros((8, 8, 3), np.uint8), encoding='bgr8'))
    node.timer_callback()
    node.trigger_callback(String(data='what is on the table?'))   # right after the timer tick
    assert node.is_processing
    assert wait_until(lambda: client.calls == 1)
    node.trigger_callback(String(data=''))
    assert client.calls == 1 and client.max_running == 1
    assert any('Previous request still processing' in r['msg'] for r in ros.LOG)

    client.release.set()
    assert wait_until(lambda: not node.is_processing)
    assert [m.data for m in node.publisher_.messages] == ['a table']
    node.trigger_callback(String(data=''))
    assert wait_until(lambda: client.calls == 2 and not node.is_processing)


def test_vlm_observer_failed_request_frees_the_slot(ros, monkeypatch):
    import numpy as np
    from std_msgs.msg import String
    from xpi_llm import vlm_observer_node as mod

    class Failing(SlowClient):
        def generate(self, prompt, **kwargs):
            raise RuntimeError('HTTP 500')
    monkeypatch.setattr(mod, 'llm_client_factory', lambda *a, **k: Failing())
    node = mod.VLMObserverNode()
    node.image_callback(node.bridge.cv2_to_imgmsg(np.zeros((8, 8, 3), np.uint8), encoding='bgr8'))
    node.trigger_callback(String(data=''))
    assert wait_until(lambda: not node.is_processing)
    assert any('HTTP 500' in r['msg'] for r in ros.LOG)


def test_vlm_observer_request_claimed_before_the_thread_runs(ros, monkeypatch):
    """The thread may start running later than the next callback: the slot is taken before."""
    import numpy as np
    from std_msgs.msg import String
    from xpi_llm import vlm_observer_node as mod

    started = []

    class LateThread:
        def __init__(self, target, args=(), daemon=None):
            self.target, self.args = target, args

        def start(self):
            started.append(self)                  # scheduled, not run yet

    client = SlowClient()
    client.release.set()
    monkeypatch.setattr(mod, 'llm_client_factory', lambda *a, **k: client)
    monkeypatch.setattr(mod.threading, 'Thread', LateThread)
    node = mod.VLMObserverNode()
    node.image_callback(node.bridge.cv2_to_imgmsg(np.zeros((8, 8, 3), np.uint8), encoding='bgr8'))
    node.timer_callback()
    node.trigger_callback(String(data='and now?'))
    assert len(started) == 1                       # the trigger did not start a second request
    started[0].target(*started[0].args)
    assert client.calls == 1 and not node.is_processing
