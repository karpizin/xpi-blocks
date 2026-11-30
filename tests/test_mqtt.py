"""MQTT bridge / gateway: password never a parameter, TLS, no clear-text password off the host."""
import os
import ssl
from types import SimpleNamespace as P

import pytest


class FakeClient:
    def __init__(self, api, client_id=''):
        self.api, self.client_id = api, client_id
        self.auth = self.tls = self.connected = None
        self.insecure, self.published, self.subscribed, self.loop = False, [], [], False

    def username_pw_set(self, user, password):
        self.auth = (user, password)

    def tls_set(self, **kw):
        self.tls = kw

    def tls_insecure_set(self, value):
        self.insecure = value

    def reconnect_delay_set(self, **kw):
        pass

    def connect_async(self, host, port, keepalive=60):
        self.connected = (host, port)

    def loop_start(self):
        self.loop = True

    def loop_stop(self):
        self.loop = False

    def disconnect(self):
        pass

    def subscribe(self, topic):
        self.subscribed.append(topic)

    def publish(self, topic, payload):
        self.published.append((topic, payload))


FAKE_MQTT = P(Client=FakeClient, CallbackAPIVersion=P(VERSION2='v2'))


@pytest.fixture
def bridge(ros, monkeypatch):
    monkeypatch.delenv('XPI_MQTT_PASSWORD', raising=False)

    def make(**params):
        from xpi_comms.mqtt_bridge_node import MQTTBridgeNode
        ros.OVERRIDES.update(params)
        return MQTTBridgeNode(mqtt=FAKE_MQTT)
    return make


def test_no_password_parameter(bridge):
    node = bridge()
    assert not node.has_parameter('password')
    assert node.client.api == 'v2' and node.client.connected == ('localhost', 1883) and node.client.loop


def test_password_from_environment(bridge, monkeypatch):
    monkeypatch.setenv('XPI_MQTT_PASSWORD', 's3cret')
    node = bridge(username='robot')
    assert node.client.auth == ('robot', 's3cret')


def test_password_from_file_wins_and_warns_if_readable(bridge, monkeypatch, tmp_path, ros):
    monkeypatch.setenv('XPI_MQTT_PASSWORD', 'from-env')
    f = tmp_path / 'pw'
    f.write_text('from-file\n')
    os.chmod(f, 0o644)
    node = bridge(username='robot', password_file=str(f))
    assert node.client.auth == ('robot', 'from-file')
    assert any('chmod 600' in str(line) for line in ros.LOG)


def test_clear_text_password_to_remote_broker_refused(bridge, monkeypatch):
    from xpi_comms.mqtt_common import MqttConfigError
    monkeypatch.setenv('XPI_MQTT_PASSWORD', 's3cret')
    with pytest.raises(MqttConfigError, match='clear text'):
        bridge(username='robot', broker_address='10.0.0.5')
    node = bridge(username='robot', broker_address='10.0.0.5', allow_insecure_password=True)
    assert node.client.auth == ('robot', 's3cret')


def test_tls_settings(bridge, monkeypatch):
    monkeypatch.setenv('XPI_MQTT_PASSWORD', 's3cret')
    node = bridge(username='robot', broker_address='mqtt.example.com', broker_port=8883, tls=True,
                  ca_file='/etc/ca.pem', cert_file='/c.pem', key_file='/k.pem')
    tls = node.client.tls
    assert tls['ca_certs'] == '/etc/ca.pem' and tls['certfile'] == '/c.pem' and tls['keyfile'] == '/k.pem'
    assert tls['cert_reqs'] == ssl.CERT_REQUIRED and not node.client.insecure
    assert node.client.connected == ('mqtt.example.com', 8883)


@pytest.mark.parametrize('params,match', [
    (dict(ca_file='/ca.pem'), 'need tls'),
    (dict(tls=True, cert_file='/c.pem'), 'both cert_file and key_file'),
    (dict(password_file='/nonexistent/pw', username='u'), 'cannot read'),
])
def test_bad_settings(bridge, params, match):
    from xpi_comms.mqtt_common import MqttConfigError
    with pytest.raises(MqttConfigError, match=match):
        bridge(**params)


def test_password_without_username(bridge, monkeypatch):
    from xpi_comms.mqtt_common import MqttConfigError
    monkeypatch.setenv('XPI_MQTT_PASSWORD', 'x')
    with pytest.raises(MqttConfigError, match='no username'):
        bridge()


def test_bridge_messages_both_ways(bridge):
    node = bridge(mqtt_topic_sub='in', mqtt_topic_pub='out')
    node.on_connect(node.client, None, None, P(is_failure=False), None)
    assert node.client.subscribed == ['in']
    node.on_message(node.client, None, P(topic='in', payload='héllo'.encode()))
    assert next(p for p in node.publishers_ if p.topic == '~/rx').messages[-1].data == 'héllo'
    node.on_message(node.client, None, P(topic='in', payload=b'\xff'))          # not UTF-8: ignored
    next(s for s in node.subscriptions_ if s.topic == '~/tx').callback(P(data='ping'))
    assert node.client.published == [('out', 'ping')]


def test_gateway_uses_the_same_connection(ros, monkeypatch):
    monkeypatch.setenv('XPI_MQTT_PASSWORD', 's3cret')
    from xpi_comms.mqtt_gateway_node import MQTTGatewayNode
    ros.OVERRIDES.update(username='robot', tls=True, broker_address='broker.lan', broker_port=8883,
                         topics_to_mqtt=['/vlm/scene_description'])
    node = MQTTGatewayNode(mqtt=FAKE_MQTT)
    assert node.mqtt_client.auth == ('robot', 's3cret') and node.mqtt_client.tls
    assert node.mqtt_client.client_id == 'xpi_robot'
    node.on_mqtt_connect(node.mqtt_client, None, None, P(is_failure=False), None)
    assert node.mqtt_client.subscribed == ['xpi_robot/cmd']
