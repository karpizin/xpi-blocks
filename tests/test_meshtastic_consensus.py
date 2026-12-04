"""Swarm voting (consensus_engine) and the Meshtastic driver / bridge on a fake radio."""
import json
import math

import pytest
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from xpi_comms import meshtastic_driver as drv_mod
from xpi_comms.consensus_engine import ConsensusEngine


def pub(node, suffix):
    return next(p for p in node.publishers_ if p.topic.endswith(suffix))


def sub(node, suffix):
    return next(s for s in node.subscriptions_ if s.topic.endswith(suffix))


def vote(topic, value, pid='p1'):
    return {'type': 'consensus', 'topic': topic, 'proposal_id': pid, 'value': value}


# --- consensus --------------------------------------------------------------------------------

def test_majority_reaches_consensus():
    c = ConsensusEngine('me')
    assert c.process_incoming_vote('a', vote('mode', 'SEARCH'), total_nodes=4) is None   # 1/4
    assert c.process_incoming_vote('b', vote('mode', 'SEARCH'), total_nodes=4) is None   # 2/4 = 0.5
    assert c.process_incoming_vote('c', vote('mode', 'SEARCH'), total_nodes=4) == 'SEARCH'
    assert c.get_state('mode') == 'SEARCH'
    assert 'mode' not in c.active_votes                # the votes of the topic are cleared


def test_a_node_votes_once_per_proposal():
    c = ConsensusEngine('me')
    for _ in range(5):                                 # the same sender again and again
        result = c.process_incoming_vote('a', vote('mode', 'X'), total_nodes=3)
    assert result is None


def test_split_vote_and_changed_mind():
    c = ConsensusEngine('me')
    c.process_incoming_vote('a', vote('mode', 'X'), 3)
    c.process_incoming_vote('b', vote('mode', 'Y'), 3)
    assert c.get_state('mode') is None
    assert c.process_incoming_vote('b', vote('mode', 'X'), 3) == 'X'     # b changed to X: 2/3


def test_own_proposal_counts_as_a_vote():
    c = ConsensusEngine('me')
    prop = c.create_proposal('formation', 'line')
    assert prop['type'] == 'consensus' and prop['value'] == 'line'
    assert c.process_incoming_vote('a', prop, total_nodes=3) == 'line'   # me + a = 2/3
    again = c.create_proposal('formation', 'wedge')
    assert again['proposal_id'] != prop['proposal_id']                    # unique within a second


def test_bad_votes():
    c = ConsensusEngine('me')
    assert c.process_incoming_vote('a', {'topic': 'mode'}, 3) is None           # no proposal id
    assert c.process_incoming_vote('a', {'proposal_id': 'p'}, 3) is None         # no topic
    assert c.process_incoming_vote('a', vote('mode', 'X'), 0) is None           # used to divide by 0
    # values from JSON can be lists or objects: they used to raise TypeError (unhashable)
    assert c.process_incoming_vote('a', vote('wp', [1, 2]), 1) == [1, 2]
    assert c.process_incoming_vote('a', vote('cfg', {'s': 1}, 'p2'), 1) == {'s': 1}
    with pytest.raises(ValueError):
        ConsensusEngine('me', quorum_ratio=1.0)


def test_unanswered_proposals_expire():
    c = ConsensusEngine('me', proposal_ttl=10.0)
    c.process_incoming_vote('a', vote('mode', 'X'), 5)
    start = c.active_votes['mode']['p1']['start_time']
    c.expire(now=start + 5.0)
    assert 'mode' in c.active_votes
    c.expire(now=start + 11.0)
    assert c.active_votes == {}


# --- driver -----------------------------------------------------------------------------------

class FakeInterface:
    def __init__(self, address=None):
        self.address = address
        self.sent = []
        self.closed = False

    def sendText(self, text, destinationId=None, wantAck=False):
        self.sent.append((text, destinationId, wantAck))

    def close(self):
        self.closed = True


@pytest.fixture
def radio(monkeypatch):
    made = []

    def make(address):
        made.append(FakeInterface(address))
        return made[-1]
    monkeypatch.setattr(drv_mod.meshtastic.serial_interface, 'SerialInterface', make)
    monkeypatch.setattr(drv_mod.meshtastic.tcp_interface, 'TCPInterface', make)
    subscribed = []
    monkeypatch.setattr(drv_mod.pub, 'subscribe', lambda fn, topic: subscribed.append((fn, topic)))
    return made, subscribed


def test_driver_routes_packets(radio):
    made, subscribed = radio
    d = drv_mod.MeshtasticDriver('tcp', '10.0.0.5')
    assert d.connect() and made[0].address == '10.0.0.5'
    assert subscribed[0][1] == 'meshtastic.receive'
    tele, cmds = [], []
    d.on_telemetry_received.append(lambda n, data: tele.append((n, data)))
    d.on_command_received.append(lambda n, c: cmds.append((n, c)))
    d._on_packet_received({'fromId': '!a1', 'rxSnr': 7.5, 'hopLimit': 3,
                           'decoded': {'portnum': 'POSITION_APP', 'position': {'latitude': 1.0}}}, None)
    d._on_packet_received({'fromId': '!b2', 'decoded': {'portnum': 'TEXT_MESSAGE_APP',
                                                        'text': '{"go": "home"}'}}, None)
    d._on_packet_received({'fromId': '!b2', 'decoded': {'portnum': 'TEXT_MESSAGE_APP', 'text': 'hello'}}, None)
    d._on_packet_received({'fromId': '!c3', 'decoded': {'portnum': 'ROUTING_APP'}}, None)   # ignored
    d._on_packet_received({'no': 'shape'}, None)                                          # no crash
    assert tele == [('!a1', {'portnum': 'POSITION_APP', 'position': {'latitude': 1.0}})]
    assert d.neighbors['!a1']['snr'] == 7.5
    assert cmds == [('!b2', {'go': 'home'}), ('!b2', {'raw': 'hello'})]


def test_driver_sends_and_ages_neighbours(radio, monkeypatch):
    made, _ = radio
    d = drv_mod.MeshtasticDriver()
    d.broadcast_telemetry({'a': 1})              # not connected yet: nothing, no crash
    d.connect()
    d.broadcast_telemetry({'a': 1})
    d.send_command('!a1', 'stop')
    assert made[0].sent == [('{"a": 1}', None, False), ('stop', '!a1', True)]
    clock = [1000.0]
    monkeypatch.setattr(drv_mod.time, 'time', lambda: clock[0])
    d._handle_telemetry('!old', {}, {})
    clock[0] += 700
    d._handle_telemetry('!new', {}, {})
    assert [n['node_id'] for n in d.get_neighbor_states(600)] == ['!new']
    assert len(d.get_neighbor_states()) == 2
    d.close()
    assert made[0].closed


def test_driver_connect_failure(monkeypatch):
    def broken(address):
        raise OSError('no such device')
    monkeypatch.setattr(drv_mod.meshtastic.serial_interface, 'SerialInterface', broken)
    assert drv_mod.MeshtasticDriver().connect() is False


# --- bridge -----------------------------------------------------------------------------------

@pytest.fixture
def bridge(ros, radio, monkeypatch):
    from xpi_comms import meshtastic_bridge_node as mod
    clock = [100.0]
    monkeypatch.setattr(mod.time, 'monotonic', lambda: clock[0])

    def make(**params):
        ros.OVERRIDES.update(params)
        node = mod.MeshtasticBridgeNode()
        return node, radio[0][0], clock
    return make


def fix(lat, lon, alt=10.0):
    m = NavSatFix()
    m.latitude, m.longitude, m.altitude = lat, lon, alt
    return m


def test_bridge_rate_limits_gps_to_the_mesh(bridge):
    node, iface, clock = bridge(telemetry_period=30.0, node_name='r1')
    gps = sub(node, '/gps/fix').callback
    gps(fix(55.75, 37.62))
    for _ in range(50):                                   # 10 Hz GPS for 5 s
        clock[0] += 0.1
        gps(fix(55.75, 37.62))
    assert len(iface.sent) == 1                           # used to send all 51 over LoRa
    assert json.loads(iface.sent[0][0]) == {'id': 'r1', 'type': 'telemetry', 'lat': 55.75,
                                            'lon': 37.62, 'alt': 10.0}
    clock[0] += 30.0
    gps(fix(55.76, 37.62, float('nan')))
    assert len(iface.sent) == 2 and json.loads(iface.sent[1][0])['alt'] is None
    clock[0] += 60.0
    gps(fix(float('nan'), float('nan')))                  # no fix: nothing (NaN is not JSON)
    assert len(iface.sent) == 2


def test_bridge_commands_votes_and_proposals(bridge):
    node, iface, _ = bridge(node_name='r1')
    node.driver._handle_telemetry('!a', {}, {})           # two robots heard: 3 with us
    node.driver._handle_telemetry('!b', {}, {})
    node.driver._handle_command('!a', '{"go": "home"}')
    assert json.loads(pub(node, '/inbound_commands').messages[-1].data) == {'from': '!a', 'cmd': {'go': 'home'}}
    node.driver._handle_command('!a', json.dumps(vote('mode', 'SEARCH')))
    assert pub(node, '/consensus_reached').messages == []
    node.driver._handle_command('!b', json.dumps(vote('mode', 'SEARCH')))
    assert json.loads(pub(node, '/consensus_reached').messages[-1].data) == {'topic': 'mode', 'value': 'SEARCH'}
    sub(node, '/propose_decision').callback(String(data='{"topic": "speed", "value": 2}'))
    sent = json.loads(iface.sent[-1][0])
    assert sent['type'] == 'consensus' and sent['topic'] == 'speed' and sent['value'] == 2
    sub(node, '/propose_decision').callback(String(data='not json'))       # logged, no crash
    sub(node, '/outbound_broadcast').callback(String(data='{"hello": 1}'))
    assert json.loads(iface.sent[-1][0]) == {'hello': 1}
    node.destroy_node()
    assert iface.closed


def test_bridge_quorum_ignores_robots_gone_long_ago(bridge, monkeypatch):
    node, _, _ = bridge(neighbor_timeout=60.0)
    clock = [0.0]
    monkeypatch.setattr(drv_mod.time, 'time', lambda: clock[0])
    for r in ('!a', '!b', '!c', '!d', '!e'):
        node.driver._handle_telemetry(r, {}, {})
    clock[0] = 120.0                                      # !c, !d, !e have not been heard since
    node.driver._handle_telemetry('!a', {}, {})
    node.driver._handle_telemetry('!b', {}, {})
    node.driver._handle_command('!a', json.dumps(vote('mode', 'X')))
    node.driver._handle_command('!b', json.dumps(vote('mode', 'X')))
    # 2 of 3 (!a, !b and us); counting the robots gone long ago it was 2 of 6: no decision ever
    assert json.loads(pub(node, '/consensus_reached').messages[-1].data)['value'] == 'X'


@pytest.mark.parametrize('params', [dict(telemetry_period=-1.0), dict(neighbor_timeout=0.0)])
def test_bridge_bad_parameters(bridge, params):
    with pytest.raises(ValueError):
        bridge(**params)


def test_telemetry_with_nan_is_not_sent_as_invalid_json(bridge):
    node, iface, _ = bridge(telemetry_period=0.0)
    sub(node, '/gps/fix').callback(fix(1.0, 2.0, float('inf')))
    payload = iface.sent[-1][0]
    assert 'Infinity' not in payload and 'NaN' not in payload
    assert math.isfinite(json.loads(payload)['lat'])
