"""Swarm controller: own position from NavSatFix, avoidance when a neighbor is too close."""
import json
import math

from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String


def _fix(lat, lon, status=NavSatStatus.STATUS_FIX):
    msg = NavSatFix(latitude=lat, longitude=lon)
    msg.status.status = status
    return msg


def _neighbor(lat, lon):
    return String(data=json.dumps({'node_id': '!abcd', 'data': {'lat': lat, 'lon': lon}}))


def _node(ros, **params):
    from xpi_comms.swarm_controller_node import SwarmControllerNode
    ros.OVERRIDES.update(params)
    node = SwarmControllerNode()
    gps = next(s for s in node.subscriptions_ if s.msg_type is NavSatFix)
    nbr = next(s for s in node.subscriptions_ if s.msg_type is String)
    return node, gps, nbr


def test_subscribes_to_gps_fix(ros):
    node, gps, nbr = _node(ros)
    assert gps.topic == '/gps/fix' and nbr.topic == '/meshtastic_bridge/neighbors'


def test_close_neighbor_triggers_avoidance(ros):
    node, gps, nbr = _node(ros)
    gps.callback(_fix(41.0, 29.0))
    nbr.callback(_neighbor(41.00001, 29.0))            # ~1.1 m away, safe_distance 5 m
    assert node.pub_cmd_vel.messages and node.pub_cmd_vel.topic == 'cmd_vel/swarm'


def test_far_neighbor_is_ignored(ros):
    node, gps, nbr = _node(ros)
    gps.callback(_fix(41.0, 29.0))
    nbr.callback(_neighbor(41.001, 29.0))              # ~111 m
    assert not node.pub_cmd_vel.messages


def test_no_fix_means_no_position(ros):
    node, gps, nbr = _node(ros)
    gps.callback(_fix(41.0, 29.0))
    gps.callback(_fix(math.nan, math.nan, NavSatStatus.STATUS_NO_FIX))
    nbr.callback(_neighbor(41.0, 29.0))
    assert node.local_pos is None and not node.pub_cmd_vel.messages
