"""
XPI Swarm Consensus Engine

Manages voting and collective decision making across the mesh network.
"""
import json
import logging
import time
from typing import Dict, Any

logger = logging.getLogger(__name__)

# Votes on a proposal that reaches no quorum are dropped after this long: neighbours that
# went away, or proposals nobody answers, must not pile up for ever.
PROPOSAL_TTL_S = 300.0


def _key(value):
    """A hashable stand-in for a vote value (JSON from the mesh can be a list or an object)."""
    try:
        hash(value)
        return value
    except TypeError:
        return json.dumps(value, sort_keys=True)


class ConsensusEngine:
    def __init__(self, node_id: str, quorum_ratio: float = 0.5, proposal_ttl: float = PROPOSAL_TTL_S):
        if not 0.0 <= quorum_ratio < 1.0:
            raise ValueError(f'quorum_ratio must be in [0, 1), not {quorum_ratio}')
        self.node_id = node_id
        self.quorum_ratio = quorum_ratio
        self.proposal_ttl = proposal_ttl
        
        # Active voting processes
        # topic -> { "proposal_id": { "votes": {node_id: value}, "timestamp": float } }
        self.active_votes: Dict[str, Dict] = {}
        
        # Consensus results (agreed values)
        self.agreed_states: Dict[str, Any] = {}

    def process_incoming_vote(self, sender_id: str, vote_data: Dict[str, Any], total_nodes: int):
        """
        Processes an incoming vote from the network.
        """
        topic = vote_data.get("topic")
        proposal_id = vote_data.get("proposal_id")
        value = vote_data.get("value")
        
        if not topic or not proposal_id or total_nodes < 1:
            return None
        self.expire()

        if topic not in self.active_votes:
            self.active_votes[topic] = {}
            
        if proposal_id not in self.active_votes[topic]:
            self.active_votes[topic][proposal_id] = {
                "votes": {},
                "start_time": time.monotonic()
            }
            
        # Record the vote
        self.active_votes[topic][proposal_id]["votes"][sender_id] = value
        
        # Check if quorum is reached
        return self._check_consensus(topic, proposal_id, total_nodes)

    def _check_consensus(self, topic: str, proposal_id: str, total_nodes: int):
        """
        Checks if consensus is reached for a specific proposal.
        """
        vote_info = self.active_votes[topic][proposal_id]
        votes = vote_info["votes"]
        
        # Count votes for each value (values from the mesh may be lists or objects)
        counts = {}
        values = {}
        for val in votes.values():
            k = _key(val)
            counts[k] = counts.get(k, 0) + 1
            values[k] = val

        for k, count in counts.items():
            val = values[k]
            if count / total_nodes > self.quorum_ratio:
                logger.info(f"CONSENSUS REACHED on topic '{topic}': {val}")
                self.agreed_states[topic] = val
                # Clear old votes for this topic
                del self.active_votes[topic]
                return val
                
        return None

    def create_proposal(self, topic: str, value: Any):
        """
        Creates a new proposal to be broadcasted to the network.
        """
        # a counter: two proposals in the same second used to get the same id
        self._seq = getattr(self, '_seq', 0) + 1
        proposal_id = f"prop_{int(time.time())}_{self.node_id}_{self._seq}"
        proposal = {
            "type": "consensus",
            "topic": topic,
            "proposal_id": proposal_id,
            "value": value,
            "timestamp": time.time()
        }
        
        # Vote for our own proposal
        if topic not in self.active_votes:
            self.active_votes[topic] = {}
        self.active_votes[topic][proposal_id] = {
            "votes": {self.node_id: value},
            "start_time": time.monotonic()
        }

        return proposal

    def expire(self, now=None):
        """Drops proposals older than proposal_ttl that reached no quorum."""
        now = time.monotonic() if now is None else now
        for topic in list(self.active_votes):
            props = self.active_votes[topic]
            for pid in [p for p, v in props.items() if now - v["start_time"] > self.proposal_ttl]:
                del props[pid]
            if not props:
                del self.active_votes[topic]

    def get_state(self, topic: str):
        return self.agreed_states.get(topic)