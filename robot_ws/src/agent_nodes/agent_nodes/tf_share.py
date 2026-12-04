"""One TF buffer for every agent node in a process.

Each Python TransformListener deserialises every /tf message (~15% of a Jetson core each). When the agent
nodes run together in agent_system (one process), share() makes them all use one Buffer + one listener;
run as separate programs, buffer() behaves exactly as before (own Buffer + listener per node).
"""
from tf2_ros import Buffer, TransformListener

_shared = None


def share() -> None:
    """Call once, before creating the nodes, in a process that runs several of them."""
    global _shared
    _shared = {}


def buffer(node) -> Buffer:
    """A TF buffer for `node`: the process-wide one after share(), else a new one with its own listener."""
    if _shared is None:
        b = Buffer()
        node._tf_share_listener = TransformListener(b, node)
        return b
    if "buffer" not in _shared:      # the listener's /tf subscriptions live on the first node that asks
        _shared["buffer"] = Buffer()
        _shared["listener"] = TransformListener(_shared["buffer"], node)
    return _shared["buffer"]
