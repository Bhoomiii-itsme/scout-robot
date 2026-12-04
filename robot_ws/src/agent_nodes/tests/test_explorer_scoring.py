"""Frontier choice prefers goals ahead (5 Dec 2026); ROS modules are stubbed when they are not installed."""
import importlib
import math
import os
import sys
import types
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

_ROS = ["rclpy", "rclpy.action", "rclpy.node", "rclpy.qos", "rclpy.time", "action_msgs", "action_msgs.msg",
        "nav2_msgs", "nav2_msgs.action", "geometry_msgs", "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg",
        "nav_msgs.srv", "std_msgs", "std_msgs.msg", "tf2_ros", "custom_msgs", "custom_msgs.msg"]


def _load():
    try:
        return importlib.import_module("agent_nodes.frontier_explorer")
    except ImportError:
        for name in _ROS:
            if name not in sys.modules:
                sys.modules[name] = mock.MagicMock(name=name)
            elif getattr(sys.modules[name], "__file__", None) is None and not hasattr(sys.modules[name], "__getattr__"):
                # another test's bare stub: answer the names it lacks, keep the ones it has
                sys.modules[name].__getattr__ = lambda attr, _n=name: mock.MagicMock(name=f"{_n}.{attr}")
        sys.modules["rclpy.node"].Node = type("Node", (), {})
        return importlib.import_module("agent_nodes.frontier_explorer")


fe = _load()


def test_heading_to():
    assert abs(fe.heading_to(0, 0, 0, 1, 0)) < 1e-9                     # straight ahead
    assert abs(fe.heading_to(0, 0, 0, 0, 1) - math.pi / 2) < 1e-9       # left
    assert abs(abs(fe.heading_to(0, 0, 0, -1, 0)) - math.pi) < 1e-9     # behind
    assert abs(fe.heading_to(0, 0, math.pi, -1, 0)) < 1e-9              # behind = ahead after turning round


def test_ahead_beats_equal_frontier_behind():
    ahead = fe.frontier_score(20, 1.5, 0.0, 0.5)
    behind = fe.frontier_score(20, 1.5, math.pi, 0.5)
    assert ahead > behind


def test_much_bigger_frontier_behind_still_wins():
    # turning is a cost, not a ban: a far bigger unexplored area behind is still worth the turn
    assert fe.frontier_score(80, 1.5, math.pi, 0.5) > fe.frontier_score(20, 1.5, 0.0, 0.5)


def test_zero_weight_is_the_old_score():
    assert fe.frontier_score(20, 1.5, 2.0, 0.0) == 20 / (1.0 + 1.5)
