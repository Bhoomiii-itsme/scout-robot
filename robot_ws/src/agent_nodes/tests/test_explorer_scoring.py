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


def _explorer_stub():
    """A FrontierExplorer without ROS: only what on_result / on_preempted touch."""
    import threading
    from types import SimpleNamespace as NS
    ex = fe.FrontierExplorer.__new__(fe.FrontierExplorer)
    ex.lock = threading.Lock(); ex.goal_handle = "h"; ex.approved = True; ex.goal_xy_map = (1.0, 2.0)
    ex.blacklist = []; ex.sensor_stop_t = -1e9; ex.preempted_t = -1e9; ex.safety = "OK"; ex.rec_count = 0
    ex.recoveries = []
    ex.start_recovery = lambda why: ex.recoveries.append(why)
    ex.get_logger = lambda: NS(info=lambda *a, **k: None, warn=lambda *a, **k: None)
    ex.g = lambda name: {"sensor_stop_grace_s": 3.0}[name]
    return ex, NS


def test_goal_replaced_by_agent_is_not_a_wall():
    ex, NS = _explorer_stub()
    ex.on_preempted(NS(data="explore"))
    ex.on_result("h", NS(result=lambda: NS(status=fe.GoalStatus.STATUS_ABORTED)))
    assert ex.recoveries == [] and ex.blacklist == []


def test_real_nav2_abort_is_still_a_wall():
    ex, NS = _explorer_stub()
    ex.on_preempted(NS(data="agent"))                       # someone else's goal was replaced, not ours
    ex.on_result("h", NS(result=lambda: NS(status=fe.GoalStatus.STATUS_ABORTED)))
    assert ex.recoveries == ["a wall"] and ex.blacklist == [(1.0, 2.0)]
