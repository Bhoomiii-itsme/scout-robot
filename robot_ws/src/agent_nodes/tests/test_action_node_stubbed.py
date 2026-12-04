"""Exercises ActionNode's goal state machine with rclpy/nav2 stubbed out."""
import os, sys, types
from types import SimpleNamespace as NS

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))


def _mod(name, **attrs):
    m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m; return m


class FakeFuture:
    def __init__(self): self._cb = None; self._res = None
    def add_done_callback(self, cb): self._cb = cb
    def resolve(self, res): self._res = res; self._cb and self._cb(self)
    def result(self): return self._res


class FakeLogger:
    def __getattr__(self, _): return lambda *a, **k: None


class FakeNodeBase:
    def __init__(self, name): self._p = {}
    def declare_parameter(self, k, v): self._p[k] = NS(value=v)
    def get_parameter(self, k): return self._p[k]
    def get_logger(self): return FakeLogger()
    def create_publisher(self, t, topic, n): return Pub(topic)
    def create_subscription(self, *a, **k): pass
    def create_timer(self, *a, **k): pass
    def get_clock(self): return NS(now=lambda: NS(nanoseconds=int(Clock.t * 1e9), to_msg=lambda: None))
    def destroy_node(self): pass


class Clock: t = 0.0


class Pub:
    log = []
    def __init__(self, topic): self.topic = topic
    def publish(self, m): Pub.log.append((self.topic, m))


class FakeClient:
    ready = True
    sent = []
    def __init__(self, *a): pass
    def server_is_ready(self): return FakeClient.ready
    def send_goal_async(self, goal):
        f = FakeFuture(); FakeClient.sent.append(f); return f


class Handle:
    def __init__(self): self.accepted = True; self.cancelled = 0; self.rf = FakeFuture()
    def cancel_goal_async(self): self.cancelled += 1
    def get_result_async(self): return self.rf


class Msg:
    def __init__(self): self.__dict__["_d"] = {}
    def __setattr__(self, k, v): self.__dict__[k] = v


_mod("rclpy"); _mod("rclpy.node", Node=FakeNodeBase); _mod("rclpy.action", ActionClient=FakeClient)
_mod("rclpy.time", Time=lambda: None)
_mod("rclpy.qos", DurabilityPolicy=NS(TRANSIENT_LOCAL=1), QoSProfile=lambda **k: None, ReliabilityPolicy=NS(RELIABLE=1))
_mod("action_msgs"); _mod("action_msgs.msg", GoalStatus=NS(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6))
_mod("nav2_msgs"); _mod("nav2_msgs.action", NavigateToPose=NS(Goal=Msg))
_mod("std_msgs"); _mod("std_msgs.msg", Bool=lambda data=False: NS(data=data), String=lambda data="": NS(data=data))
_mod("geometry_msgs"); _mod("geometry_msgs.msg", PoseStamped=lambda: NS(header=NS(frame_id="", stamp=None),
     pose=NS(position=NS(x=0.0, y=0.0), orientation=NS(x=0, y=0, z=0, w=0))))
_mod("tf2_ros", Buffer=lambda: None, TransformListener=lambda *a: None, TransformException=Exception)
_mod("custom_msgs"); _mod("custom_msgs.msg", AgentDecision=Msg, NavResult=Msg, Alert=Msg, SemanticScene=Msg)

import importlib
pkg = types.ModuleType("agent_nodes"); pkg.__path__ = [os.path.join(os.path.dirname(__file__), "..", "agent_nodes")]
sys.modules["agent_nodes"] = pkg
an = importlib.import_module("agent_nodes.action_node")
an.robot_pose_from_tf = lambda *a, **k: None  # no TF in the stub


def make(auto=True):
    Pub.log.clear(); FakeClient.sent.clear(); FakeClient.ready = True; Clock.t = 0.0
    n = an.ActionNode(); n._autonomous = auto; n._released = True; return n


def decision(t="INVESTIGATE", cancel=False, frame="map", level="INFO"):
    return NS(decision_type=t, cancel_navigation=cancel, reason="r", alert_level=level,
              target_pose=NS(header=NS(frame_id=frame), pose=NS(position=NS(x=1.0, y=2.0))))


def results(): return [m.status for t, m in Pub.log if t == "/nav_result"]


def accept(n, i=0):
    h = Handle(); FakeClient.sent[i].resolve(h); return h


def test_success_publishes_once_and_rescans():
    n = make(); n._on_decision(decision()); h = accept(n)
    h.rf.resolve(NS(status=4))
    assert results() == ["SUCCEEDED"]
    assert any(t == "/trigger_detection" for t, _ in Pub.log)


def test_second_decision_ignored_while_active():
    n = make(); n._on_decision(decision()); n._on_decision(decision())
    assert len(FakeClient.sent) == 1


def test_human_mode_decision_gets_canceled_result():
    n = make(auto=False); n._on_decision(decision())
    assert results() == ["CANCELED"] and not FakeClient.sent


def test_safety_cancel_cancels_goal_and_reports_canceled():
    n = make(); n._on_decision(decision()); h = accept(n)
    n._on_decision(decision("ALERT", cancel=True, level="CRITICAL"))
    assert h.cancelled == 1
    h.rf.resolve(NS(status=5))
    assert results() == ["CANCELED"]


def test_timeout_then_forced_fail_ignores_late_callbacks():
    n = make(); n._on_decision(decision()); h = accept(n)
    Clock.t = 121; n._watchdog()          # timeout -> cancel
    assert h.cancelled == 1
    Clock.t = 127; n._watchdog()          # no confirmation -> forced FAILED
    assert results() == ["FAILED"]
    h.rf.resolve(NS(status=5))            # late result of the dead goal
    assert results() == ["FAILED"]        # still exactly one result


def test_late_acceptance_of_a_dead_goal_is_cancelled():
    n = make(); n._on_decision(decision())
    Clock.t = 121; n._watchdog(); Clock.t = 127; n._watchdog()   # forced FAILED before acceptance
    h = Handle(); FakeClient.sent[0].resolve(h)
    assert h.cancelled == 1 and results() == ["FAILED"]


def test_cancel_before_acceptance_is_applied_on_acceptance():
    n = make(); n._on_decision(decision())
    n._on_decision(decision("ALERT", cancel=True, level="CRITICAL"))
    h = accept(n)
    assert h.cancelled == 1


def test_server_not_ready_and_missing_pose_report_failed():
    n = make(); FakeClient.ready = False; n._on_decision(decision())
    assert results() == ["FAILED"]
    n = make(); n._on_decision(decision(frame=""))
    assert results() == ["FAILED"]


def test_new_goal_after_finish_gets_its_own_result():
    n = make(); n._on_decision(decision()); accept(n).rf.resolve(NS(status=6))
    assert results() == ["FAILED"]
    n._on_decision(decision()); accept(n, 1).rf.resolve(NS(status=4))
    assert results() == ["FAILED", "SUCCEEDED"]


def test_brakes_on_goal_answered_canceled_not_sent():
    n = make(); n._released = False; n._on_decision(decision())
    assert results() == ["CANCELED"] and not FakeClient.sent


def test_brakes_dropping_cancels_active_goal():
    n = make(); n._on_decision(decision()); h = accept(n)
    n._on_release(NS(data=False))
    assert h.cancelled == 1
    h.rf.resolve(NS(status=5))
    assert results() == ["CANCELED"]
