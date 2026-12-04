"""Alert node: the human-notification layer.

Spec interface:
  Subscribes: /agent_decisions (AgentDecision), /agent_mode (String)
  Publishes : /alerts (Alert)
Extra input: /semantic_descriptions, needed for the "new object detected" and
"object disappears" triggers (the decision node only publishes hazards,
investigations and navigation failures).

Triggers (spec):
  New object detected   -> NEW_OBJECT        (INFO)     first appearance of an id
  Object disappears     -> OBJECT_DISAPPEARED (INFO)    id missing for disappear_after_s
  Navigation failure    -> NAVIGATION_FAILURE (WARNING) decision node gave up / replans
  Hazard detection      -> HAZARD            (CRITICAL or WARNING) from the engine
  Safety stop (added)   -> SAFETY_STOP       (CRITICAL)  /safety/status from scout_safety

Mode filtering:
  Human monitoring : everything, rate limited per (event, object)
  Autonomous       : only level >= `autonomous_min_level`.
                     Default WARNING (not CRITICAL) so a navigation give-up,
                     which the engine reports as WARNING, still reaches the
                     operator. Set it to CRITICAL for strictly critical-only.
This node is the only publisher of /alerts (the action node does not).
"""

from __future__ import annotations

from typing import Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from custom_msgs.msg import Alert as AlertMsg
from custom_msgs.msg import AgentDecision as AgentDecisionMsg
from custom_msgs.msg import SemanticScene as SemanticSceneMsg

from .ros_utils import scene_from_msg

_RANK = {"INFO": 0, "WARNING": 1, "CRITICAL": 2}


def _rank(level: str) -> int:
    return _RANK.get((level or "").upper(), 0)


def _is_autonomous(text: str) -> Optional[bool]:
    t = (text or "").upper()
    if "AUTO" in t or "SELF" in t:
        return True
    if any(k in t for k in ("HUMAN", "MONITOR", "SUPERVIS", "MANUAL")):
        return False
    return None


class AlertNode(Node):
    def __init__(self, **kw) -> None:
        super().__init__("alert_node", **kw)

        self.declare_parameter("initial_mode", "HUMAN_MONITORING")
        self.declare_parameter("autonomous_min_level", "WARNING")
        self.declare_parameter("rate_limit_s", 5.0)  # per (event, object) for INFO / WARNING
        self.declare_parameter("critical_rate_limit_s", 2.0)
        self.declare_parameter("disappear_after_s", 10.0)
        self.declare_parameter("report_new_objects", True)
        self.declare_parameter("report_disappearances", True)
        self.declare_parameter("report_safety_stops", True)  # added 3 Dec 2026: /safety/status

        self._autonomous = bool(_is_autonomous(self.get_parameter("initial_mode").value))
        self._min_level_auto = str(self.get_parameter("autonomous_min_level").value).upper()
        self._rate_limit_s = float(self.get_parameter("rate_limit_s").value)
        self._critical_rate_limit_s = float(self.get_parameter("critical_rate_limit_s").value)
        self._disappear_after_s = float(self.get_parameter("disappear_after_s").value)
        self._report_new = bool(self.get_parameter("report_new_objects").value)
        self._report_gone = bool(self.get_parameter("report_disappearances").value)

        self._last_sent: Dict[str, float] = {}
        # object_id -> (last seen time, class label)
        self._last_seen: Dict[str, Tuple[float, str]] = {}
        self._gone: set = set()
        self._last_scene_at: Optional[float] = None

        self._pub = self.create_publisher(AlertMsg, "/alerts", 10)
        self.create_subscription(AgentDecisionMsg, "/agent_decisions", self._on_decision, 10)
        self.create_subscription(String, "/agent_mode", self._on_mode, 10)
        self.create_subscription(SemanticSceneMsg, "/semantic_descriptions", self._on_scene, 10)
        self._safety_stopped = False
        if bool(self.get_parameter("report_safety_stops").value):
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, "/safety/status", self._on_safety, latched)
        self.create_timer(1.0, self._check_disappeared)

        self.get_logger().info(f"alert_node ready, autonomous={self._autonomous}")

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ callbacks

    def _on_mode(self, msg: String) -> None:
        auto = _is_autonomous(msg.data)
        if auto is None:
            self.get_logger().warn(f"ignored bad /agent_mode: {msg.data!r}")
            return
        if auto != self._autonomous:
            self.get_logger().info(f"mode -> {'AUTONOMOUS' if auto else 'HUMAN'}")
        self._autonomous = auto

    def _on_decision(self, msg) -> None:
        dtype = str(msg.decision_type).upper()
        reason = str(getattr(msg, "reason", ""))
        oid = str(getattr(msg, "object_id", ""))
        label = str(getattr(msg, "class_label", ""))
        if dtype == "ALERT":
            level = str(msg.alert_level).upper() or "WARNING"
            event = "NAVIGATION_FAILURE" if reason.startswith("gave up") else "HAZARD"
            self._emit(level, event, oid, label, reason, float(getattr(msg, "priority", 0.0)))
        elif dtype == "REPLAN":
            self._emit("INFO", "NAVIGATION_FAILURE", oid, label, reason, float(getattr(msg, "priority", 0.0)))

    def _on_scene(self, msg) -> None:
        try:
            scene = scene_from_msg(msg)
        except Exception as exc:
            self.get_logger().error(f"bad scene message: {exc}")
            return
        now = self._now_s()
        self._last_scene_at = now
        for obj in scene.objects:
            if not obj.object_id:
                continue
            first = obj.object_id not in self._last_seen
            self._last_seen[obj.object_id] = (now, obj.class_label or "object")
            self._gone.discard(obj.object_id)
            if first and self._report_new:
                where = f" at {obj.distance_m:.1f} m" if obj.distance_m is not None else ""
                self._emit(
                    "INFO", "NEW_OBJECT", obj.object_id, obj.class_label,
                    f"new {obj.class_label or 'object'} detected{where}", 10.0,
                )

    def _on_safety(self, msg: String) -> None:
        """Added 3 Dec 2026: safety_monitor stop / clear -> SAFETY_STOP / SAFETY_CLEARED."""
        text = str(msg.data)
        stopped = text.upper().startswith("STOP")
        if stopped and not self._safety_stopped:  # only on entering STOP, not on every reason change
            self._emit("CRITICAL", "SAFETY_STOP", "", "", text, 100.0)
        elif self._safety_stopped:
            self._emit("INFO", "SAFETY_CLEARED", "", "", "safety stop cleared", 10.0)
        self._safety_stopped = stopped

    def _check_disappeared(self) -> None:
        if not self._report_gone or self._last_scene_at is None:
            return
        now = self._now_s()
        if now - self._last_scene_at > self._disappear_after_s:
            return  # perception is silent: that is not the objects disappearing
        for oid, (seen_at, label) in list(self._last_seen.items()):
            if oid in self._gone or now - seen_at <= self._disappear_after_s:
                continue
            self._gone.add(oid)
            self._emit("INFO", "OBJECT_DISAPPEARED", oid, label, f"{label} is no longer visible", 10.0)

    # --------------------------------------------------------------- output

    def _emit(self, level: str, event: str, object_id: str, label: str, message: str, priority: float) -> None:
        if self._autonomous and _rank(level) < _rank(self._min_level_auto):
            return
        now = self._now_s()
        key = f"{event}:{object_id}"
        window = self._critical_rate_limit_s if level == "CRITICAL" else self._rate_limit_s
        last = self._last_sent.get(key)
        if last is not None and 0.0 <= now - last < window:
            return
        self._last_sent[key] = now

        msg = AlertMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.event = event
        msg.object_id = object_id
        msg.class_label = label or ""
        msg.message = message
        msg.priority = float(priority)
        msg.mode = "AUTONOMOUS_AGENT" if self._autonomous else "HUMAN_MONITORING"
        self._pub.publish(msg)
        self.get_logger().info(f"/alerts [{level}] {event}: {message}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AlertNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
