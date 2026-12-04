"""Query node: always-on natural-language control (human override).

Spec interface:
  Subscribes: /user_query (String), /semantic_descriptions (for its own memory)
  Publishes : /agent_mode (String), /trigger_detection (Bool),
              NAV2 goals through the `navigate_to_pose` action client
  Extra     : /user_response (String) - text answers for the operator
              (feed this to TTS / the UI).
              /agent_decisions is read (not published) so "any hazards?" can
              report the latest alerts.

Override rule: a manual navigation command first switches the robot to
HUMAN_MONITORING (the action node then cancels any autonomous goal and the
decision node stops planning), waits 0.3 s, and only then sends the goal.
"STOP" cancels the operator's goal, cancels a goal still waiting to be sent,
and also forces human mode.

Mode re-publish: once the operator has chosen a mode, it is re-published every
`mode_republish_s` seconds (/agent_mode is a volatile topic, so a node that
started or restarted later would otherwise stay in its default mode and the
decision engine could wait for a goal the action node never received).

Long-term memory (added 4 Dec 2026): object_memory's latched /memory/objects (every object the VLM
saw, with its place, kept until "Clear memory") is used for "go to the <thing>" when this node's own
short memory does not have it, and for "what have you observed?" (counts of everything remembered
plus the latest 5).
"""

from __future__ import annotations

import json
import math
import re
import time
from collections import Counter, deque
from dataclasses import dataclass
from typing import Callable, Deque, Dict, Optional, Tuple

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener

from custom_msgs.msg import AgentDecision as AgentDecisionMsg
from custom_msgs.msg import SemanticScene as SemanticSceneMsg

from . import tf_share
from .decision_engine import DecisionEngine, Pose2D, SemanticScene
from .intent_parser import Intent, IntentParser
from .ros_utils import pose2d_to_stamped, robot_pose_from_tf, scene_from_msg


@dataclass
class _Seen:
    label: str
    position: Tuple[float, float, float]
    description: str
    seen_at: float
    estimated_from: Optional[float] = None  # distance used if position was estimated


class ObjectMemory:
    """Small label -> last known position memory for 'go to the door'."""

    def __init__(self) -> None:
        self._items: Dict[str, _Seen] = {}
        self.last_scene_summary = ""

    def update(self, scene: SemanticScene, pose: Optional[Pose2D], now: float) -> None:
        self.last_scene_summary = scene.scene_summary or self.last_scene_summary
        for obj in scene.objects:
            if not obj.object_id:
                continue
            old = self._items.get(obj.object_id)
            if obj.position is not None:
                position, est = obj.position, None
            elif old is not None and (
                old.estimated_from is None
                or obj.distance_m is None
                or obj.distance_m >= old.estimated_from
            ):
                position, est = old.position, old.estimated_from  # keep the better one
            elif pose is not None and obj.distance_m is not None:
                heading = pose.yaw + (obj.bearing_rad or 0.0)
                position = (
                    pose.x + obj.distance_m * math.cos(heading),
                    pose.y + obj.distance_m * math.sin(heading),
                    0.0,
                )
                est = obj.distance_m
            else:
                continue  # cannot place it
            self._items[obj.object_id] = _Seen(
                (obj.class_label or "object").lower(),
                position,
                obj.description or (old.description if old else ""),
                now,
                est,
            )

    def find(self, label: str) -> Optional[_Seen]:
        label = (label or "").lower().strip()
        matches = [s for s in self._items.values() if s.label == label]
        if not matches:
            matches = [s for s in self._items.values() if label in s.label or s.label in label]
        return max(matches, key=lambda s: s.seen_at) if matches else None

    def summary(self) -> str:
        if not self._items:
            return "I haven't seen anything yet."
        counts = Counter(s.label for s in self._items.values())
        parts = [f"{n} {lbl}{'s' if n > 1 else ''}" for lbl, n in counts.most_common()]
        text = "I have seen: " + ", ".join(parts) + "."
        if self.last_scene_summary:
            text += f" Latest scene: {self.last_scene_summary}"
        return text


class QueryNode(Node):
    def __init__(self, llm_parser: Optional[Callable[[str], Optional[Intent]]] = None, **kw) -> None:
        super().__init__("query_node", **kw)

        self.declare_parameter("standoff_m", 1.0)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("override_delay_s", 0.3)
        self.declare_parameter("mode_republish_s", 2.0)  # 0 = off
        self.declare_parameter("initial_mode", "HUMAN_MONITORING")

        self._standoff_m = float(self.get_parameter("standoff_m").value)
        self._map_frame = self.get_parameter("map_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._override_delay_s = float(self.get_parameter("override_delay_s").value)
        republish_s = float(self.get_parameter("mode_republish_s").value)

        self._parser = IntentParser(llm_parser)
        self._memory = ObjectMemory()
        self._awaiting_scan = False
        # last mode the OPERATOR chose; starts at the launch's initial mode so /agent_mode is known from boot
        self._mode: Optional[str] = str(self.get_parameter("initial_mode").value) or None
        self._recent_alerts: Deque[str] = deque(maxlen=3)
        self._long_memory: list = []  # object_memory's list (dicts with label, frame, x, y, last_seen, caption)

        # Operator goal state.
        self._goal_seq = 0
        self._nav_token = 0  # bumped by every new command / stop; guards the 0.3 s delay
        self._goal_handle = None
        self._cancel_requested = False

        self._tf_buffer = tf_share.buffer(self)
        self._client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self._mode_pub = self.create_publisher(String, "/agent_mode", 10)
        self._trigger_pub = self.create_publisher(Bool, "/trigger_detection", 10)
        self._response_pub = self.create_publisher(String, "/user_response", 10)
        self.create_subscription(String, "/user_query", self._on_query, 10)
        self.create_subscription(Empty, "/memory/clear", lambda _m: self._clear_memory(), 10)
        self.create_subscription(SemanticSceneMsg, "/semantic_descriptions", self._on_scene, 10)
        self.create_subscription(AgentDecisionMsg, "/agent_decisions", self._on_decision, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/memory/objects", self._on_long_memory, latched)
        if republish_s > 0.0:
            self.create_timer(republish_s, self._republish_mode)

        self.get_logger().info("query_node ready")

    # ------------------------------------------------------------- helpers

    def _reply(self, text: str) -> None:
        self.get_logger().info(f"reply: {text}")
        self._response_pub.publish(String(data=text))

    def _robot_pose(self) -> Optional[Pose2D]:
        return robot_pose_from_tf(self._tf_buffer, self._map_frame, self._base_frame, self.get_logger())

    def _set_mode(self, autonomous: bool) -> None:
        self._mode = "AUTONOMOUS_AGENT" if autonomous else "HUMAN_MONITORING"
        self._mode_pub.publish(String(data=self._mode))

    def _republish_mode(self) -> None:
        if self._mode is not None:
            self._mode_pub.publish(String(data=self._mode))

    def _after(self, delay_s: float, fn: Callable[[], None]) -> None:
        """Run fn once after delay_s without blocking the executor."""
        holder = []

        def _cb() -> None:
            holder[0].cancel()
            self.destroy_timer(holder[0])
            fn()

        holder.append(self.create_timer(delay_s, _cb))

    # ----------------------------------------------------------- callbacks

    def _on_scene(self, msg) -> None:
        try:
            scene = scene_from_msg(msg)
        except Exception as exc:
            self.get_logger().error(f"bad scene message: {exc}")
            return
        self._memory.update(scene, self._robot_pose(), self.get_clock().now().nanoseconds * 1e-9)
        if self._awaiting_scan:
            self._awaiting_scan = False
            labels = Counter((o.class_label or "object") for o in scene.objects)
            seen = ", ".join(f"{n} {l}" for l, n in labels.most_common()) or "nothing"
            extra = f" {scene.scene_summary}" if scene.scene_summary else ""
            self._reply(f"I see: {seen}.{extra}")

    def _on_long_memory(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, list):
            self._long_memory = [o for o in data if isinstance(o, dict) and o.get("label")]

    def _to_seen(self, o: dict, label: Optional[str] = None) -> Optional[_Seen]:
        """One object_memory entry moved into this node's map_frame (None if its frame cannot be reached)."""
        frame = o.get("frame") or self._map_frame
        x, y = float(o.get("x", 0.0)), float(o.get("y", 0.0))
        if frame != self._map_frame:
            try:
                t = self._tf_buffer.lookup_transform(self._map_frame, frame, Time())
            except Exception:  # noqa: BLE001
                return None
            q, tr = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            x, y = tr.x + math.cos(yaw) * x - math.sin(yaw) * y, tr.y + math.sin(yaw) * x + math.cos(yaw) * y
        return _Seen(label or o["label"], (x, y, 0.0), str(o.get("caption", "")), float(o.get("last_seen", 0.0)))

    def _find_long(self, label: str) -> Optional[_Seen]:
        """Latest remembered object of that class, moved into this node's map_frame (None if impossible)."""
        label = (label or "").lower().strip()
        matches = [o for o in self._long_memory if o["label"] == label] or [
            o for o in self._long_memory if label and (label in o["label"] or o["label"] in label)]
        for o in sorted(matches, key=lambda o: o.get("last_seen", 0), reverse=True):
            seen = self._to_seen(o)
            if seen is not None:
                return seen
        return None

    def _find_in_captions(self, label: str) -> Optional[_Seen]:
        """Fallback for things YOLO cannot label (COCO has no door, window, stairs ...): the newest remembered
        object whose VLM caption names it. The goal is that object's position, so only roughly the thing."""
        label = (label or "").lower().strip()
        if not label:
            return None
        word = re.compile(rf"\b{re.escape(label)}s?\b")
        hits = [o for o in self._long_memory if word.search(str(o.get("caption", "")).lower())]
        for o in sorted(hits, key=lambda o: o.get("last_seen", 0), reverse=True):
            seen = self._to_seen(o, f"{label} (in the picture of the {o['label']}, position approximate)")
            if seen is not None:
                return seen
        return None

    def _clear_memory(self) -> None:
        self._long_memory = []
        self._memory = ObjectMemory()
        self._recent_alerts.clear()
        self.get_logger().warn("object memory and alerts cleared by the operator")

    def _on_decision(self, msg) -> None:
        if str(msg.decision_type).upper() != "ALERT":
            return
        line = f"{str(msg.alert_level).upper()}: {msg.reason}"
        if not self._recent_alerts or self._recent_alerts[-1] != line:
            self._recent_alerts.append(line)

    def _status_text(self) -> str:
        if self._long_memory:
            counts = Counter(o["label"] for o in self._long_memory)
            parts = [f"{n} {lbl}{'s' if n > 1 else ''}" for lbl, n in counts.most_common()]
            latest = sorted(self._long_memory, key=lambda o: o.get("last_seen", 0))[-5:][::-1]
            text = (f"I remember {len(self._long_memory)} object(s): " + ", ".join(parts) + ". Latest: "
                    + "; ".join(f"{o['label']} at ({float(o.get('x', 0)):.1f}, {float(o.get('y', 0)):.1f})"
                                for o in latest) + ".")
        else:
            text = self._memory.summary()
        if self._recent_alerts:
            text += " Recent alerts: " + "; ".join(self._recent_alerts) + "."
        else:
            text += " No alerts so far."
        return text

    def _where_text(self, label: str) -> str:
        label = label.strip().lower()
        seen = None
        for cand in dict.fromkeys([label, label[:-1] if label.endswith("s") else label, label.split()[-1] if label else ""]):
            if cand:
                seen = self._find_long(cand) or self._memory.find(cand) or self._find_in_captions(cand)
                if seen is not None:
                    break
        if seen is None:
            return f"I have not seen a {label} yet." if label else "Where is what? Say for example 'where is the chair'."
        x, y = seen.position[0], seen.position[1]
        ago = max(0.0, time.time() - seen.seen_at) if seen.seen_at > 1e9 else None
        when = "" if ago is None else (f", {int(ago)} s ago" if ago < 120 else f", {int(ago // 60)} min ago")
        pose = self._robot_pose()
        far = "" if pose is None else f", about {math.hypot(x - pose.x, y - pose.y):.1f} m from me"
        return f"I last saw a {seen.label} at ({x:.1f}, {y:.1f}) on the map{far}{when}."

    def _on_query(self, msg: String) -> None:
        intent = self._parser.parse(msg.data)
        self.get_logger().info(f"query {msg.data!r} -> {intent}")

        if intent.kind == "STOP":
            self._stop()
        elif intent.kind == "MODE":
            self._set_mode(bool(intent.autonomous))
            self._reply("Switching to autonomous mode." if intent.autonomous else "Switching to human monitoring mode.")
        elif intent.kind == "PERCEIVE":
            self._awaiting_scan = True
            self._trigger_pub.publish(Bool(data=True))
            self._reply("Scanning now.")
        elif intent.kind == "STATUS":
            self._reply(self._status_text())
        elif intent.kind == "WHERE":
            self._reply(self._where_text(intent.target or ""))
        elif intent.kind == "NAVIGATE":
            self._navigate(intent)
        else:
            self._reply(
                "Sorry, I didn't understand. Try: 'go to the door', 'what do you see?', "
                "'what have you observed?', 'where is the chair?', 'any hazards?', 'autonomous mode' or 'stop'."
            )

    # ---------------------------------------------------------- navigation

    def _navigate(self, intent: Intent) -> None:
        pose = self._robot_pose()
        if pose is None:
            self._reply("I don't know where I am yet (no map to base_link transform).")
            return

        if intent.xy is not None:
            x, y = intent.xy
            goal = Pose2D(x, y, math.atan2(y - pose.y, x - pose.x))
            name = f"({x:.1f}, {y:.1f})"
        else:
            seen = (self._memory.find(intent.target or "") or self._find_long(intent.target or "")
                    or self._find_in_captions(intent.target or ""))
            if seen is None:
                self._reply(f"I haven't seen a {intent.target} yet. Ask me 'what do you see?' to scan first.")
                return
            goal = DecisionEngine._standoff_pose(seen.position, pose, self._standoff_m)
            name = f"the {seen.label}"

        # Human override: stop autonomy first, then send the manual goal.
        self._set_mode(False)
        self._reply(f"Switching to human monitoring and going to {name}.")
        self._nav_token += 1
        token = self._nav_token
        self._after(self._override_delay_s, lambda: self._send_goal(goal, name, token))

    def _send_goal(self, goal: Pose2D, name: str, token: int) -> None:
        if token != self._nav_token:
            return  # "stop" (or a newer command) arrived during the 0.3 s delay
        if not self._client.server_is_ready():
            self._reply("Navigation server is not ready.")
            return
        self._goal_seq += 1
        seq = self._goal_seq
        self._cancel_requested = False
        self._goal_handle = None
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = pose2d_to_stamped(goal, self._map_frame, self.get_clock().now().to_msg())
        self._client.send_goal_async(nav_goal).add_done_callback(
            lambda fut, s=seq, n=name: self._on_goal_response(fut, s, n)
        )

    def _on_goal_response(self, future, seq: int, name: str) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            self._reply(f"Could not send the goal: {exc}")
            return
        if not handle.accepted:
            self._reply(f"Navigation to {name} was rejected.")
            return
        if seq == self._goal_seq:
            self._goal_handle = handle
            if self._cancel_requested:
                handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda fut, s=seq, n=name: self._on_result(fut, s, n))

    def _on_result(self, future, seq: int, name: str) -> None:
        if seq != self._goal_seq:
            return  # replaced by a newer goal: stay quiet
        try:
            status = future.result().status
        except Exception:
            status = None
        self._goal_handle = None
        if status == 4:  # GoalStatus.STATUS_SUCCEEDED
            self._reply(f"I have arrived at {name}.")
        elif status == 5:  # CANCELED
            self._reply("Navigation canceled.")
        else:
            self._reply(f"I could not reach {name}.")

    def _stop(self) -> None:
        self._nav_token += 1  # drop a goal that is still waiting for its 0.3 s delay
        self._cancel_requested = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._set_mode(False)  # action node cancels any autonomous goal too
        self._reply("Stopping. Human monitoring mode is on.")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = QueryNode()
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
