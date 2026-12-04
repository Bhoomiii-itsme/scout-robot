"""Action node: executes the decision node's navigation / perception decisions.

Spec interface:
  Subscribes: /agent_decisions, /agent_mode
  Uses      : NAV2 action `navigate_to_pose` (action client)
  Publishes : /trigger_detection (Bool), /nav_result (NavResult)

Rules implemented:
  * cancel_navigation=True  -> cancel the active NAV2 goal (safety override)
  * switch to HUMAN mode    -> cancel the active autonomous goal
  * a goal is active        -> new INVESTIGATE/REPLAN goals are ignored
  * INVESTIGATE/REPLAN while this node is in HUMAN mode -> answered with a
    CANCELED /nav_result so the decision engine never waits for a goal that
    was never sent (mode mismatch after a restart)
  * every goal ends in exactly one /nav_result (SUCCEEDED / FAILED / CANCELED),
    including "server not ready", "goal rejected" and timeouts, so the decision
    engine never waits forever.
  * late callbacks of an old goal (after a timeout / forced FAILED) are
    ignored by a goal sequence number and the old goal is cancelled
  * after SUCCEEDED -> publish /trigger_detection (re-scan after arrival)
  * brakes rule (added 4 Dec 2026): an INVESTIGATE/REPLAN goal is sent only while the operator has
    released the brakes for autonomy (latched /explore/approved True: "yes" / "continue" on the
    website). Without it the goal is answered CANCELED (no replan, the object stays a candidate),
    and when the approval drops (STOP, "not yet", lost link) the active agent goal is cancelled.
  * ALERT decisions are forwarded to the operator by alert_node (which owns
    /alerts); this node only cancels / re-scans for them.
ADAPT: custom_msgs field names are marked below.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from custom_msgs.msg import AgentDecision as AgentDecisionMsg
from custom_msgs.msg import NavResult as NavResultMsg

from .ros_utils import pose2d_to_stamped, robot_pose_from_tf


def _parse_mode(text: str) -> Optional[bool]:
    """True = autonomous, False = human, None = unknown."""
    t = (text or "").upper()
    if "AUTO" in t or "SELF" in t:
        return True
    if any(k in t for k in ("HUMAN", "MONITOR", "SUPERVIS", "MANUAL")):
        return False
    return None


class ActionNode(Node):
    def __init__(self) -> None:
        super().__init__("action_node")

        self.declare_parameter("initial_mode", "HUMAN_MONITORING")
        self.declare_parameter("goal_timeout_s", 120.0)
        self.declare_parameter("arrival_rescan", True)
        self.declare_parameter("verify_alerts", False)  # rescan on CRITICAL alert
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        # Autonomy drives only after the operator's yes / continue (latched /explore/approved).
        self.declare_parameter("require_release", True)

        self._map_frame = self.get_parameter("map_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._goal_timeout_s = float(self.get_parameter("goal_timeout_s").value)
        self._arrival_rescan = bool(self.get_parameter("arrival_rescan").value)
        self._verify_alerts = bool(self.get_parameter("verify_alerts").value)
        initial = _parse_mode(self.get_parameter("initial_mode").value)
        self._autonomous = bool(initial)
        self._require_release = bool(self.get_parameter("require_release").value)
        self._released = not self._require_release

        # Navigation state (all touched only from executor callbacks).
        self._nav_active = False  # goal sent (even if not yet accepted)
        self._goal_seq = 0  # bumped for every new goal and every finished goal
        self._goal_handle = None
        self._cancel_requested = False
        self._timed_out = False
        self._goal_started_at = 0.0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self._result_pub = self.create_publisher(NavResultMsg, "/nav_result", 10)
        self._trigger_pub = self.create_publisher(Bool, "/trigger_detection", 10)
        self.create_subscription(AgentDecisionMsg, "/agent_decisions", self._on_decision, 10)
        self.create_subscription(String, "/agent_mode", self._on_mode, 10)
        if self._require_release:
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Bool, "/explore/approved", self._on_release, latched)
        self.create_timer(1.0, self._watchdog)

        self.get_logger().info(f"action_node ready, autonomous={self._autonomous}")

    # ------------------------------------------------------------ callbacks

    def _on_mode(self, msg: String) -> None:
        autonomous = _parse_mode(msg.data)
        if autonomous is None:
            self.get_logger().warn(f"ignored bad /agent_mode: {msg.data!r}")
            return
        changed = autonomous != self._autonomous
        self._autonomous = autonomous
        if changed:  # query_node re-publishes the mode every few seconds
            self.get_logger().info(f"mode -> {'AUTONOMOUS' if autonomous else 'HUMAN'}")
        if not autonomous:
            self._cancel_active("operator override")

    def _on_release(self, msg) -> None:
        released = bool(msg.data)
        if released != self._released:
            self.get_logger().info(f"brakes {'released' if released else 'on'} for autonomy")
        self._released = released
        if not released:
            self._cancel_active("operator stopped autonomy (brakes on)")

    def _on_decision(self, msg) -> None:
        dtype = str(msg.decision_type).upper()

        # Safety override first: highest priority, honoured in any mode.
        if getattr(msg, "cancel_navigation", False):  # ADAPT: bool field
            self._cancel_active(f"safety: {msg.reason}")

        if dtype == "ALERT":
            if self._verify_alerts and str(msg.alert_level).upper() == "CRITICAL":
                self._trigger_detection("alert verification scan")
            return

        if dtype not in ("INVESTIGATE", "REPLAN"):
            return

        if not self._autonomous:
            self.get_logger().info(f"{dtype} ignored: human monitoring mode")
            # The engine believes a goal is running; tell it none was sent.
            self._publish_result("CANCELED", False)
            return
        if not self._released:
            self.get_logger().info(f"{dtype} not sent: the operator has not released the brakes",
                                   throttle_duration_sec=10.0)
            self._publish_result("CANCELED", False)  # not a failure: no replan, object stays a candidate
            return
        if self._nav_active:
            self.get_logger().info(f"{dtype} ignored: navigation already in progress")
            return
        if not msg.target_pose.header.frame_id:  # ADAPT: PoseStamped target_pose
            self.get_logger().warn(f"{dtype} has no target pose")
            self._publish_result("FAILED", False)  # don't leave the engine waiting
            return

        self._send_goal(msg.target_pose, msg.reason)

    # ----------------------------------------------------------- navigation

    def _send_goal(self, pose_stamped, reason: str) -> None:
        if not self._client.server_is_ready():
            self.get_logger().error("NAV2 navigate_to_pose server not ready")
            self._publish_result("FAILED", False)
            return
        goal = NavigateToPose.Goal()
        goal.pose = pose_stamped
        self._goal_seq += 1
        seq = self._goal_seq
        self._nav_active = True
        self._cancel_requested = False
        self._timed_out = False
        self._goal_handle = None
        self._goal_started_at = self._now_s()
        self.get_logger().info(
            f"sending goal ({pose_stamped.pose.position.x:.2f}, {pose_stamped.pose.position.y:.2f}): {reason}"
        )
        self._client.send_goal_async(goal).add_done_callback(
            lambda fut, s=seq: self._on_goal_response(fut, s)
        )

    def _on_goal_response(self, future, seq: int) -> None:
        if seq != self._goal_seq:
            # This goal was already finished (watchdog / forced FAILED). If NAV2
            # accepted it late, cancel it so no ghost goal keeps driving.
            try:
                stale = future.result()
                if stale.accepted:
                    stale.cancel_goal_async()
            except Exception:
                pass
            return
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"send_goal failed: {exc}")
            self._finish("FAILED", False)
            return
        if not handle.accepted:
            self.get_logger().warn("NAV2 rejected the goal")
            self._finish("FAILED", False)
            return
        self._goal_handle = handle
        if self._cancel_requested:  # cancel arrived before acceptance
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda fut, s=seq: self._on_result(fut, s))

    def _on_result(self, future, seq: int) -> None:
        if seq != self._goal_seq:
            return  # result of a goal we already reported on
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().error(f"goal result failed: {exc}")
            self._finish("FAILED", False)
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._finish("SUCCEEDED", True)
        elif status == GoalStatus.STATUS_CANCELED:
            # A watchdog timeout is a failure (replan); anything else is a cancel.
            self._finish("FAILED" if self._timed_out else "CANCELED", False)
        else:  # ABORTED / UNKNOWN
            self._finish("FAILED", False)

    def _cancel_active(self, why: str) -> None:
        if not self._nav_active:
            return
        self.get_logger().warn(f"cancelling navigation: {why}")
        self._cancel_requested = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()

    def _finish(self, status: str, success: bool) -> None:
        """End the current goal: reset state, report once, rescan on arrival."""
        self._goal_seq += 1  # anything still in flight for this goal is now stale
        self._nav_active = False
        self._goal_handle = None
        self._cancel_requested = False
        self._timed_out = False
        self._publish_result(status, success)
        if success and self._arrival_rescan:
            self._trigger_detection("arrived at goal")

    def _watchdog(self) -> None:
        if not self._nav_active:
            return
        elapsed = self._now_s() - self._goal_started_at
        if elapsed > self._goal_timeout_s and not self._timed_out:
            self.get_logger().error(f"goal timed out after {elapsed:.0f}s")
            self._timed_out = True
            self._cancel_active("timeout")
        elif self._timed_out and elapsed > self._goal_timeout_s + 5.0:
            self.get_logger().error("NAV2 did not confirm cancel; forcing FAILED")
            if self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()  # one more try
            self._finish("FAILED", False)

    # --------------------------------------------------------------- output

    def _publish_result(self, status: str, success: bool) -> None:
        """ADAPT: NavResult fields success (bool), status (string), final_pose (PoseStamped)."""
        msg = NavResultMsg()
        msg.success = success
        msg.status = status
        pose = robot_pose_from_tf(self._tf_buffer, self._map_frame, self._base_frame)
        if pose is not None:
            msg.final_pose = pose2d_to_stamped(pose, self._map_frame, self.get_clock().now().to_msg())
        self._result_pub.publish(msg)
        self.get_logger().info(f"/nav_result: {status}")

    def _trigger_detection(self, why: str) -> None:
        self._trigger_pub.publish(Bool(data=True))
        self.get_logger().info(f"/trigger_detection: {why}")

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ActionNode()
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
