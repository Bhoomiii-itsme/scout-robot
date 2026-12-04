"""ROS2 wrapper around DecisionEngine (decision_node).

Interface (from the Robot Functionality spec):
  Subscribes: /semantic_descriptions, /nav_result, /agent_mode
  Publishes : /agent_decisions
Robot pose comes from TF (map -> base_link) so goals are in the MAP frame.
Message field names live in ros_utils.py / _decision_to_msg (marked ADAPT).
"""

from __future__ import annotations

import time
from typing import Optional

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener

from custom_msgs.msg import AgentDecision as AgentDecisionMsg
from custom_msgs.msg import NavResult as NavResultMsg
from custom_msgs.msg import SemanticScene as SemanticSceneMsg

from .decision_engine import AgentDecision, DecisionEngine, DecisionType, NavResult, Pose2D
from .ros_utils import pose2d_to_stamped, robot_pose_from_tf, scene_from_msg, stamped_to_pose2d


class DecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("decision_node")

        self.declare_parameter("initial_mode", "HUMAN_MONITORING")
        self.declare_parameter("investigation_threshold", 60.0)
        self.declare_parameter("alert_cooldown_s", 5.0)
        self.declare_parameter("standoff_m", 1.0)
        self.declare_parameter("max_replans", 2)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        # New engine options (see decision_engine.py)
        self.declare_parameter("novelty_until_visited", True)
        self.declare_parameter("revisit_radius_m", 0.75)  # 0 = off
        self.declare_parameter("hazard_keepout_m", 1.5)  # 0 = off
        self.declare_parameter("hazard_memory_s", 120.0)
        # Must be longer than action_node.goal_timeout_s (+5 s cancel grace).
        self.declare_parameter("nav_watchdog_s", 150.0)

        self._map_frame = self.get_parameter("map_frame").value
        self._base_frame = self.get_parameter("base_frame").value

        self.engine = DecisionEngine(
            investigation_threshold=float(self.get_parameter("investigation_threshold").value),
            alert_cooldown_s=float(self.get_parameter("alert_cooldown_s").value),
            standoff_m=float(self.get_parameter("standoff_m").value),
            max_replans=int(self.get_parameter("max_replans").value),
            novelty_until_visited=bool(self.get_parameter("novelty_until_visited").value),
            revisit_radius_m=float(self.get_parameter("revisit_radius_m").value),
            hazard_keepout_m=float(self.get_parameter("hazard_keepout_m").value),
            hazard_memory_s=float(self.get_parameter("hazard_memory_s").value),
            nav_watchdog_s=float(self.get_parameter("nav_watchdog_s").value),
        )
        try:
            self.engine.set_mode(self.get_parameter("initial_mode").value)
        except ValueError as exc:
            self.get_logger().warn(f"bad initial_mode, staying in HUMAN_MONITORING: {exc}")

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # One mutually-exclusive group: callbacks never run in parallel.
        group = MutuallyExclusiveCallbackGroup()
        self._decision_pub = self.create_publisher(AgentDecisionMsg, "/agent_decisions", 10)
        self.create_subscription(
            SemanticSceneMsg, "/semantic_descriptions", self._on_scene, 10, callback_group=group
        )
        self.create_subscription(NavResultMsg, "/nav_result", self._on_nav_result, 10, callback_group=group)
        self.create_subscription(String, "/agent_mode", self._on_mode, 10, callback_group=group)
        self.create_subscription(Empty, "/memory/clear", lambda _m: self.engine.clear_memory(), 10,
                                 callback_group=group)
        # While the motors are locked (master lock, STOP, lost link) a goal cannot succeed: its failure is
        # reported to the engine as CANCELED so the object is not marked "gave up" and no alert is raised.
        self._release_t = -1e9
        self.create_subscription(Bool, "/motion/release", self._on_release, 10, callback_group=group)

        self.get_logger().info(f"decision_node ready, mode={self.engine.mode.value}")

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _robot_pose(self) -> Optional[Pose2D]:
        return robot_pose_from_tf(self._tf_buffer, self._map_frame, self._base_frame, self.get_logger())

    def _decision_to_msg(self, d: AgentDecision) -> AgentDecisionMsg:
        """ADAPT: field names of custom_msgs/AgentDecision.

        `cancel_navigation` (bool) must exist in AgentDecision.msg.
        """
        msg = AgentDecisionMsg()
        msg.decision_type = d.decision_type.value
        msg.priority = float(d.priority)
        msg.reason = d.reason
        msg.object_id = d.object_id or ""
        msg.class_label = d.class_label or ""
        msg.alert_level = d.alert_level
        msg.requires_navigation = d.requires_navigation
        msg.cancel_navigation = d.cancel_navigation
        if d.target_pose is not None:
            msg.target_pose = pose2d_to_stamped(
                d.target_pose, self._map_frame, self.get_clock().now().to_msg()
            )
        return msg

    def _on_scene(self, msg) -> None:
        try:
            decision = self.engine.process_scene(
                scene_from_msg(msg), self._robot_pose(), self._now_s()
            )
        except Exception as exc:  # never let one bad frame kill the node
            self.get_logger().error(f"scene processing failed: {exc}")
            return
        self._publish(decision)

    def _on_release(self, msg: Bool) -> None:
        if msg.data:
            self._release_t = time.monotonic()

    def _on_nav_result(self, msg) -> None:
        try:
            status = str(msg.status)
            if not msg.success and time.monotonic() - self._release_t > 2.0:
                self.get_logger().info(f"goal {status} while the motors are locked: counted as CANCELED")
                status = "CANCELED"
            result = NavResult(
                bool(msg.success), status, stamped_to_pose2d(getattr(msg, "final_pose", None))
            )
            decision = self.engine.process_nav_result(result, self._now_s())
        except Exception as exc:
            self.get_logger().error(f"nav result processing failed: {exc}")
            return
        if decision is not None:
            self._publish(decision)

    def _on_mode(self, msg: String) -> None:
        previous = self.engine.mode
        try:
            mode = self.engine.set_mode(msg.data)
        except ValueError as exc:
            self.get_logger().warn(f"ignored bad /agent_mode: {exc}")
            return
        if mode is not previous:  # query_node re-publishes the mode every few seconds
            self.get_logger().info(f"mode -> {mode.value}")

    def _publish(self, decision: AgentDecision) -> None:
        if decision.decision_type is DecisionType.IDLE:
            self.get_logger().debug(f"IDLE: {decision.reason}")
            return
        self._decision_pub.publish(self._decision_to_msg(decision))
        self.get_logger().info(
            f"{decision.decision_type.value} ({decision.alert_level}) "
            f"obj={decision.object_id} cancel={decision.cancel_navigation}: {decision.reason}"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DecisionNode()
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
