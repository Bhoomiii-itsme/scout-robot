"""Goal mux: one door into Nav2's navigate_to_pose, with priorities.

    query_node  (operator)  -> /operator/navigate_to_pose  priority 3 (highest)
    action_node (INVESTIGATE/REPLAN) -> /agent/navigate_to_pose priority 2
    explore_lite (frontiers) -> /explore/navigate_to_pose   priority 1 (lowest)
                                        |
                                    goal_mux  ->  /navigate_to_pose (Nav2 bt_navigator)

Rules
  * One goal at a time reaches Nav2.
  * A goal of HIGHER or EQUAL priority preempts the active one: the active goal is
    cancelled in Nav2 and its caller gets ABORTED (action_node reports FAILED/CANCELED as before).
  * A goal of LOWER priority than the active one is REJECTED (explore_lite just retries later).
  * Cancel from a caller is forwarded to Nav2.
  * While a safety stop is active (/safety/stop True), new goals are rejected and the
    active goal is cancelled (param cancel_on_safety_stop).
  * Feedback is relayed to the caller of the active goal.
  * Explore goals are accepted only after the operator said yes to "Start exploring the area now?"
    (latched /explore/approved True, set by radio_link). A withdrawn approval cancels the active explore goal.
Nothing here can move the robot by itself: motion still has to pass cmd_vel_gate and the
base_controller motor lock.
"""

from __future__ import annotations

import threading
from typing import Dict, Optional

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

SOURCES = {  # name -> (action name, priority)
    "operator": ("/operator/navigate_to_pose", 3),
    "agent": ("/agent/navigate_to_pose", 2),
    "explore": ("/explore/navigate_to_pose", 1),
}


class _Active:
    def __init__(self, source: str, prio: int, handle):
        self.source = source
        self.prio = prio
        self.handle = handle            # upstream ServerGoalHandle
        self.nav_handle = None          # downstream ClientGoalHandle
        self.preempted = False
        self.done = threading.Event()


class GoalMux(Node):
    def __init__(self, **kw) -> None:
        super().__init__("goal_mux", **kw)
        self.declare_parameter("nav2_action", "/navigate_to_pose")
        self.declare_parameter("server_wait_s", 5.0)
        self.declare_parameter("cancel_on_safety_stop", True)
        self.declare_parameter("safety_stop_topic", "/safety/stop")
        self.declare_parameter("require_explore_approval", True)
        self.declare_parameter("explore_approved_topic", "/explore/approved")

        self._lock = threading.RLock()
        self._active: Optional[_Active] = None
        self._safety_stop = False
        self._explore_ok = not bool(self.get_parameter("require_explore_approval").value)
        self._server_wait_s = float(self.get_parameter("server_wait_s").value)
        self._cancel_on_stop = bool(self.get_parameter("cancel_on_safety_stop").value)

        cb = ReentrantCallbackGroup()
        self._nav = ActionClient(self, NavigateToPose, self.get_parameter("nav2_action").value, callback_group=cb)
        self._servers: Dict[str, ActionServer] = {}
        for src, (name, prio) in SOURCES.items():
            self._servers[src] = ActionServer(
                self, NavigateToPose, name,
                execute_callback=lambda h, s=src, p=prio: self._execute(h, s, p),
                goal_callback=lambda g, s=src, p=prio: self._on_goal(g, s, p),
                cancel_callback=lambda h, s=src: self._on_cancel(h, s),
                callback_group=cb,
            )
        self._state_pub = self.create_publisher(String, "goal_mux/active", 10)
        # 5 Dec 2026: the replaced goal's caller only sees ABORTED (it did not ask to cancel), which the explorer
        # took for "a wall" and backed up + turned. This names whose goal was replaced, so callers can tell.
        self._preempt_pub = self.create_publisher(String, "goal_mux/preempted", 10)
        self._state = "idle"
        # repeated every second: cmd_vel_gate lets Nav2's velocities through only while a goal is active
        self.create_timer(1.0, lambda: self._state_pub.publish(String(data=self._state)))
        self.create_subscription(Bool, self.get_parameter("safety_stop_topic").value, self._on_stop, 10,
                                 callback_group=cb)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, self.get_parameter("explore_approved_topic").value, self._on_explore, latched, callback_group=cb)
        self.get_logger().info("goal_mux ready: operator(3) > agent(2) > explore(1) -> "
                               f"{self.get_parameter('nav2_action').value}")

    # ------------------------------------------------------------------ inputs
    def _on_stop(self, msg: Bool) -> None:
        was = self._safety_stop
        self._safety_stop = bool(msg.data)
        if self._safety_stop and not was:
            self.get_logger().warn("safety stop: rejecting new goals")
            if self._cancel_on_stop:
                with self._lock:
                    act = self._active
                if act is not None:
                    self.get_logger().warn(f"safety stop: cancelling active {act.source} goal")
                    act.preempted = True
                    self._cancel_nav(act)
        elif was and not self._safety_stop:
            self.get_logger().info("safety stop cleared")

    def _on_explore(self, msg: Bool) -> None:
        if not bool(self.get_parameter("require_explore_approval").value):
            return
        was, self._explore_ok = self._explore_ok, bool(msg.data)
        if was != self._explore_ok:
            self.get_logger().info(f"explore {'approved by the operator' if self._explore_ok else 'not approved'}")
        if was and not self._explore_ok:
            with self._lock:
                act = self._active
            if act is not None and act.source == "explore":
                act.preempted = True
                self._cancel_nav(act)

    def _on_goal(self, goal, source: str, prio: int) -> GoalResponse:
        if source == "explore" and not self._explore_ok:
            self.get_logger().info("rejected explore goal: the operator has not approved exploring")
            return GoalResponse.REJECT
        if self._safety_stop:
            self.get_logger().warn(f"rejected {source} goal: safety stop active")
            return GoalResponse.REJECT
        with self._lock:
            act = self._active
            if act is not None and act.prio > prio:
                self.get_logger().info(f"rejected {source} goal: {act.source} goal (higher priority) active")
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle, source: str) -> CancelResponse:
        with self._lock:
            act = self._active
        if act is not None and act.handle is handle:
            self.get_logger().info(f"{source} cancelled its goal")
            self._cancel_nav(act)
        return CancelResponse.ACCEPT

    # --------------------------------------------------------------- execution
    def _cancel_nav(self, act: _Active) -> None:
        if act.nav_handle is not None:
            act.nav_handle.cancel_goal_async()

    def _execute(self, handle, source: str, prio: int):
        me = _Active(source, prio, handle)
        with self._lock:
            old = self._active
            self._active = me
        if old is not None:
            self.get_logger().info(f"{source} goal preempts {old.source} goal")
            old.preempted = True
            self._preempt_pub.publish(String(data=old.source))
            self._cancel_nav(old)
            old.done.wait(timeout=5.0)
        self._publish_state(f"{source}")

        result = NavigateToPose.Result()
        try:
            if not self._nav.wait_for_server(timeout_sec=self._server_wait_s):
                self.get_logger().error("Nav2 navigate_to_pose not available")
                handle.abort()
                return result
            p = handle.request.pose.pose.position
            self.get_logger().info(f"forwarding {source} goal ({p.x:.2f}, {p.y:.2f}) "
                                   f"frame={handle.request.pose.header.frame_id}")
            fut = self._nav.send_goal_async(handle.request,
                                            feedback_callback=lambda fb: self._relay(handle, fb))
            if not self._wait(fut, me):
                handle.abort()
                return result
            nav_handle = fut.result()
            if not nav_handle.accepted:
                self.get_logger().warn(f"Nav2 rejected the {source} goal")
                handle.abort()
                return result
            me.nav_handle = nav_handle
            if me.preempted or handle.is_cancel_requested:
                nav_handle.cancel_goal_async()
            rfut = nav_handle.get_result_async()
            self._wait(rfut, me, forever=True)
            status = rfut.result().status if rfut.done() else GoalStatus.STATUS_ABORTED
            if status == GoalStatus.STATUS_SUCCEEDED and not me.preempted:
                handle.succeed()
            elif handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            self.get_logger().info(f"{source} goal finished: nav2 status {status}"
                                   f"{' (preempted)' if me.preempted else ''}")
            return result
        except Exception as exc:  # never leave a caller hanging
            self.get_logger().error(f"{source} goal error: {exc}")
            try:
                handle.abort()
            except Exception:
                pass
            return result
        finally:
            with self._lock:
                if self._active is me:
                    self._active = None
                    self._publish_state("idle")
            me.done.set()

    def _wait(self, fut, me: _Active, forever: bool = False) -> bool:
        """Block this (reentrant-group) thread until fut is done."""
        ev = threading.Event()
        fut.add_done_callback(lambda _f: ev.set())
        deadline = None if forever else self._server_wait_s
        return ev.wait(timeout=deadline) or fut.done()

    @staticmethod
    def _relay(handle, fb) -> None:
        try:
            if handle.is_active:
                handle.publish_feedback(fb.feedback)
        except Exception:
            pass  # caller's goal already finished

    def _publish_state(self, s: str) -> None:
        self._state = s
        self._state_pub.publish(String(data=s))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GoalMux()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
