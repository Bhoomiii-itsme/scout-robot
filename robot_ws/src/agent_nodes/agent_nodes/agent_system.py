"""All eight agent nodes in ONE process (4 Dec 2026, to cut the Jetson's load).

The ROS graph is unchanged: the same node names, topics, actions and parameters as the eight separate
programs (`ros2 node list`, rqt_graph and the architecture diagrams look exactly the same). What changes:
one Python interpreter instead of eight, and one TF listener instead of six (tf_share), so /tf is
deserialised once instead of six times.

    ros2 run agent_nodes agent_system --map_frame odom --initial_mode HUMAN_MONITORING
    (normally started by agent_system.launch.py; merged:=false there runs the eight programs as before)

Per-node settings below are the same ones agent_system.launch.py used to give each node.
"""
from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter

from . import tf_share
from .action_node import ActionNode
from .alert_node import AlertNode
from .frontier_explorer import FrontierExplorer
from .goal_mux import GoalMux
from .object_memory import ObjectMemoryNode
from .query_node import QueryNode
from .ros_node import DecisionNode
from .semantic_bridge import SemanticBridge


def action_remap(dst: str) -> list:
    # Humble does not remap an action name itself, only the topics/services underneath it
    parts = ("_action/send_goal", "_action/cancel_goal", "_action/get_result", "_action/feedback", "_action/status")
    args = ["--ros-args"]
    for p in parts:
        args += ["-r", f"navigate_to_pose/{p}:={dst}/{p}"]
    return args


def build(map_frame: str, initial_mode: str, use_goal_mux: bool, stagger_s: float, log) -> list:
    P = Parameter
    common = [P("initial_mode", value=initial_mode), P("map_frame", value=map_frame), P("base_frame", value="base_link")]
    # goal_mux first: it relays every goal and safety stop
    plan = []
    if use_goal_mux:
        plan.append((GoalMux, dict(parameter_overrides=[P("nav2_action", value="/navigate_to_pose")])))
    plan += [
        (AlertNode, dict(parameter_overrides=[P("initial_mode", value=initial_mode),
                                              # the VLM publishes only NEW objects: "disappeared" would be false
                                              P("report_disappearances", value=False)])),
        (DecisionNode, dict(parameter_overrides=common)),
        (ActionNode, dict(parameter_overrides=common, cli_args=action_remap("/agent/navigate_to_pose"))),
        (QueryNode, dict(parameter_overrides=common, cli_args=action_remap("/operator/navigate_to_pose"))),
        (SemanticBridge, dict(parameter_overrides=[P("map_frame", value=map_frame)])),
        (ObjectMemoryNode, dict()),
        # frontier_explorer: its map_frame is the frame of /map (default "map"); Nav2's frame is goal_frame
        (FrontierExplorer, dict(parameter_overrides=[P("goal_frame", value=map_frame), P("base_frame", value="base_link")])),
    ]
    nodes = []
    for i, (cls, kw) in enumerate(plan):
        if i and stagger_s > 0:
            time.sleep(stagger_s)          # spread the start-up work (subscriptions, discovery)
        nodes.append(cls(**kw))
        log(f"agent_system: started {nodes[-1].get_name()}")
    return nodes


def main(args=None) -> None:
    rclpy.init(args=args)
    argv = rclpy.utilities.remove_ros_args(args)[1:]
    ap = argparse.ArgumentParser(prog="agent_system")
    ap.add_argument("--map_frame", default="odom", help="Nav2's global frame (nav2_scout mode:=odom -> odom)")
    ap.add_argument("--initial_mode", default="HUMAN_MONITORING")
    ap.add_argument("--use_goal_mux", default="true")
    ap.add_argument("--stagger_s", type=float, default=1.0, help="pause between node starts")
    a = ap.parse_args(argv)

    tf_share.share()
    ex = MultiThreadedExecutor(num_threads=8)   # goal_mux blocks a thread per active goal (it used 6 alone)
    nodes = []

    def log(msg: str) -> None:
        (nodes[0].get_logger().info(msg) if nodes else print(msg, flush=True))

    try:
        for n in build(a.map_frame, a.initial_mode, a.use_goal_mux.lower() in ("true", "1"), a.stagger_s, log):
            nodes.append(n)
            ex.add_node(n)
        log(f"agent_system: {len(nodes)} nodes in one process, one shared TF listener")
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ex.shutdown()
        for n in nodes:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
