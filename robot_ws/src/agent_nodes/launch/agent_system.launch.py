"""Agent layer: decision_node, action_node, query_node, alert_node, goal_mux.

    /vlm/caption -> semantic_bridge -> /semantic_descriptions -> decision_node -> /agent_decisions -> action_node -> /agent/navigate_to_pose --\\
    /user_query (operator)       -> query_node  -------------------------------------> /operator/navigate_to_pose -+-> goal_mux -> Nav2 /navigate_to_pose
    (later) explore_lite         ------------------------------------------------------> /explore/navigate_to_pose -/
    alert_node -> /alerts        (also reports /safety/status stops)

Run AFTER Stage 1 and nav2_scout:
    ros2 launch agent_nodes agent_system.launch.py                 # map_frame:=odom (Nav2 no-map mode)
map_frame MUST equal Nav2's global frame (nav2_scout mode:=odom -> odom, mode:=map -> map).
Motion still needs cmd_vel_gate (enable_motion) AND base_controller (motors_enabled) unlocked.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node



def action_remap(src, dst):
    # Humble does not remap an action name itself (rcl_action ignores the rule), only the
    # topics/services underneath it, so remap all five of them.
    parts = ("_action/send_goal", "_action/cancel_goal", "_action/get_result", "_action/feedback", "_action/status")
    return [(f"{src}/{p}", f"{dst}/{p}") for p in parts]

STAGGER_S = 3.0


def generate_launch_description():
    mode = LaunchConfiguration("initial_mode")
    map_frame = LaunchConfiguration("map_frame")
    common = {"initial_mode": mode, "map_frame": map_frame, "base_frame": "base_link"}
    nodes = [
        Node(package="agent_nodes", executable="decision_node", name="decision_node",
             output="screen", parameters=[common]),
        Node(package="agent_nodes", executable="action_node", name="action_node",
             output="screen", parameters=[common],
             remappings=action_remap("navigate_to_pose", "/agent/navigate_to_pose")),
        Node(package="agent_nodes", executable="query_node", name="query_node",
             output="screen", parameters=[{"map_frame": map_frame, "base_frame": "base_link", "initial_mode": mode}],
             remappings=action_remap("navigate_to_pose", "/operator/navigate_to_pose")),
        # report_disappearances off: the VLM publishes only on NEW objects (not every frame), so an object
        # not captioned for 10 s has not really gone; "disappeared" would be a false alert every time.
        Node(package="agent_nodes", executable="alert_node", name="alert_node",
             output="screen", parameters=[{"initial_mode": mode, "report_disappearances": False}]),
        # Real VLM -> agents: /vlm/caption -> /semantic_descriptions, /trigger_detection -> /vlm/trigger.
        Node(package="agent_nodes", executable="semantic_bridge", name="semantic_bridge",
             output="screen", parameters=[{"map_frame": map_frame}]),
        # Frontier exploration: sends goals only while the operator approved exploring (/explore/approved).
        Node(package="agent_nodes", executable="frontier_explorer", name="frontier_explorer", output="screen",
             parameters=[{"goal_frame": map_frame, "base_frame": "base_link"}]),
        # What the VLM saw and where (saved across reboots; /memory/clear empties it).
        Node(package="agent_nodes", executable="object_memory", name="object_memory", output="screen"),
        Node(package="agent_nodes", executable="goal_mux", name="goal_mux", output="screen",
             condition=IfCondition(LaunchConfiguration("use_goal_mux")),
             parameters=[{"nav2_action": "/navigate_to_pose"}]),
    ]
    # goal_mux first (it relays every goal and safety stop), then the rest one at a time, STAGGER_S apart:
    # all eight Python nodes starting together pushed the Jetson's load from ~2 to 24 (4 Dec 2026).
    nodes = [nodes[-1]] + nodes[:-1]
    return LaunchDescription([
        # Start in HUMAN_MONITORING; say "switch to autonomous mode" on /user_query to change.
        DeclareLaunchArgument("initial_mode", default_value="HUMAN_MONITORING"),
        DeclareLaunchArgument("map_frame", default_value="odom",
                              description="frame goals are expressed in: odom (Nav2 no-map mode, default) or map"),
        DeclareLaunchArgument("use_goal_mux", default_value="true",
                              description="false only if Nav2 is not running and you want the nodes alone"),
        DeclareLaunchArgument("merged", default_value="true",
                              description="true = all eight nodes in ONE process (agent_system: same node names, "
                                          "topics and parameters; one shared TF listener); false = eight programs"),
        Node(package="agent_nodes", executable="agent_system", output="screen",
             condition=IfCondition(LaunchConfiguration("merged")),
             arguments=["--map_frame", map_frame, "--initial_mode", mode,
                        "--use_goal_mux", LaunchConfiguration("use_goal_mux")]),
    ] + [TimerAction(period=STAGGER_S * i, actions=[n], condition=UnlessCondition(LaunchConfiguration("merged")))
         for i, n in enumerate(nodes)])
