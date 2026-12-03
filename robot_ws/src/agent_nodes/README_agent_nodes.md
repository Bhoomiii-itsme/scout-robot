# Agent layer — what changed and what to do next

## Package layout
```
agent_nodes/   decision_engine.py  ros_node.py (decision_node)  action_node.py
               query_node.py  alert_node.py (NEW)  intent_parser.py  ros_utils.py  __init__.py
custom_msgs/   AgentDecision.msg  NavResult.msg  Alert.msg   (see "Messages" below)
launch/        agent_system.launch.py
tests/         88 tests (engine, parser, action-node state machine) — run: python3 -m pytest tests -q
reference/     the SemanticScene/SemanticObject fields the nodes read (reference only)
```

## decision_engine.py — logic kept, hazards extended
Kept as is: scoring, standoff, replan (+0.5 m per retry, max 2), cancel-ack handling, cooldown, modes.

New hazard cases
* **CRITICAL** (cancel the robot's own goal + alert, as before): the original 14 words plus
  burning/on fire, explosion, sparks, short circuit, exposed/live wire, electric shock, overheating,
  toxic, fumes, flood, collapse, falling debris, person down / unconscious / unresponsive / bleeding / injured.
  New classes: explosion, sparks, broken glass, person down, fallen person, gas leak, exposed wire.
* **Person down**: a `person` whose description says lying on the floor / collapsed / fell / passed out is CRITICAL
  (a person simply "sitting on the floor" is not).
* **WARNING** tier (alert, do NOT cancel the goal, rate limited): wet floor, puddle, slippery, stairs, cliff/ledge,
  open hole, knife, scissors, sharp, cables on the floor, trip hazard, debris, shattered, broken, chemical, forklift.
* **False-alarm filters**: "fire extinguisher/exit/alarm", "smoke detector", "emergency exit/light/stop",
  "fallen leaves" and negations ("no smoke", "not blocked", "without any spill") no longer raise alerts.
* **Keep-out**: hazards with a known position are remembered (120 s); the robot never drives to a hazard object
  and never plans a goal (object or standoff spot) within 1.5 m of one.

Autonomy fixes (small, flagged because they change behaviour; each has a parameter to turn it off)
* `novelty_until_visited` — originally an object seen once (e.g. in human mode, or while busy) lost its +20 "new"
  bonus and a table/chair could never be visited. Now "new" = not visited/failed yet.
* `revisit_radius_m` — a tracker handing a new id to an already-visited object no longer triggers a second visit.
* `nav_watchdog_s` — if `/nav_result` never arrives the engine gives up on that goal instead of waiting forever.
* A cancel-ack that never arrives no longer swallows the next real failure result.

## action_node
* Goal sequence numbers: late callbacks of a timed-out/forced-failed goal are ignored, and a goal NAV2 accepts late is cancelled (no ghost goal).
* INVESTIGATE/REPLAN received while this node is in HUMAN mode now answers CANCELED instead of leaving the engine waiting.
* Mode log only on change.

## query_node
* Operator mode is **re-published every 2 s** (`mode_republish_s`). `/agent_mode` is volatile, so a node started late
  would stay in HUMAN mode while the others were autonomous.
* "stop" during the 0.3 s override delay now really cancels the pending goal.
* "any hazards?" / "alerts" answers with the latest alerts.

## ros_utils.py
* `stamped_to_pose2d` returned (0, 0, 0) for an unset `final_pose`, so a failed goal made the engine replan from the map origin. It now returns None.

## alert_node (new, from the spec)
Publishes `/alerts`: NEW_OBJECT, OBJECT_DISAPPEARED, NAVIGATION_FAILURE, HAZARD.
Human mode: everything (rate limited). Autonomous mode: WARNING and above (`autonomous_min_level`, set CRITICAL for critical-only).

## Messages — check before building
Your VLM container already has `custom_msgs/SemanticScene`. **Do not overwrite that package.** Copy the three new
`.msg` files (AgentDecision, NavResult, Alert) into the existing `custom_msgs/msg/` and add them to its
`rosidl_generate_interfaces`. Then run `ros2 interface show custom_msgs/msg/SemanticScene` and compare with `reference/`:
`object_id` and `class_label` are required, all other fields optional. If names differ, change them in `ros_utils.py` only.

## Next steps (in order)
1. **Engine only (no ROS):** `python3 -m pytest tests -q` → expect 88 passed.
2. **Build:** put `agent_nodes` and the messages in `robot_ws/src`, `colcon build --packages-select custom_msgs agent_nodes`,
   `source install/setup.bash`. Run the agent nodes in the same container as `scout_slam` (or any container with `--network host`
   and the same `ROS_DOMAIN_ID` as the VLM container).
3. **Dry run in HUMAN mode:** `ros2 launch agent_nodes agent_system.launch.py`, then
   `ros2 topic pub --once /user_query std_msgs/msg/String "{data: 'any hazards?'}"` and `ros2 topic echo /user_response /alerts /agent_decisions`.
   Let the real VLM publish; confirm alerts appear and nothing moves.
4. **Check the camera bearing sign:** `bearing_rad` must be LEFT positive. If your VLM node publishes it right-positive,
   negate it there, otherwise estimated positions mirror left/right.
5. **Nav2 is the blocker for real autonomy.** `action_node` needs a `navigate_to_pose` server, which means stage 2
   (Nav2 + a usable `/map` + the `map→base_link` TF). Until the map problem is solved, autonomous goals will fail and
   the engine will replan twice then give up, which is the correct fallback but not useful driving.
6. When Nav2 is up: first autonomous test with the robot on blocks / low `V_MAX`, `ros2 topic pub /agent_mode std_msgs/msg/String "{data: AUTONOMOUS_AGENT}"`
   (or "switch to autonomous mode"), put one person-sized object 2–3 m ahead.
7. Still missing for a *complete* system, not touched here: the safety layer from your plan (floor-drop check from depth, speed cap,
   low-battery stop, lost-localisation stop) and a hardware e-stop. The hazard logic above is semantic (VLM text); it does not replace them.

## Not tested here
No ROS 2 in my sandbox: the engine and intent parser are fully unit-tested, the action node's state machine is tested with stubbed
rclpy, but `ros_node.py`, `query_node.py`, `alert_node.py`, the launch file and the message build have not run against real ROS.
