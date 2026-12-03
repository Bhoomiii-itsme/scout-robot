#!/usr/bin/env bash
# CONTAINER: stop a Stage-1 launch (and anything stack.sh started) reliably.
# SIGINT to launch, then TERM, then KILL for nodes that hang (realsense can hang on Close Sensor).
P="ros2 launch|realsense2_camera_node|rgbd_odometry|ekf_node|rtabmap|base_controller|robot_state_publisher|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|depthimage|scout_safety/lib|agent_nodes/lib|component_container"
pids() { ps -eo pid=,cmd= | grep -E "$P" | grep -v -E "grep|stop_stage1" | awk '{print $1}'; }
for sig in INT TERM KILL; do
  p=$(pids); [ -z "$p" ] && { echo "all stopped"; exit 0; }
  kill -$sig $p 2>/dev/null; for i in $(seq 1 12); do sleep 1; [ -z "$(pids)" ] && break; done
done
[ -z "$(pids)" ] && echo "all stopped" || { echo "STILL RUNNING:"; ps -eo pid,cmd | grep -E "$P" | grep -v -E "grep|stop_stage1"; }
