#!/usr/bin/env bash
# CONTAINER (scout_auto): full no-motion bring-up test. Both motion locks stay ON:
#   base_controller motors_enabled:=false   and   cmd_vel_gate enable_motion:=false
# usage: bash /workspace/debug/run_nomotion_test.sh [nav2|agent]
#   nav2  = Stage 1 + Nav2 only (Task 5 check)
#   agent = Stage 1 + Nav2 + agent nodes + integration test (Task 6)

WHAT=${1:-agent}
source /workspace/robot_ws/install/setup.bash
set -u
TS=$(date +%Y%m%d_%H%M%S)
OUT=/workspace/logs/nomotion_${WHAT}_$TS
mkdir -p "$OUT"
log() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$OUT/summary.txt"; }
PIDS=()
launch() {  # launch <name> <args...>   (own process group so Ctrl+C reaches every node)
  local n=$1; shift
  setsid ros2 launch "$@" > "$OUT/$n.log" 2>&1 &
  PIDS+=("$!"); log "started $n (pid $!)"
}
stop_all() {
  log "stopping (reverse order)"
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT -- -"${PIDS[$i]}" 2>/dev/null; sleep 8; done
  for k in $(seq 20); do pgrep -f "ros2 launch|_node|rtabmap|base_controller|robot_state_publisher|cmd_vel_gate|safety_monitor|goal_mux|depthimage_to_laserscan|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager" >/dev/null || break; sleep 1; done
  pkill -TERM -f "agent_nodes/lib|scout_safety/lib|nav2_|depthimage_to_laserscan|robot_base/base_controller|rtabmap|robot_state_publisher|realsense2_camera_node|ekf_node|lifecycle_manager" 2>/dev/null
  sleep 2
  left=$(pgrep -af "agent_nodes/lib|scout_safety/lib|nav2_|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|depthimage|base_controller|rtabmap|realsense2_camera_node|ekf_node|robot_state_publisher" | grep -v pgrep)
  [ -z "$left" ] && log "all stopped" || log "STILL RUNNING: $left"
}
trap 'stop_all; exit 1' INT TERM

if [ -n "$(ros2 node list 2>/dev/null | grep -vE '^/(_ros2cli|launch_ros)')" ]; then
  log "ERROR: nodes already running:"; ros2 node list | tee -a "$OUT/summary.txt"; exit 1
fi

launch stage1 robot_base stage1_slam.launch.py motors_enabled:=false
sleep 45
launch nav2 nav2_scout nav2_scout.launch.py mode:=odom enable_motion:=false
sleep 40
log "---- check_nav2.sh post"
bash /workspace/robot_ws/src/nav2_scout/scripts/check_nav2.sh post 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | tee -a "$OUT/summary.txt"
log "---- extra Nav2 checks"
{ ros2 action list; echo; ros2 topic info /cmd_vel -v | grep -E "Node name|Endpoint type"; echo;
  timeout 8 ros2 topic hz /scan 2>&1 | grep -m1 average; timeout 6 ros2 topic echo --once /safety/status;
  timeout 6 ros2 topic echo --once /cmd_vel_gate/state; } 2>&1 | tee -a "$OUT/summary.txt"

if [ "$WHAT" = agent ]; then
  launch agent agent_nodes agent_system.launch.py map_frame:=odom
  sleep 12
  log "---- integration test"
  timeout 180 python3 /workspace/debug/test_agent_integration.py 2>&1 | tee -a "$OUT/summary.txt"
fi

log "---- base_controller lock evidence"
grep -E "MOTOR LOCK|MOTORS ENABLED" "$OUT/stage1.log" | head -3 | tee -a "$OUT/summary.txt"
grep -cE "MOTOR LOCK: ignoring" "$OUT/stage1.log" | sed 's/^/base_controller ignored cmd_vel count: /' | tee -a "$OUT/summary.txt"
grep -E "MOTION LOCKED|MOTION ENABLED" "$OUT/nav2.log" | head -3 | tee -a "$OUT/summary.txt"
stop_all
log "logs in $OUT"
