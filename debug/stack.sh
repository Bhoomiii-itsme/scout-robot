#!/usr/bin/env bash
# CONTAINER: bring the stack up / down. Both motion locks stay ON unless ARM_MOTORS=true.
# ARM_MOTORS=true arms base_controller and cmd_vel_gate WITH require_release:=true: the wheels then turn
# only while the operator has released motion on the website (yes to "Start exploring" / "Continue");
# STOP, "not yet" or a lost radio link lock them again.
#   bash /workspace/debug/stack.sh up [nav2|agent]   |   bash /workspace/debug/stack.sh down
source /workspace/robot_ws/install/setup.bash
ARM=false; [ "${ARM_MOTORS:-false}" = true ] && ARM=true
D=/workspace/logs/stack; mkdir -p $D
case "$1" in
up)
  [ -n "$(pgrep -f 'ros2 launch')" ] && { echo "already running:"; pgrep -af 'ros2 launch'; exit 1; }
  # a second rtabmap opening rtabmap.db while the old one still saves corrupts it ("database disk image is malformed")
  [ -n "$(pgrep -f 'lib/rtabmap_slam/rtabmap')" ] && { echo "rtabmap still running (saving its database?) - wait, then retry"; exit 1; }
  setsid ros2 launch robot_base stage1_slam.launch.py motors_enabled:=$ARM require_release:=true $STAGE1_ARGS > $D/stage1.log 2>&1 & echo $! > $D/stage1.pid
  sleep 45
  setsid ros2 launch nav2_scout nav2_scout.launch.py mode:=odom enable_motion:=$ARM require_release:=true > $D/nav2.log 2>&1 & echo $! > $D/nav2.pid
  if [ "$2" = agent ]; then sleep 30
    setsid ros2 launch agent_nodes agent_system.launch.py map_frame:=odom > $D/agent.log 2>&1 & echo $! > $D/agent.pid; fi
  echo up;;
down)
  for n in agent nav2 stage1; do [ -f $D/$n.pid ] && { kill -INT -- -$(cat $D/$n.pid) 2>/dev/null; rm $D/$n.pid; sleep 8; }; done
  # rtabmap writes its whole database on shutdown (can take >10 s on a big map). Ask it nicely (also one started
  # by hand outside the launch) and WAIT up to 30 s: killing it mid-save, or starting a new one, corrupts rtabmap.db.
  pkill -INT -f 'lib/rtabmap_slam/rtabmap' 2>/dev/null
  for i in $(seq 1 30); do pgrep -f 'lib/rtabmap_slam/rtabmap' >/dev/null || break; sleep 1; done
  pgrep -f 'lib/rtabmap_slam/rtabmap' >/dev/null && echo "WARNING: rtabmap still saving after 30 s; sending TERM (it saves on TERM too)"
  pkill -TERM -f "agent_nodes/lib|scout_safety/lib|nav2_|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|depthimage|robot_base/base_controller|robot_base/gyro_bias|rtabmap|robot_state_publisher|realsense2_camera_node|ekf_node" 2>/dev/null; sleep 2
  left=$(pgrep -af "agent_nodes/lib|scout_safety/lib|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|depthimage|base_controller|gyro_bias|rtabmap|realsense2_camera_node|ekf_node|robot_state_publisher|ros2 launch" | grep -v pgrep)
  [ -z "$left" ] && echo "all stopped" || echo "STILL RUNNING: $left";;
esac
