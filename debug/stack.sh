#!/usr/bin/env bash
# CONTAINER: bring the stack up / down. Both motion locks stay ON unless ARM_MOTORS=true.
# ARM_MOTORS=true arms base_controller and cmd_vel_gate WITH require_release:=true: the wheels then turn
# only while the operator has released motion on the website (yes to "Start exploring" / "Continue");
# STOP, "not yet" or a lost radio link lock them again.
#   bash /workspace/debug/stack.sh up [nav2|agent]   |   bash /workspace/debug/stack.sh down [force]
#   (down refuses with exit 2 while an `up` is still running, unless `force`)
source /workspace/robot_ws/install/setup.bash
ARM=false; [ "${ARM_MOTORS:-false}" = true ] && ARM=true
D=/workspace/logs/stack; mkdir -p $D
# rtabmap prints "Not found word N" (VWDictionary::addWordRef) ~177,000 times while it loads the map: 22 MB of
# log in 3-4 minutes, right when the Jetson used to freeze (4 Dec 2026). Drop that one line before the file.
quiet() { grep -av --line-buffered 'Not found word'; }
case "$1" in
up)
  [ -n "$(pgrep -f 'ros2 launch')" ] && { echo "already running:"; pgrep -af 'ros2 launch'; exit 1; }
  # a second rtabmap opening rtabmap.db while the old one still saves corrupts it ("database disk image is malformed")
  [ -n "$(pgrep -f 'lib/rtabmap_slam/rtabmap')" ] && { echo "rtabmap still running (saving its database?) - wait, then retry"; exit 1; }
  # ONE STEP AT A TIME (4 Dec 2026): the Jetson froze (CPU watchdog reset) six times, mostly within ~2 min of
  # starting everything together. Each step now waits until the previous one really works (capped, so the whole
  # start stays inside scout-stack.service's TimeoutStartSec=300).
  # keep the last run's logs (a freeze/power loss reboots straight into a new start, which used to wipe them)
  for f in stage1 nav2 agent; do [ -s $D/$f.log ] && mv -f $D/$f.log $D/$f.prev.log; done
  # "starting" marker (5 Dec 2026): `down` refuses while it is here, because stopping during the start
  # (rtabmap loading its database) can corrupt rtabmap.db. Holds the PID of this script.
  echo $$ > $D/starting
  : > $D/stage1.log                                  # both Stage 1 parts append to it (tools grep this file)
  echo "$(date +%T) step 1/4: base controller, robot model, camera"
  setsid ros2 launch robot_base stage1_slam.launch.py part:=base motors_enabled:=$ARM require_release:=true $STAGE1_ARGS > >(quiet >> $D/stage1.log) 2>&1 & echo $! > $D/stage1.pid
  sleep 8
  t=$SECONDS; cam=no
  while [ $((SECONDS - t)) -lt 60 ]; do
    python3 /workspace/debug/cam_check.py 4 0.5 >/dev/null 2>&1 && { cam=yes; break; }
  done
  [ $cam = yes ] && echo "$(date +%T) camera streaming" \
    || echo "$(date +%T) WARNING: camera not streaming after 60 s (unplug/replug the L515); starting the rest anyway, safety holds a stop"
  sleep 3
  echo "$(date +%T) step 2/4: visual odometry, EKF, map (rtabmap)"
  setsid ros2 launch robot_base stage1_slam.launch.py part:=slam check_running:=false $STAGE1_ARGS > >(quiet >> $D/stage1.log) 2>&1 & echo $! > $D/slam.pid
  t=$SECONDS                                         # rtabmap ready = its first "rtabmap (N): Rate=..." line
  until grep -aq 'rtabmap (' $D/stage1.log || [ $((SECONDS - t)) -gt 120 ]; do sleep 2; done
  grep -aq 'rtabmap (' $D/stage1.log && echo "$(date +%T) map running" \
    || echo "$(date +%T) map still loading after 120 s (big rtabmap.db?); going on"
  sleep 3
  echo "$(date +%T) step 3/4: navigation + safety"
  setsid ros2 launch nav2_scout nav2_scout.launch.py mode:=odom enable_motion:=$ARM require_release:=true > $D/nav2.log 2>&1 & echo $! > $D/nav2.pid
  t=$SECONDS
  until grep -aqE 'Managed nodes are active|gate state' $D/nav2.log || [ $((SECONDS - t)) -gt 40 ]; do sleep 2; done
  if [ "$2" = agent ]; then sleep 5
    echo "$(date +%T) step 4/4: agents"
    # nice 10: the agents (8 Python nodes, started a couple of seconds apart by the launch file) give way to the
    # camera, odometry, Nav2 and safety; their start pushed the load from ~2 to 24 (4 Dec 2026)
    nice -n 10 setsid ros2 launch agent_nodes agent_system.launch.py map_frame:=odom > $D/agent.log 2>&1 & echo $! > $D/agent.pid; fi
  rm -f $D/starting
  echo up;;
down)
  # never while the stack is still starting (marker left by `up`; a stale marker whose script is gone is ignored)
  if [ -f $D/starting ] && kill -0 "$(cat $D/starting)" 2>/dev/null && [ "$2" != force ]; then
    echo "STARTING: the stack is still starting (map loading); not stopped. Try again once it is up."; exit 2; fi
  rm -f $D/starting
  for n in agent nav2 slam stage1; do [ -f $D/$n.pid ] && { kill -INT -- -$(cat $D/$n.pid) 2>/dev/null; rm $D/$n.pid; sleep 8; }; done
  # rtabmap writes its whole database on shutdown (can take >10 s on a big map). Ask it nicely (also one started
  # by hand outside the launch) and WAIT up to 30 s: killing it mid-save, or starting a new one, corrupts rtabmap.db.
  pkill -INT -f 'lib/rtabmap_slam/rtabmap' 2>/dev/null
  for i in $(seq 1 30); do pgrep -f 'lib/rtabmap_slam/rtabmap' >/dev/null || break; sleep 1; done
  pgrep -f 'lib/rtabmap_slam/rtabmap' >/dev/null && echo "WARNING: rtabmap still saving after 30 s; sending TERM (it saves on TERM too)"
  pkill -TERM -f "agent_nodes/lib|scout_safety/lib|nav2_|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|depthimage|robot_base/base_controller|robot_base/gyro_bias|scout_cpp/gyro_bias|rtabmap|robot_state_publisher|realsense2_camera_node|ekf_node" 2>/dev/null; sleep 2
  left=$(pgrep -af "agent_nodes/lib|scout_safety/lib|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|lifecycle_manager|depthimage|base_controller|gyro_bias|rtabmap|realsense2_camera_node|ekf_node|robot_state_publisher|ros2 launch" | grep -v pgrep)
  [ -z "$left" ] && echo "all stopped" || echo "STILL RUNNING: $left";;
esac
