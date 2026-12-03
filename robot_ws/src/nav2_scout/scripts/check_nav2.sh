#!/usr/bin/env bash
# Read-only health check for the Nav2 bring-up. It NEVER moves the robot.
# Run inside the scout_auto container, in a second shell, with the stage-1 stack running.
#
#   bash check_nav2.sh pre      before launching Nav2: odometry, TF, camera, scan, cmd_vel
#   bash check_nav2.sh post     after launching Nav2: lifecycle states, action server, costmaps
#
# Prints [OK] / [FAIL] / [WARN] per check and what to do about each failure.
for f in /opt/ros/humble/install/setup.bash /opt/ros/humble/setup.bash; do [ -f "$f" ] && { source "$f"; break; }; done
[ -f /workspace/deps_ws/install/setup.bash ] && source /workspace/deps_ws/install/setup.bash
[ -f /workspace/robot_ws/install/setup.bash ] && source /workspace/robot_ws/install/setup.bash
set -u
# ros2 CLI calls take 6-8 s on the Xavier while Stage 1 + Nav2 run; CHECK_TIMEOUT overrides
CT=${CHECK_TIMEOUT:-20}

ODOM="${ODOM_TOPIC:-/odometry/filtered}"
DEPTH="${DEPTH_TOPIC:-/camera/aligned_depth_to_color/image_raw}"
MODE="${1:-pre}"
fails=0

ok()   { printf '  \033[32m[OK]\033[0m   %s\n' "$*"; }
bad()  { printf '  \033[31m[FAIL]\033[0m %s\n' "$*"; fails=$((fails+1)); }
note() { printf '  \033[33m[WARN]\033[0m %s\n' "$*"; }

topic_once() { timeout "${2:-$CT}" ros2 topic echo --once "$1" 2>/dev/null; }

tf_ok() {  # tf_ok parent child
  timeout $CT ros2 run tf2_ros tf2_echo "$1" "$2" 2>/dev/null | grep -q "Translation"
}

hz() {  # hz topic  -> average rate or empty
  timeout $CT ros2 topic hz "$1" 2>/dev/null | awk '/average rate/ {print $3; exit}'
}

if [ "$MODE" = "pre" ]; then
  echo "== TF =="
  for pair in "odom base_link" "base_link camera_link"; do
    set -- $pair
    if tf_ok "$1" "$2"; then ok "TF $1 -> $2"; else bad "no TF $1 -> $2 (stage-1 launch + robot_state_publisher must be running)"; fi
  done
  if tf_ok map odom; then ok "TF map -> odom (only needed for mode:=map)"; else note "no map->odom: fine for the default mode:=odom"; fi

  echo "== odometry =="
  r=$(hz "$ODOM")
  if [ -n "$r" ]; then ok "$ODOM publishing at ~${r} Hz"; else bad "$ODOM is silent (EKF not running?)"; fi
  echo "     GATE: Nav2 needs a working YAW. Rotate the robot by hand ~90 deg and watch"
  echo "           ros2 topic echo $ODOM --field pose.pose.orientation  - z/w must change."
  echo "           (Stage-1 log: yaw was exactly 0 after a drive. If it still is, fix that first.)"

  echo "== camera / scan =="
  q=$(ros2 topic info -v "$DEPTH" 2>/dev/null | grep -i -m1 "Reliability")
  if [ -z "$q" ]; then bad "no publisher on $DEPTH"; else
    echo "     publisher QoS: $q"
    if echo "$q" | grep -qi "BEST_EFFORT"; then
      bad "camera depth is BEST_EFFORT but depthimage_to_laserscan subscribes RELIABLE -> /scan stays empty. Relaunch the camera with depth_qos:=SYSTEM_DEFAULT (or set the stage-1 realsense yaml)."
    else ok "depth QoS is compatible with depthimage_to_laserscan"; fi
  fi
  if ros2 topic list 2>/dev/null | grep -qx "/scan"; then
    s=$(topic_once /scan 8)
    if [ -n "$s" ]; then ok "/scan is publishing"; else bad "/scan topic exists but no messages"; fi
  else note "/scan not present yet (it appears when nav2_scout.launch.py runs with use_depth_to_scan:=true)"; fi

  echo "== cmd_vel =="
  n=$(ros2 topic info /cmd_vel 2>/dev/null | awk '/Subscription count/ {print $3}')
  if [ "${n:-0}" -ge 1 ]; then ok "/cmd_vel has $n subscriber(s) (base_controller)"; else bad "nobody subscribes /cmd_vel - base_controller is not running"; fi
fi

if [ "$MODE" = "post" ]; then
  echo "== lifecycle =="
  for n in controller_server planner_server behavior_server bt_navigator velocity_smoother; do
    st=$(timeout $CT ros2 lifecycle get "/$n" 2>/dev/null | head -1)
    case "$st" in *active*) ok "$n: $st";; "") bad "$n not found";; *) bad "$n: $st (expected active)";; esac
  done
  echo "== action server =="
  if ros2 action list 2>/dev/null | grep -qx "/navigate_to_pose"; then ok "/navigate_to_pose action present"; else bad "/navigate_to_pose missing"; fi
  echo "== costmaps =="
  for c in /local_costmap/costmap /global_costmap/costmap; do
    if [ -n "$(topic_once $c)" ]; then ok "$c publishing"; else bad "$c not publishing"; fi
  done
  echo "== footprint =="
  if [ -n "$(topic_once /local_costmap/published_footprint)" ]; then ok "footprint published"; else note "no footprint message"; fi
  echo "== safety gate =="
  pubs=$(ros2 topic info -v /cmd_vel 2>/dev/null | awk '/Node name:/ {n=$3} /Endpoint type: PUBLISHER/ {print n}' | sort -u | tr '\n' ' ')
  case "$pubs" in
    "cmd_vel_gate ") ok "/cmd_vel is published only by cmd_vel_gate";;
    "") ok "/cmd_vel has no publisher yet (gate publishes only when unlocked)";;
    *) bad "/cmd_vel publishers: $pubs (only cmd_vel_gate may publish)";;
  esac
  gs=$(timeout $CT ros2 topic echo --once /cmd_vel_gate/state 2>/dev/null | awk '/data:/ {$1=""; print}')
  case "$gs" in *LOCKED*) ok "cmd_vel_gate state:$gs";; "") bad "no /cmd_vel_gate/state";; *) note "cmd_vel_gate state:$gs (motion is NOT locked)";; esac
  echo
  echo "Motion tests are NOT part of this check. They wait for explicit approval, wheels on blocks first."
fi

echo
if [ "$fails" -eq 0 ]; then echo "All checks passed."; else echo "$fails check(s) FAILED."; fi
exit "$fails"
