#!/usr/bin/env bash
# Checks a running stage 1 stack: nodes, topic rates, TF links, logs, system load.
#
# Run in a SECOND terminal inside the container, after a stage1 launch script is up:
#     docker exec -it scout_auto bash
#     bash /workspace/check_stage1.sh
#
# Options:
#     --rtabmap | --no-rtabmap   force the expected variant (default: auto-detect from running nodes)
#                                Use --rtabmap when you launched with rtabmap, so a dead rtabmap shows as FAIL.
# Environment:
#     SAMPLE=8         seconds measured per topic (default 8)
#     CAM_FPS=15       color fps the stack was launched with (default 15, same as the launcher).
#                      If you launched with a different CAM_FPS, run this with the same value.
#     WITH_IMAGES=1    also try the big image topics (can show NO MSG and loads the board; default off)
#
# Topics are measured one at a time. Image topics are skipped by default because a Python
# subscriber cannot keep up with them. camera_info is published once per frame, so its rate
# is the camera frame rate.

for ws in /workspace/deps_ws /workspace/robot_ws; do
  [ -f "$ws/install/setup.bash" ] && source "$ws/install/setup.bash"
done
command -v ros2 >/dev/null 2>&1 || { echo "ERROR: ros2 not found. Check the workspace setup.bash files."; exit 1; }

SAMPLE=${SAMPLE:-8}
LATEST=/workspace/logs/stage1_latest
PASS=0; WARN=0; FAIL=0
ok()    { echo "  [PASS] $*"; PASS=$((PASS + 1)); }
warn_() { echo "  [WARN] $*"; WARN=$((WARN + 1)); }
fail()  { echo "  [FAIL] $*"; FAIL=$((FAIL + 1)); }
info()  { echo "  [info] $*"; }
section() { echo; echo "=== $* ==="; }

# thresholds follow the camera fps the launcher used
CAM_FPS=${CAM_FPS:-15}
CAM_PASS=$(awk -v f="$CAM_FPS" 'BEGIN{printf "%.1f", f*0.9}')   # 15 fps -> 13.5
CAM_WARN=$(awk -v f="$CAM_FPS" 'BEGIN{printf "%.1f", f*0.5}')   # 15 fps -> 7.5
VO_PASS=$(awk -v f="$CAM_FPS" 'BEGIN{printf "%.1f", f*0.5}')    # 15 fps -> 7.5
VO_WARN=$(awk -v f="$CAM_FPS" 'BEGIN{printf "%.1f", f*0.3}')    # 15 fps -> 4.5

echo "Stage 1 check   $(date)   sample=${SAMPLE}s per topic   camera fps=${CAM_FPS}"

NODES=$(ros2 node list 2>/dev/null)
EXPECT_RTAB=auto
case "$1" in --rtabmap) EXPECT_RTAB=1 ;; --no-rtabmap) EXPECT_RTAB=0 ;; esac
if [ "$EXPECT_RTAB" = auto ]; then
  echo "$NODES" | grep -q rtabmap && EXPECT_RTAB=1 || EXPECT_RTAB=0
fi
echo "Expecting rtabmap: $([ "$EXPECT_RTAB" = 1 ] && echo YES || echo NO)"

# ---------------- nodes ----------------
section "NODES"
check_node() {   # check_node <pattern> <label>
  if echo "$NODES" | grep -qi "$1"; then ok "node $2 running"; else fail "node $2 NOT running"; fi
}
check_node base_controller base_controller
check_node robot_state_publisher robot_state_publisher
check_node '/camera/camera' camera
check_node camera_watch camera_watch
check_node rgbd_odometry rgbd_odometry
check_node ekf ekf
[ "$EXPECT_RTAB" = 1 ] && check_node rtabmap rtabmap

# ---------------- topic rates ----------------
section "TOPIC RATES (one at a time)"
check_rate() {   # check_rate <topic> <pass_min> <warn_min> <note>
  local r
  r=$(timeout "$SAMPLE" ros2 topic hz "$1" 2>/dev/null | grep "average rate" | tail -1 | awk '{printf "%.1f", $3}')
  if [ -z "$r" ]; then fail "$1   NO MSG in ${SAMPLE}s"; return; fi
  if awk "BEGIN{exit !($r >= $2)}"; then
    ok "$1   ${r} Hz  (expected >= $2)"
  elif awk "BEGIN{exit !($r >= $3)}"; then
    warn_ "$1   ${r} Hz  (expected >= $2) $4"
  else
    fail "$1   ${r} Hz  (expected >= $2) $4"
  fi
}
check_rate /wheel/odom                          45 30 ""
check_rate /joint_states                        45 30 ""
check_rate /camera/imu                          90 60 ""
check_rate /camera/color/camera_info            "$CAM_PASS" "$CAM_WARN" "(camera frame rate; a value that keeps falling below the set fps points to load or USB trouble)"
check_rate /camera/aligned_depth_to_color/camera_info "$CAM_PASS" "$CAM_WARN" ""
check_rate /vo                                  "$VO_PASS" "$VO_WARN" "(VO follows the camera rate)"
check_rate /odometry/filtered                   18 10 ""
if [ "$EXPECT_RTAB" = 1 ]; then
  check_rate /info                              0.8 0.4 "(rtabmap detection rate is about 1 Hz)"
  r=$(timeout "$SAMPLE" ros2 topic hz /map 2>/dev/null | grep "average rate" | tail -1 | awk '{printf "%.2f", $3}')
  if [ -n "$r" ]; then info "/map   $r Hz"; else info "/map   NO MSG (normal while the robot has not moved; drive with teleop)"; fi
fi
if [ "${WITH_IMAGES:-0}" = 1 ]; then
  check_rate /camera/color/image_raw "$CAM_PASS" "$CAM_WARN" "(big topic; the Python tool may under-measure)"
  check_rate /camera/aligned_depth_to_color/image_raw "$CAM_PASS" "$CAM_WARN" "(big topic; the Python tool may under-measure)"
fi

# ---------------- TF ----------------
section "TF LINKS"
check_tf() {   # check_tf <parent> <child>
  local out t
  out=$(timeout 6 ros2 run tf2_ros tf2_echo "$1" "$2" 2>/dev/null)
  if echo "$out" | grep -q "At time"; then
    t=$(echo "$out" | grep -m1 "Translation")
    ok "TF $1 -> $2   $t"
  else
    fail "TF $1 -> $2   MISSING"
  fi
}
check_tf odom base_footprint
check_tf base_link camera_color_optical_frame
[ "$EXPECT_RTAB" = 1 ] && check_tf map odom

# ---------------- logs ----------------
section "LOGS ($(readlink -f "$LATEST" 2>/dev/null || echo 'no stage1_latest link'))"
if [ -d "$LATEST" ]; then
  W=$(grep -c -i watchdog "$LATEST/camera.log" 2>/dev/null)
  if [ "${W:-0}" -eq 0 ]; then ok "camera UVC watchdog events: 0"; else warn_ "camera UVC watchdog events: $W  (see $LATEST/camera.log)"; fi

  # camera stall history from the launcher's watchdog
  if [ -f "$LATEST/camera_stalled" ]; then
    fail "camera is STALLED right now. See $LATEST/camera_watch.log"
  fi
  if [ -f "$LATEST/camera_watch.log" ]; then
    S=$(grep -c "CAMERA STALLED" "$LATEST/camera_watch.log" 2>/dev/null)
    if [ "${S:-0}" -eq 0 ]; then
      ok "camera stalls since launch: 0"
    else
      warn_ "camera stalls since launch: $S  (see $LATEST/camera_watch.log)"
      info "last stall events:"
      grep -E "CAMERA STALLED|CAMERA RECOVERED" "$LATEST/camera_watch.log" | tail -n 4 | sed 's/^/           /'
    fi
  else
    info "no camera_watch.log (was this run started with the new launcher?)"
  fi

  Q=$(grep quality "$LATEST/vo.log" 2>/dev/null | tail -1)
  if [ -n "$Q" ]; then
    info "VO last: $(echo "$Q" | sed 's/.*Odom: //')"
    echo "$Q" | grep -q 'quality=0,' && warn_ "VO quality is 0 (point the camera at a textured scene; check depth with depth_check2.py)"
  else
    info "no VO quality line in the log yet"
  fi
  if [ "$EXPECT_RTAB" = 1 ]; then
    N=$(grep -c "only NaN" "$LATEST/rtabmap.log" 2>/dev/null)
    if [ "${N:-0}" -eq 0 ]; then ok "rtabmap NaN-depth warnings: 0"; else warn_ "rtabmap NaN-depth warnings: $N  (depth has no valid pixels in view)"; fi
  fi
  for f in base rsp vo ekf rtabmap; do
    [ -f "$LATEST/$f.log" ] && info "$f.log: $(grep -c -i -E 'error|exception|traceback' "$LATEST/$f.log") lines mentioning error/exception"
  done
else
  info "no $LATEST directory; start the stack with a stage1 launch script to get log checks"
fi

# ---------------- system ----------------
section "SYSTEM"
echo "  RAM  $(free -m | awk '/Mem:/{printf "%d/%d MB used", $3, $2}')"
echo "  Temp $(cat /sys/devices/virtual/thermal/thermal_zone*/temp 2>/dev/null | sort -n | tail -1 | awk '{printf "%.1f C max", $1/1000}')"
echo "  Top processes by CPU:"
top -b -n1 -o %CPU 2>/dev/null | sed -n '7,13p' | awk '{printf "    %-8s %5s%% CPU  %s\n", $1, $9, $12}'

# ---------------- summary ----------------
section "SUMMARY"
echo "  PASS=$PASS  WARN=$WARN  FAIL=$FAIL"
if   [ "$FAIL" -gt 0 ]; then echo "  RESULT: FAIL. Fix the [FAIL] lines above first."; exit 1
elif [ "$WARN" -gt 0 ]; then echo "  RESULT: OK WITH WARNINGS."; exit 0
else echo "  RESULT: ALL GOOD."; exit 0
fi
