#!/usr/bin/env bash
# VARIANT: WITH rtabmap  (base -> rsp -> camera -> VO -> EKF -> rtabmap)
#
# Run INSIDE the container:
#     docker exec -it scout_auto bash
#     bash /workspace/stage1_slam_with_rtabmap.sh
#
# Do these on the Jetson HOST first (not in the container):
#     sudo nvpmodel -m 8 ; sudo jetson_clocks ; sudo nvpmodel -q   # must say MODE_20W_6CORE / 8
#     sudo date -s "YYYY-MM-DD HH:MM:00"                            # set clock BEFORE launching
#
# Ctrl+C stops everything in reverse order (rtabmap first, so it can save its database).
# Check script (second terminal):  bash /workspace/check_stage1.sh
# Teleop (third terminal):         bash /workspace/teleop.sh
#
# Options (environment variables):
#     KEEP_DB=1        keep the existing rtabmap database instead of deleting it (-d)
#     SERIAL_PORT=...  ESP32 serial port (default /dev/ttyTHS0)

USE_RTABMAP=0

# ---- workspaces (these chain the ROS underlay, so /opt/ros/humble/setup.bash is not sourced here) ----
for ws in /workspace/deps_ws /workspace/robot_ws; do
  [ -f "$ws/install/setup.bash" ] && source "$ws/install/setup.bash"
done
if ! command -v ros2 >/dev/null 2>&1; then
  echo "ERROR: ros2 not found after sourcing the workspaces."
  echo "       Check that /workspace/deps_ws/install/setup.bash and /workspace/robot_ws/install/setup.bash exist."
  exit 1
fi

# ---- settings ----
TS=$(date +%Y%m%d_%H%M%S)
LOGDIR=/workspace/logs/stage1_$TS
mkdir -p "$LOGDIR"
ln -sfn "$LOGDIR" /workspace/logs/stage1_latest
CFG=/workspace/robot_ws/src/robot_base/config
URDF=/workspace/robot_ws/src/robot_base/urdf/scout_robot.urdf
RSP_PARAMS=/workspace/rsp_params.yaml
SERIAL_PORT=${SERIAL_PORT:-/dev/ttyTHS0}
KEEP_DB=${KEEP_DB:-0}

PIDS=(); NAMES=(); declare -A WARNED
log() { echo "[$(date +%H:%M:%S)] $*"; }

# ---- pre-flight ----
if [ "$(date +%Y)" -lt 2024 ]; then
  echo "WARNING: the clock reads $(date)."
  echo "         Set it on the host BEFORE launching. Never change it while nodes are running."
  read -r -p "Continue anyway? [y/N] " a
  [ "$a" = "y" ] || exit 1
fi

if [ -n "$(ros2 node list 2>/dev/null)" ]; then
  echo "ERROR: ROS nodes are already running:"
  ros2 node list
  echo "Stop them first (e.g. pkill -INT -f ros2 ; sleep 5), then run this script again."
  exit 1
fi

[ -f "$URDF" ] || { echo "ERROR: URDF not found at $URDF"; exit 1; }
if [ ! -f "$RSP_PARAMS" ] || [ "$URDF" -nt "$RSP_PARAMS" ]; then
  log "Creating $RSP_PARAMS from the URDF"
  python3 - "$URDF" "$RSP_PARAMS" <<'PY'
import sys, json
urdf = open(sys.argv[1]).read()
open(sys.argv[2], "w").write(json.dumps({"robot_state_publisher": {"ros__parameters": {"robot_description": urdf}}}))
PY
fi

# ---- helpers ----
start() {   # start <name> <command...>
  local name=$1; shift
  log "STARTING $name"
  "$@" > "$LOGDIR/$name.log" 2>&1 &
  local pid=$!
  PIDS+=("$pid"); NAMES+=("$name")
  sleep 3
  if ! kill -0 "$pid" 2>/dev/null; then
    log "  !! $name EXITED right after start. Last log lines:"
    tail -n 15 "$LOGDIR/$name.log"
    cleanup
  fi
}

wait_topic() {   # wait_topic <topic> <seconds>
  local t=$1 n=${2:-30} i
  for ((i = 0; i < n; i += 3)); do
    if timeout 3 ros2 topic echo --once --no-arr "$t" >/dev/null 2>&1; then
      log "  OK: $t is publishing"
      return 0
    fi
  done
  log "  WARNING: no message on $t after ${n}s (see $LOGDIR)"
  return 1
}

cleanup() {
  trap - INT TERM
  log "Stopping everything (reverse order)..."
  local i k
  for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
    log "  stopping ${NAMES[$i]}"
    kill -INT "${PIDS[$i]}" 2>/dev/null
    for k in $(seq 15); do kill -0 "${PIDS[$i]}" 2>/dev/null || break; sleep 1; done
    if kill -0 "${PIDS[$i]}" 2>/dev/null; then kill -TERM "${PIDS[$i]}" 2>/dev/null; sleep 2; fi
  done
  pkill -f realsense2_camera_node 2>/dev/null
  log "All stopped. Logs are in $LOGDIR"
  exit 0
}
trap cleanup INT TERM

# ---- banner ----
log "Stage 1 SLAM  (rtabmap: $([ "$USE_RTABMAP" = 1 ] && echo YES || echo NO))   logs: $LOGDIR"
log "Make sure the camera sees a textured scene (not a blank wall, glass, or something closer than 30 cm)."

# 1. base controller (wheel odometry from the ESP32). It does NOT publish TF; the EKF owns odom->base_footprint.
start base ros2 run robot_base base_controller --ros-args -p serial_port:="$SERIAL_PORT"
wait_topic /wheel/odom 30

# 2. robot_state_publisher (URDF TF; VO needs base_link)
start rsp ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$RSP_PARAMS"
sleep 3

# 3. camera: color 640x480 @ 15, keep config_file (global_time_enabled)
start camera ros2 launch realsense2_camera rs_launch.py \
  camera_name:=camera camera_namespace:=camera \
  align_depth.enable:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2 \
  rgb_camera.profile:=640x480x15 depth_module.profile:=640x480x30 \
  config_file:="$CFG/realsense_l515.yaml"
wait_topic /camera/color/camera_info 40
wait_topic /camera/imu 20

# 4. visual odometry
start vo ros2 run rtabmap_odom rgbd_odometry --ros-args \
  -r rgb/image:=/camera/color/image_raw \
  -r depth/image:=/camera/aligned_depth_to_color/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info \
  -r odom:=/vo \
  -p frame_id:=base_link -p publish_tf:=false \
  -p approx_sync:=true -p sync_queue_size:=10
wait_topic /vo 40

# 5. EKF (fuses wheel odom, VO, IMU per ekf.yaml; publishes odom->base_footprint)
start ekf ros2 run robot_localization ekf_node --ros-args \
  --params-file "$CFG/ekf.yaml" -r odometry/filtered:=/odometry/filtered
wait_topic /odometry/filtered 30

# 6. rtabmap (publishes map->odom). -d deletes the old database unless KEEP_DB=1.
if [ "$USE_RTABMAP" = 1 ]; then
  RT_D=(-d)
  [ "$KEEP_DB" = 1 ] && RT_D=()
  start rtabmap ros2 run rtabmap_slam rtabmap "${RT_D[@]}" --ros-args \
    -p frame_id:=base_footprint -p odom_frame_id:=odom \
    -p subscribe_depth:=true -p approx_sync:=true -p sync_queue_size:=10 \
    -p "Reg/Force3DoF:='true'" -p "Optimizer/Slam2D:='true'" \
    -r rgb/image:=/camera/color/image_raw \
    -r depth/image:=/camera/aligned_depth_to_color/image_raw \
    -r rgb/camera_info:=/camera/color/camera_info
  wait_topic /info 40
fi

log "============================================================"
log "Stack is up. Open a second terminal in the container and run:"
log "    bash /workspace/check_stage1.sh"
log "For driving (third terminal):  bash /workspace/teleop.sh"
log "Ctrl+C here stops everything."
log "============================================================"

# keep running; warn once if a node dies
while true; do
  for i in "${!PIDS[@]}"; do
    if ! kill -0 "${PIDS[$i]}" 2>/dev/null && [ -z "${WARNED[${NAMES[$i]}]}" ]; then
      WARNED[${NAMES[$i]}]=1
      log "!! ${NAMES[$i]} has stopped. See $LOGDIR/${NAMES[$i]}.log"
    fi
  done
  sleep 5 &
  wait $!
done
