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
#     CAM_FPS=...      color frame rate, 640x480 (default 15; the L515 rejects 10)
#     DEPTH_FPS=...    depth frame rate, 640x480 (default 30)
#     CAM_STALL_SEC=.. seconds without a camera frame before it is reported as stopped (default 3)

USE_RTABMAP=1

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
CAM_FPS=${CAM_FPS:-15}
DEPTH_FPS=${DEPTH_FPS:-30}
CAM_STALL_SEC=${CAM_STALL_SEC:-3}
CAM_STALL_FLAG=$LOGDIR/camera_stalled
CAM_PID=""
CAM_STALL_REPORTED=0
# camera log lines that point to a USB / UVC / driver problem (used silently by the diagnosis)
CAM_PATTERN="watchdog|uvc.*(error|fail|timeout)|disconnect|didn't arrive|no frame|xioctl|resource busy|hardware notification|usb.*(error|fail|reset)"
rm -f "$CAM_STALL_FLAG"

PIDS=(); NAMES=(); declare -A WARNED
# alive/sig work on the whole process group when there is one (setsid), else on the single pid
alive() { kill -0 -- -"$1" 2>/dev/null || kill -0 "$1" 2>/dev/null; }
sig() { kill -"$1" -- -"$2" 2>/dev/null || kill -"$1" "$2" 2>/dev/null; }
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
  setsid "$@" > "$LOGDIR/$name.log" 2>&1 &   # own process group: cleanup reaches the real node, not just the ros2 wrapper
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
  for ((i = 0; i < n; i += 10)); do
    if timeout 10 ros2 topic echo --once --no-arr "$t" >/dev/null 2>&1; then
      log "  OK: $t is publishing"
      return 0
    fi
  done
  log "  WARNING: no message on $t after ${n}s (see $LOGDIR)"
  return 1
}

# Called when the camera stops publishing: works out whether it is the process, the USB link, or load.
diagnose_camera() {
  local proc="up" found=0 speed d hits load cores verdict
  log "!! CAMERA STOPPED PUBLISHING. Diagnosing..."

  # 1. is the camera node process alive?
  if [ -n "$CAM_PID" ] && kill -0 "$CAM_PID" 2>/dev/null; then
    log "   [process] camera node is still running"
  else
    proc="down"
    log "   [process] camera node has EXITED (see $LOGDIR/camera.log)"
  fi

  # 2. is the RealSense still on the USB bus, and at what speed?
  for d in /sys/bus/usb/devices/*; do
    [ "$(cat "$d/idVendor" 2>/dev/null)" = "8086" ] || continue
    found=1
    speed=$(cat "$d/speed" 2>/dev/null)
    log "   [usb] Intel device $(basename "$d") present (product $(cat "$d/idProduct" 2>/dev/null)), link speed ${speed} Mbps"
    if [ "${speed:-0}" -lt 5000 ] 2>/dev/null; then
      log "   [usb] WARNING: not running at USB3 speed (5000+). USB2 cannot carry this stream."
    fi
  done
  [ "$found" = 0 ] && log "   [usb] NO Intel RealSense device on the USB bus"

  # 3. CPU load
  load=$(cut -d' ' -f1 /proc/loadavg)
  cores=$(nproc)
  log "   [cpu] load average $load on $cores cores"

  # 4. USB/UVC related lines in the camera log (checked silently, used for the verdict only)
  hits=$(grep -iE "$CAM_PATTERN" "$LOGDIR/camera.log" 2>/dev/null | tail -n 5)

  # verdict
  if [ "$found" = 0 ]; then
    verdict="USB: the camera disappeared from the bus (cable, port, hub power, or the camera reset). Reseat the cable. On the host run: dmesg | tail -n 30"
  elif [ "$proc" = "down" ]; then
    verdict="NODE CRASH: the camera is still on USB but the driver node died. See $LOGDIR/camera.log"
  elif [ -n "$hits" ]; then
    verdict="USB/UVC STREAM STALL: the node is alive and the device is present but frames stopped, with UVC/USB errors in camera.log. Likely cable, bandwidth, or power."
  elif awk -v l="$load" -v c="$cores" 'BEGIN{exit !(l > c*0.9)}'; then
    verdict="CPU OVERLOAD: load is near or above the core count, so the camera node may be starved. Not clearly USB."
  else
    verdict="UNCLEAR: device and node are both alive, no USB errors logged, load is normal. Possible driver or firmware hang. Check camera.log, then try replugging."
  fi
  log "   >>> LIKELY CAUSE: $verdict"
}

# Called every loop: triggers the diagnosis once per stall.
camera_checks() {
  if [ -f "$CAM_STALL_FLAG" ]; then
    if [ "$CAM_STALL_REPORTED" = 0 ]; then
      CAM_STALL_REPORTED=1
      diagnose_camera
    fi
  else
    CAM_STALL_REPORTED=0
  fi
}

cleanup() {
  trap - INT TERM
  log "Stopping everything (reverse order)..."
  local i k
  for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
    log "  stopping ${NAMES[$i]}"
    sig INT "${PIDS[$i]}"
    for k in $(seq 15); do alive "${PIDS[$i]}" || break; sleep 1; done
    if alive "${PIDS[$i]}"; then sig TERM "${PIDS[$i]}"; sleep 2; fi
  done
  pkill -f realsense2_camera_node 2>/dev/null
  # final sweep: nothing from this stack may survive into the next run
  pkill -TERM -f "robot_base/base_controller|robot_state_publisher|rtabmap_odom/rgbd_odometry|robot_localization/ekf_node|rtabmap_slam/rtabmap" 2>/dev/null
  log "All stopped. Logs are in $LOGDIR"
  exit 0
}
trap cleanup INT TERM

# ---- banner ----
log "Stage 1 SLAM  (rtabmap: $([ "$USE_RTABMAP" = 1 ] && echo YES || echo NO))   color: 640x480@$CAM_FPS   depth: 640x480@$DEPTH_FPS   logs: $LOGDIR"
log "Make sure the camera sees a textured scene (not a blank wall, glass, or something closer than 30 cm)."

# 1. base controller (wheel odometry from the ESP32). It does NOT publish TF; the EKF owns odom->base_footprint.
start base ros2 run robot_base base_controller --ros-args -p serial_port:="$SERIAL_PORT"
wait_topic /wheel/odom 30

# 2. robot_state_publisher (URDF TF; VO needs base_link)
start rsp ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$RSP_PARAMS"
sleep 3

# 3. camera: color 640x480 @ CAM_FPS, depth 640x480 @ DEPTH_FPS, keep config_file (global_time_enabled)
start camera ros2 launch realsense2_camera rs_launch.py \
  camera_name:=camera camera_namespace:=camera \
  align_depth.enable:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2 \
  rgb_camera.profile:=640x480x$CAM_FPS depth_module.profile:=640x480x$DEPTH_FPS \
  config_file:="$CFG/realsense_l515.yaml"
CAM_PID=${PIDS[-1]}
wait_topic /camera/color/camera_info 40
wait_topic /camera/imu 20

# 3b. camera watchdog: reports when /camera/color/camera_info stops, and when it comes back
cat > "$LOGDIR/camera_watch.py" <<'PY'
import sys, os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo

flag, thr = sys.argv[1], float(sys.argv[2])
ts = lambda: time.strftime("%H:%M:%S")

class Watch(Node):
    def __init__(self):
        super().__init__("camera_watch")
        self.last = time.monotonic()
        self.got = False
        self.stalled = False
        self.next_note = 0.0
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.cb, qos_profile_sensor_data)
        self.create_timer(1.0, self.tick)

    def cb(self, msg):
        now = time.monotonic()
        if self.stalled:
            print(f"[{ts()}] CAMERA RECOVERED: publishing again after a {now - self.last:.1f}s gap", flush=True)
            self.stalled = False
            try:
                os.remove(flag)
            except FileNotFoundError:
                pass
        self.last = now
        self.got = True

    def tick(self):
        gap = time.monotonic() - self.last
        limit = thr if self.got else 60.0
        if gap > limit and not self.stalled:
            self.stalled = True
            self.next_note = gap + 10
            what = "no camera_info for" if self.got else "camera never published, waited"
            print(f"[{ts()}] !! CAMERA STALLED: {what} {gap:.1f}s", flush=True)
            open(flag, "w").close()
        elif self.stalled and gap > self.next_note:
            self.next_note = gap + 10
            print(f"[{ts()}] !! camera still stalled ({gap:.0f}s)", flush=True)

rclpy.init()
node = Watch()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass
PY
log "STARTING camera_watch"
python3 -u "$LOGDIR/camera_watch.py" "$CAM_STALL_FLAG" "$CAM_STALL_SEC" > >(tee -a "$LOGDIR/camera_watch.log") 2>&1 &
PIDS+=("$!"); NAMES+=("camera_watch")
sleep 2

# 4. visual odometry
start vo ros2 run rtabmap_odom rgbd_odometry --ros-args \
  -r rgb/image:=/camera/color/image_raw \
  -r depth/image:=/camera/aligned_depth_to_color/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info \
  -r odom:=/vo \
  -p frame_id:=base_link -p publish_tf:=false \
  -p approx_sync:=true -p sync_queue_size:=10 \
  -p "Vis/MaxFeatures:='600'"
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
    -p "Mem/ImagePreDecimation:='2'" \
    -p "Kp/MaxFeatures:='400'" \
    -p "Grid/RangeMax:='4'" \
    -p "RGBD/LinearUpdate:='0.1'" -p "RGBD/AngularUpdate:='0.1'" \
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

# keep running; warn once if a node dies; watch the camera
while true; do
  for i in "${!PIDS[@]}"; do
    if ! kill -0 "${PIDS[$i]}" 2>/dev/null && [ -z "${WARNED[${NAMES[$i]}]}" ]; then
      WARNED[${NAMES[$i]}]=1
      log "!! ${NAMES[$i]} has stopped. See $LOGDIR/${NAMES[$i]}.log"
      [ "${NAMES[$i]}" = camera ] && diagnose_camera
    fi
  done
  camera_checks
  sleep 5 &
  wait $!
done
