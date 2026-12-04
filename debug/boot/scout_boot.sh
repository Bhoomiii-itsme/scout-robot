#!/usr/bin/env bash
# HOST (Jetson): boot sequence for Scout, called by the systemd units in scripts/systemd/.
#   scout_boot.sh vlm    start the VLM node in vlm-transformer and wait until its models are loaded
#   scout_boot.sh stack  start the LOCKED stack (Stage 1 + Nav2 + safety + agents) in scout_auto
#   scout_boot.sh radio  start radio_link (ESP-NOW): asks the operator "Start exploring the area now?"
#   scout_boot.sh web    start the map/depth test server (only useful when the Jetson has a network)
#   scout_boot.sh stop-<vlm|stack|radio|web>
#   scout_boot.sh cam-fix  camera dead (0 Hz)? stop the stack, power-cycle the L515's USB port, start the stack
#                          (the software version of "unplug the camera, replug, restart scout-stack"; no sudo)
# SAFETY: motors stay locked unless ARM_MOTORS=true in /etc/default/scout-robot. Even armed, they move only
# while the operator has released motion on the website; STOP or a lost radio link locks them again.
# Settings: /etc/default/scout-robot (optional), e.g.
#   STAGE1_ARGS="delete_db:=false"   (default: keep the saved map; delete_db:=true starts a fresh map each boot)
#   VLM_MODEL=kd                      (kd = distilled SmolVLM-256M, smol500 = SmolVLM-500M)
#   RADIO_ARGS=""                     (extra radio_link ros args)
#   ARM_MOTORS=false                  true = arm the motors: they then move only after the operator's yes to
#                                     "Start exploring" / "Continue"; STOP or a lost radio link locks them again
#   CAM_POWER_CYCLE=false             true = power-cycle the L515's USB hub port before the stack starts
#   CAM_WATCHDOG=false                true = after the stack is up, check the camera streams; if dead, cam-fix once
set -u
[ -f /etc/default/scout-robot ] && . /etc/default/scout-robot
HERE=$(cd "$(dirname "$0")/.." && pwd)                 # .../capstone_slam/debug
STAGE1_ARGS=${STAGE1_ARGS:-delete_db:=false}
STAGE1_ARGS="$STAGE1_ARGS ${STAGE1_EXTRA:-}"   # one-off extra launch args, e.g. STAGE1_EXTRA=cam_reset:=false
VLM_MODEL=${VLM_MODEL:-kd}
RADIO_ARGS=${RADIO_ARGS:-}
ARM_MOTORS=${ARM_MOTORS:-false}
CAM_POWER_CYCLE=${CAM_POWER_CYCLE:-false}
CAM_WATCHDOG=${CAM_WATCHDOG:-false}
XML=cyclonedds_localhost.xml
log() { echo "$(date '+%F %T') scout_boot: $*"; }
ROSENV="source /opt/ros/humble/install/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///workspace/debug/$XML"

# L515 cold-boot fix (4 Dec 2026): after a boot the camera often enumerates but streams 0 Hz until its cable is
# re-plugged. cam_power_cycle.py does that in software (hub port power off/on); nothing may hold the camera.
cam_cycle() {
  docker exec scout_auto python3 /workspace/debug/cam_power_cycle.py 2>&1 | while read -r l; do log "$l"; done
}
cam_ok() {   # colour and depth both streaming (15 s sample)
  local out; out=$(docker exec scout_auto bash -c "$ROSENV; python3 /workspace/debug/cam_check.py 15 0.5" 2>&1)
  local rc=$?; log "$(echo "$out" | tail -1)"; return $rc
}
stack_up() {
  docker exec -e CYCLONEDDS_URI=file:///workspace/debug/$XML -e STAGE1_ARGS="$STAGE1_ARGS" -e ARM_MOTORS="$ARM_MOTORS" scout_auto \
    bash /workspace/debug/stack.sh up agent
  local rc=$?; [ $rc -eq 1 ] && docker exec scout_auto pgrep -f "ros2 launch" >/dev/null && rc=0   # already running
  return $rc
}
cam_fix() {   # stack down (waits for rtabmap to save), power-cycle the camera, stack up, check
  log "camera fix: stopping the stack"
  docker exec scout_auto bash /workspace/debug/stack.sh down
  cam_cycle
  log "camera fix: starting the stack"
  stack_up || return 1
  cam_ok
}

wait_docker() {
  for i in $(seq 1 60); do docker info >/dev/null 2>&1 && return 0; sleep 2; done
  log "docker not ready"; return 1
}
container_up() {   # start a stopped container and wait until exec works
  docker start "$1" >/dev/null || return 1
  for i in $(seq 1 30); do docker exec "$1" true 2>/dev/null && return 0; sleep 1; done
  return 1
}

case "${1:-}" in
vlm)
  wait_docker || exit 1
  container_up vlm-transformer || { log "vlm-transformer will not start"; exit 1; }
  VLOG=/workspace/capstone_slam/logs/boot/vlm.log
  docker exec vlm-transformer bash -c "mkdir -p /workspace/capstone_slam/logs/boot"
  if docker exec vlm-transformer pgrep -f "[s]molvlm_kd_ros_node.py" >/dev/null; then log "VLM already running"; exit 0; fi
  docker exec vlm-transformer bash -c "rm -f $VLOG"      # a stale log would fake the models-ready check
  log "starting VLM ($VLM_MODEL); RAM $(free -m | awk '/Mem:/{print $7" MB available"}')"
  docker exec -d -e CYCLONEDDS_URI=file:///workspace/capstone_slam/debug/$XML vlm-transformer bash -c \
    "source /opt/ros/humble/install/setup.bash; cd /workspace/vlm/python_files; exec python3 -u smolvlm_kd_ros_node.py --model $VLM_MODEL > $VLOG 2>&1"
  for i in $(seq 1 72); do                               # up to 6 min
    docker exec vlm-transformer grep -q "models ready" $VLOG 2>/dev/null && { log "VLM models ready"; exit 0; }
    docker exec vlm-transformer grep -q "Traceback\|Error" $VLOG 2>/dev/null && break
    docker exec vlm-transformer pgrep -f "[s]molvlm_kd_ros_node.py" >/dev/null || { sleep 2; break; }
    sleep 5
  done
  log "VLM did not load:"; docker exec vlm-transformer tail -5 $VLOG
  exit 1;;
stop-vlm)
  docker exec vlm-transformer pkill -INT -f "[s]molvlm_kd_ros_node.py" 2>/dev/null
  sleep 3; docker exec vlm-transformer pkill -KILL -f "[s]molvlm_kd_ros_node.py" 2>/dev/null; exit 0;;
stack)
  wait_docker || exit 1
  container_up scout_auto || { log "scout_auto will not start"; exit 1; }
  if docker exec scout_auto pgrep -f "ros2 launch" >/dev/null; then log "stack already running"; exit 0; fi
  [ "$CAM_POWER_CYCLE" = true ] && cam_cycle
  log "starting the stack (ARM_MOTORS=$ARM_MOTORS, STAGE1_ARGS=$STAGE1_ARGS)"
  stack_up; rc=$?
  # checked in the background so a slow fix never runs into the unit's TimeoutStartSec (oneshot +
  # RemainAfterExit keeps it running; its lines still go to the journal of scout-stack)
  [ $rc -eq 0 ] && [ "$CAM_WATCHDOG" = true ] && setsid bash "$0" cam-watch < /dev/null &
  exit $rc;;
cam-watch)
  sleep 20                                  # give the driver time to start streaming
  cam_ok && exit 0
  log "camera not streaming after start: power-cycling it and restarting the stack (once)"
  cam_fix || log "camera STILL not streaming: unplug/replug the L515 by hand, then run: scout_boot.sh cam-fix"
  exit 0;;
cam-fix)
  wait_docker || exit 1
  container_up scout_auto || exit 1
  cam_fix; exit $?;;
stop-stack)
  docker exec scout_auto bash /workspace/debug/stack.sh down; exit 0;;
radio)
  wait_docker || exit 1
  container_up scout_auto || exit 1
  bash "$HERE/run_radio_link.sh" start "$RADIO_ARGS"; exit 0;;
stop-radio)
  bash "$HERE/run_radio_link.sh" stop; exit 0;;
web)
  wait_docker || exit 1
  container_up scout_auto || exit 1
  bash "$HERE/run_web_console.sh" start; exit 0;;
stop-web)
  bash "$HERE/run_web_console.sh" stop; exit 0;;
*) echo "usage: $0 vlm|stack|radio|web|cam-fix|stop-vlm|stop-stack|stop-radio|stop-web"; exit 2;;
esac
