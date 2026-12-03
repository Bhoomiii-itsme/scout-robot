#!/usr/bin/env bash
# HOST (Jetson): start/stop the LoRa text link in the scout_auto container.
#   bash run_lora_link.sh start [ros args, e.g. "-p port:=/dev/ttyUSB0 -p baud:=9600 -p mode:=transparent -p pin:=1234"]
#   bash run_lora_link.sh stop | status
# allow_motion_commands stays false unless you pass it AND both motor locks are off.
XML=${CYCLONE_XML:-/workspace/debug/cyclonedds_localhost.xml}
LOG=/workspace/logs/lora_link.log
case "${1:-start}" in
start)
  docker exec scout_auto pgrep -f "scout_web/lora_link" >/dev/null && { echo "already running"; exit 0; }
  docker exec -d -e CYCLONEDDS_URI=file://$XML scout_auto bash -c \
    "source /workspace/robot_ws/install/setup.bash; exec ros2 run scout_web lora_link --ros-args ${2:-} > $LOG 2>&1"
  sleep 4; docker exec scout_auto tail -3 $LOG;;
stop)
  docker exec scout_auto pkill -INT -f "scout_web/lora_link" || { echo "not running"; exit 0; }
  for i in 1 2 3 4 5 6 7 8 9 10; do docker exec scout_auto pgrep -f "scout_web/lora_link" >/dev/null || break; sleep 1; done
  docker exec scout_auto pkill -KILL -f "scout_web/lora_link" 2>/dev/null; echo stopped;;
status) docker exec scout_auto pgrep -af "scout_web/lora_link" || echo "not running";;
esac
