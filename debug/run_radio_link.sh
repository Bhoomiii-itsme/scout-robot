#!/usr/bin/env bash
# HOST (Jetson): start/stop the radio text link (ESP-NOW bridge or LoRa) in the scout_auto container.
#   bash run_radio_link.sh start [ros args, e.g. "-p port:=auto -p mode:=espnow" (LoRa: "-p port:=/dev/ttyUSB0 -p baud:=9600 -p mode:=transparent -p min_gap_s:=1.0 -p max_line:=200")]
#   bash run_radio_link.sh stop | status
# allow_motion_commands stays false unless you pass it AND both motor locks are off.
XML=${CYCLONE_XML:-/workspace/debug/cyclonedds_localhost.xml}
LOG=/workspace/logs/radio_link.log
case "${1:-start}" in
start)
  docker exec scout_auto pgrep -f "scout_web/radio_link" >/dev/null && { echo "already running"; exit 0; }
  docker exec -d -e CYCLONEDDS_URI=file://$XML scout_auto bash -c \
    "source /workspace/robot_ws/install/setup.bash; exec ros2 run scout_web radio_link --ros-args ${2:-} > $LOG 2>&1"
  docker exec scout_auto pgrep -f "scout_web/operator_drive" >/dev/null || docker exec -d -e CYCLONEDDS_URI=file://$XML scout_auto bash -c \
    "source /workspace/robot_ws/install/setup.bash; exec ros2 run scout_web operator_drive > /workspace/logs/operator_drive.log 2>&1"
  sleep 4; docker exec scout_auto tail -3 $LOG;;
stop)
  docker exec scout_auto pkill -INT -f "scout_web/operator_drive"
  docker exec scout_auto pkill -INT -f "scout_web/radio_link" || { echo "not running"; exit 0; }
  for i in 1 2 3 4 5 6 7 8 9 10; do docker exec scout_auto pgrep -f "scout_web/radio_link" >/dev/null || break; sleep 1; done
  docker exec scout_auto pkill -KILL -f "scout_web/radio_link" 2>/dev/null; echo stopped;;
status) docker exec scout_auto pgrep -af "scout_web/radio_link" || echo "not running";;
esac
