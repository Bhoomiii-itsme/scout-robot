#!/usr/bin/env bash
# HOST (Jetson): start/stop the web test view (map + depth) in the scout_auto container.
# It is view-only: commands go over the radio link (radio_link). Motion locks are not touched.
#   bash run_web_console.sh start [extra ros args, e.g. "-p floor_sensor_fitted:=true"]
#   bash run_web_console.sh stop | status
# Uses the same loopback DDS config as the stack (debug/cyclonedds_localhost.xml).
XML=${CYCLONE_XML:-/workspace/debug/cyclonedds_localhost.xml}
LOG=/workspace/logs/web_console.log
case "${1:-start}" in
start)
  docker exec scout_auto pgrep -f "scout_web/web_console" >/dev/null && { echo "already running"; exit 0; }
  docker exec -d -e CYCLONEDDS_URI=file://$XML scout_auto bash -c \
    "source /workspace/robot_ws/install/setup.bash; exec ros2 run scout_web web_console --ros-args ${2:-} > $LOG 2>&1"
  sleep 4; docker exec scout_auto tail -3 $LOG
  echo "open http://192.168.55.1:8080/ (USB link) or http://<jetson-wifi-ip>:8080/";;
stop)
  docker exec scout_auto pkill -INT -f "scout_web/web_console" || { echo "not running"; exit 0; }
  for i in 1 2 3 4 5 6 7 8 9 10; do docker exec scout_auto pgrep -f "scout_web/web_console" >/dev/null || break; sleep 1; done
  docker exec scout_auto pkill -KILL -f "scout_web/web_console" 2>/dev/null; echo stopped;;
status) docker exec scout_auto pgrep -af "scout_web/web_console" || echo "not running";;
esac
