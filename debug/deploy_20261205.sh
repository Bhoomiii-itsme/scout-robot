#!/usr/bin/env bash
# LAPTOP: put the 5 Dec 2026 fixes on Scout and rebuild. Run it with the stack DOWN (or not started yet):
#   bash debug/deploy_20261205.sh
# Copies files only (old ones kept as *.pre_20261205), rebuilds the four packages, installs the power logger.
# Already on the Jetson from the night itself: the VLM node, radio_link/STOP, voice, parser, stack.sh guard, logger.
# New since then: Nav2 timeouts/recoveries, explorer release timeout, L515 gyro 200 Hz.
# Restart afterwards:  sudo systemctl restart scout-radio scout-web scout-stack  (VLM: scout-vlm, before the stack)
set -e
cd "$(dirname "$0")/.."
J=${JETSON:-nvidia@192.168.55.1}
R=Desktop/Scout_robot/capstone_slam
ssh -o ConnectTimeout=5 $J true || { echo "Jetson not reachable at $J"; exit 1; }
if ssh $J 'docker exec scout_auto pgrep -f "ros2 launch" >/dev/null'; then
  echo "The stack is running: stop it first (docker exec scout_auto bash /workspace/debug/stack.sh down)"; exit 1; fi
FILES="debug/stack.sh debug/power_log.sh
robot_ws/src/agent_nodes/agent_nodes/query_node.py robot_ws/src/agent_nodes/agent_nodes/intent_parser.py
robot_ws/src/agent_nodes/agent_nodes/frontier_explorer.py robot_ws/src/agent_nodes/tests/test_intent_parser.py
robot_ws/src/scout_web/scout_web/radio_link.py robot_ws/src/scout_web/static/stt.js
robot_ws/src/scout_web/operator_site/operator.js robot_ws/src/scout_web/operator_site/index.html
robot_ws/src/nav2_scout/config/nav2_params_odom.yaml robot_ws/src/nav2_scout/config/nav2_params_map.yaml
robot_ws/src/nav2_scout/behavior_trees/navigate_no_backup.xml
robot_ws/src/nav2_scout/behavior_trees/navigate_through_poses_no_backup.xml
robot_ws/src/robot_base/config/realsense_l515.yaml"
for f in $FILES; do
  ssh $J "[ -f $R/$f ] && [ ! -f $R/$f.pre_20261205 ] && cp -p $R/$f $R/$f.pre_20261205 || true"
  scp -q "$f" "$J:$R/$f"
done
scp -q vlm/python_files/smolvlm_kd_ros_node.py $J:Desktop/Scout_robot/vlm/python_files/
ssh $J 'sudo -n install -m 755 Desktop/Scout_robot/capstone_slam/debug/power_log.sh /usr/local/bin/scout_power_log.sh'
echo "copied; rebuilding"
ssh $J 'docker exec scout_auto bash -c "source /opt/ros/humble/install/setup.bash; source /workspace/deps_ws/install/setup.bash; cd /workspace/robot_ws && colcon build --symlink-install --packages-select agent_nodes scout_web nav2_scout robot_base 2>&1 | tail -2; cd src/agent_nodes && python3 -m pytest -q tests/test_intent_parser.py 2>&1 | tail -1"'
echo "done. Restart: sudo systemctl restart scout-radio scout-web scout-stack"
