#!/usr/bin/env bash
# LAPTOP: put the 5 Dec 2026 fixes on Scout and rebuild. Run it with the stack DOWN (or not started yet):
#   bash debug/deploy_20261205.sh
# Copies files only (old ones kept as *.pre_20261205), rebuilds six packages (incl. the new scout_cpp), installs the power logger.
# Already on the Jetson from the night itself: the VLM node, radio_link/STOP, voice, parser, stack.sh guard, logger.
# New since then: Nav2 timeouts/recoveries/progress check, explorer (release timeout, goals ahead, goal heading),
# L515 gyro 200 Hz, C++ gyro_bias (new package scout_cpp), VLM profiling, drive_recorder.py, cpu_by_process.py.
# NOT deployed by this script: the motor ESP32 firmware (robot_base/firmware/scout_base) - flash it with the Arduino
# IDE / arduino-cli (board "ESP32 Dev Module"); without the cliff sensors wired it behaves as before.
# Restart afterwards:  sudo systemctl restart scout-radio scout-web scout-stack  (VLM: scout-vlm, before the stack)
set -e
cd "$(dirname "$0")/.."
J=${JETSON:-nvidia@192.168.55.1}
R=Desktop/Scout_robot/capstone_slam
ssh -o ConnectTimeout=5 $J true || { echo "Jetson not reachable at $J"; exit 1; }
if ssh $J 'docker exec scout_auto pgrep -f "ros2 launch" >/dev/null'; then
  echo "The stack is running: stop it first (docker exec scout_auto bash /workspace/debug/stack.sh down)"; exit 1; fi
FILES="debug/stack.sh debug/power_log.sh debug/drive_recorder.py debug/cpu_by_process.py
robot_ws/src/robot_base/launch/stage1_slam.launch.py
robot_ws/src/scout_cpp/package.xml robot_ws/src/scout_cpp/CMakeLists.txt robot_ws/src/scout_cpp/src/gyro_bias.cpp
robot_ws/src/agent_nodes/tests/test_explorer_scoring.py
robot_ws/src/scout_safety/scout_safety/safety_monitor.py robot_ws/src/scout_safety/test/test_near_obstacle.py
robot_ws/src/scout_safety/test/test_floor_band.py robot_ws/src/robot_base/robot_base/base_controller.py
robot_ws/src/agent_nodes/agent_nodes/query_node.py robot_ws/src/agent_nodes/agent_nodes/intent_parser.py
robot_ws/src/agent_nodes/agent_nodes/frontier_explorer.py robot_ws/src/agent_nodes/tests/test_intent_parser.py
robot_ws/src/scout_web/scout_web/radio_link.py robot_ws/src/scout_web/static/stt.js
robot_ws/src/scout_web/operator_site/operator.js robot_ws/src/scout_web/operator_site/index.html
robot_ws/src/nav2_scout/config/nav2_params_odom.yaml robot_ws/src/nav2_scout/config/nav2_params_map.yaml
robot_ws/src/nav2_scout/behavior_trees/navigate_no_backup.xml
robot_ws/src/nav2_scout/behavior_trees/navigate_through_poses_no_backup.xml
robot_ws/src/robot_base/config/realsense_l515.yaml"
ssh $J "mkdir -p $R/robot_ws/src/scout_cpp/src"
for f in $FILES; do
  ssh $J "[ -f $R/$f ] && [ ! -f $R/$f.pre_20261205 ] && cp -p $R/$f $R/$f.pre_20261205 || true"
  scp -q "$f" "$J:$R/$f"
done
scp -q vlm/python_files/smolvlm_kd_ros_node.py $J:Desktop/Scout_robot/vlm/python_files/
ssh $J 'sudo -n install -m 755 Desktop/Scout_robot/capstone_slam/debug/power_log.sh /usr/local/bin/scout_power_log.sh'
# voice / typed "go to the door" may move Scout (still only while the gate forwards and the motors are released)
ssh $J 'F=/etc/default/scout-robot; sudo -n touch $F; if grep -q "^RADIO_ARGS=" $F; then grep -q "allow_motion_commands:=true" $F || sudo -n sed -i "s|^RADIO_ARGS=\"\(.*\)\"|RADIO_ARGS=\"\1 -p allow_motion_commands:=true\"|" $F; else echo "RADIO_ARGS=\"-p allow_motion_commands:=true\"" | sudo -n tee -a $F >/dev/null; fi; grep "^RADIO_ARGS" $F'
echo "copied; rebuilding"
# The Jetson boots with its clock in 2000, so copied files look OLDER than the installed copies (2026) and colcon
# skips them (5 Dec 2026: Nav2 kept its old params after a "successful" build). Removing the installed data
# folders first forces fresh copies.
ssh $J 'docker exec scout_auto bash -c "source /opt/ros/humble/install/setup.bash; source /workspace/deps_ws/install/setup.bash; cd /workspace/robot_ws/install && rm -rf nav2_scout/share/nav2_scout/config nav2_scout/share/nav2_scout/behavior_trees nav2_scout/share/nav2_scout/launch robot_base/share/robot_base/launch robot_base/share/robot_base/config scout_web/share/scout_web/static && cd /workspace/robot_ws && colcon build --symlink-install --packages-select agent_nodes scout_web nav2_scout robot_base scout_cpp scout_safety 2>&1 | tail -3; cd src/agent_nodes && python3 -m pytest -q tests/test_intent_parser.py tests/test_explorer_scoring.py 2>&1 | tail -1; ls /workspace/robot_ws/install/scout_cpp/lib/scout_cpp/gyro_bias && echo C++ gyro_bias built || echo C++ gyro_bias NOT built: the Python one will be used"'
echo "done. Restart: sudo systemctl restart scout-vlm, then scout-radio scout-web scout-stack"
echo "Then measure:  sudo python3 ~/Desktop/Scout_robot/capstone_slam/debug/cpu_by_process.py 20"
echo "  VLM stages:   grep profile ~/Desktop/Scout_robot/capstone_slam/logs/boot/vlm.log | tail -3"
echo "  stop-go:      python3 /workspace/debug/drive_recorder.py 120   (in scout_auto with the ROS env, while exploring)"
