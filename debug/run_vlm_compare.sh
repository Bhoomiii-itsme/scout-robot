#!/usr/bin/env bash
# HOST: one locked, stationary test: Stage 1 (+ optional Nav2) in scout_auto with the given
# Stage-1 args, then compare_vlms.py in vlm-transformer, then everything stopped.
# usage: bash run_vlm_compare.sh <label> "<stage1 args>" [nav2] [--models kd,smol500,blip] [--runs N]
set -e
LABEL=$1; S1ARGS=$2; MODE=$3; shift 3 || true
XML=cyclonedds_localhost.xml
SA="-e CYCLONEDDS_URI=file:///workspace/debug/$XML"                 # scout_auto mount
VA="-e CYCLONEDDS_URI=file:///workspace/capstone_slam/debug/$XML"   # vlm-transformer mount
docker exec scout_auto bash /workspace/debug/stop_stage1.sh
if [ "$MODE" = nav2 ]; then
  docker exec -d $SA -e STAGE1_ARGS="$S1ARGS" scout_auto bash /workspace/debug/stack.sh up
  sleep 120
else
  docker exec -d $SA scout_auto bash -c "source /workspace/robot_ws/install/setup.bash; mkdir -p /workspace/logs/task7; setsid ros2 launch robot_base stage1_slam.launch.py motors_enabled:=false delete_db:=true $S1ARGS > /workspace/logs/task7/stage1_$LABEL.log 2>&1"
  sleep 60
fi
# one process per model: the Jetson shares RAM between CPU and GPU, and a freed model's
# memory is not reliably returned, so the next model can fail to load in the same process
for M in ${MODELS:-kd smol500 blip}; do
  docker exec $VA vlm-transformer bash -c "source /opt/ros/humble/install/setup.bash; cd /workspace/vlm/python_files; python3 compare_vlms.py --label ${LABEL}_$M --models $M $*" 2>&1 | grep -E "^\{|rror|loaded" | cut -c1-400
  sleep 5
done
docker exec vlm-transformer python3 /workspace/vlm/python_files/merge_compare.py $LABEL | head -8
top -b -n1 -o %CPU | sed -n 3p
docker exec scout_auto bash -c "bash /workspace/debug/stack.sh down >/dev/null 2>&1; bash /workspace/debug/stop_stage1.sh"
