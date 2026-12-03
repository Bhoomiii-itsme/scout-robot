#!/usr/bin/env bash
# HOST: Task 7.4 soak. Locked full stack (Stage 1 + Nav2 + safety + agents) with loopback DDS,
# the distilled VLM + YOLOv8s captioning continuously in vlm-transformer, and soak_monitor.py.
# usage: bash run_soak.sh <minutes> <label>
MIN=${1:-12}; LABEL=${2:-soak}; XML=cyclonedds_localhost.xml
SA="-e CYCLONEDDS_URI=file:///workspace/debug/$XML"; VA="-e CYCLONEDDS_URI=file:///workspace/capstone_slam/debug/$XML"
OUT=/workspace/logs/task7/$LABEL; docker exec scout_auto mkdir -p $OUT
docker exec scout_auto bash /workspace/debug/stop_stage1.sh
docker exec -d $SA scout_auto bash /workspace/debug/stack.sh up agent
sleep 150
docker exec -d $VA vlm-transformer bash -c "source /opt/ros/humble/install/setup.bash; cd /workspace/vlm/python_files; python3 compare_vlms.py --label ${LABEL}_vlm --models kd --runs 100000 > /workspace/capstone_slam/logs/task7/$LABEL/vlm.log 2>&1"
sleep 45
docker exec $SA scout_auto bash -c "source /workspace/robot_ws/install/setup.bash; python3 /workspace/debug/soak_monitor.py $((MIN*60)) 60 /workspace/logs/stack/stage1.log $OUT/soak.csv" > /dev/null 2>&1
docker exec vlm-transformer pkill -INT -f "[c]ompare_vlms.py"
docker exec scout_auto bash -c "cp /workspace/logs/stack/*.log $OUT/; bash /workspace/debug/stack.sh down; bash /workspace/debug/stop_stage1.sh"
echo done
