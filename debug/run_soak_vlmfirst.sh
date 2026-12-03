#!/usr/bin/env bash
# HOST: soak with the VLM node started FIRST (it reserves GPU memory before the robot stack),
# then the locked full stack (Stage 1 + Nav2 + safety + agents) on loopback DDS, and soak_monitor.py.
# Both motion locks stay on (stack.sh uses motors_enabled:=false and enable_motion:=false).
# Launch args for Stage 1 come from the STAGE1_ARGS environment variable (e.g. "vo_decimation:=2").
# usage: bash run_soak_vlmfirst.sh <minutes> <label> [kd|smol500] [extra node args, e.g. "--interval 10"]
MIN=${1:-12}; LABEL=${2:-soak_vlmfirst}; MODEL=${3:-kd}; NODEARGS=${4:-}
XML=cyclonedds_localhost.xml
SA="-e CYCLONEDDS_URI=file:///workspace/debug/$XML -e STAGE1_ARGS"; VA="-e CYCLONEDDS_URI=file:///workspace/capstone_slam/debug/$XML"
OUT=/workspace/logs/task7/$LABEL; VLOG=/workspace/capstone_slam/logs/task7/$LABEL/vlm.log
docker exec scout_auto bash -c "mkdir -p $OUT; rm -f $OUT/vlm.log"   # a stale log would fake the models-ready check
docker exec scout_auto bash /workspace/debug/stop_stage1.sh
docker exec vlm-transformer pkill -INT -f "[s]molvlm_kd_ros_node.py|[c]ompare_vlms.py"; sleep 3
echo "$(date +%T) RAM before VLM: $(free -m | awk '/Mem:/{print $3" MB used, "$7" MB available"}')"
docker exec -d $VA vlm-transformer bash -c "source /opt/ros/humble/install/setup.bash; cd /workspace/vlm/python_files; python3 -u smolvlm_kd_ros_node.py --model $MODEL $NODEARGS > $VLOG 2>&1"
for i in $(seq 1 60); do docker exec vlm-transformer grep -q "models ready\|Error\|Traceback" $VLOG 2>/dev/null && break; sleep 5; done
docker exec vlm-transformer grep -E "models ready|Error|Traceback" $VLOG
echo "$(date +%T) RAM after VLM load: $(free -m | awk '/Mem:/{print $3" MB used, "$7" MB available"}')"
docker exec -d $SA scout_auto bash /workspace/debug/stack.sh up agent
sleep 150
docker exec $SA scout_auto bash -c "source /workspace/robot_ws/install/setup.bash; python3 /workspace/debug/soak_monitor.py $((MIN*60)) 60 /workspace/logs/stack/stage1.log $OUT/soak.csv" > /dev/null 2>&1
docker exec vlm-transformer pkill -INT -f "[s]molvlm_kd_ros_node.py"
docker exec scout_auto bash -c "cp /workspace/logs/stack/*.log $OUT/; bash /workspace/debug/stack.sh down; bash /workspace/debug/stop_stage1.sh"
echo "$(date +%T) done"
