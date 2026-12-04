#!/bin/bash
# CONTAINER: rp.sh NAME [rtabmap params...] -> replay ${SRC:-mov.db} with rp_tool into NAME.db + NAME_map.pgm
# Files live in /scout_robot/logs/maptools (= ~/Desktop/Scout_robot/logs/maptools on the host).
cd /scout_robot/logs/maptools; N=$1; shift; rm -f $N.db $N*.pgm $N*.yaml
source /workspace/robot_ws/install/setup.bash
( time nice -n 19 ./rp_tool -g2 "$@" ${SRC:-mov.db} $N.db ) > $N.log 2>&1
tail -4 $N.log
