#!/usr/bin/env bash
# CONTAINER: build Nav2 (Humble 1.1.20 subset) + deps into /workspace/deps_ws. 2 compile jobs, one package at a time.
# nav2_map_server is skipped: it needs GraphicsMagick (not installed, no internet) and odom mode loads no map file.
set -o pipefail
source /workspace/deps_ws/install/setup.bash
cd /workspace/deps_ws
export MAKEFLAGS=-j2
echo "START $(date)"; free -m | head -2
colcon build --parallel-workers 1 --executor sequential \
  --packages-up-to nav2_bt_navigator nav2_controller nav2_planner nav2_behaviors nav2_lifecycle_manager \
                   nav2_navfn_planner nav2_regulated_pure_pursuit_controller nav2_velocity_smoother \
                   depthimage_to_laserscan \
  --packages-ignore nav2_map_server --packages-skip-build-finished \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
               -DBUILD_EXAMPLES=OFF -DBUILD_UNIT_TESTS=OFF -DBUILD_TOOLS=OFF \
  --event-handlers console_cohesion+ status-
rc=$?
echo "END $(date) rc=$rc"
exit $rc
