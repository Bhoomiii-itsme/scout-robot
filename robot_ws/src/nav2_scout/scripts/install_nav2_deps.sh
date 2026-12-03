#!/usr/bin/env bash
# Build Nav2 (Humble 1.1.9) + the few packages it needs from source, INSIDE the scout_auto container.
#
# Why from source: dustynv/ros:humble-ros-base-l4t-r35.4.1 is Ubuntu 20.04 with Humble built from
# source, so `apt install ros-humble-navigation2` does not exist (same reason as install_slam_deps.sh).
#
# Run INSIDE the container (container shell, not the Jetson host):
#     docker exec -it scout_auto bash
#     bash /workspace/robot_ws/src/nav2_scout/scripts/install_nav2_deps.sh
# Afterwards, on the HOST, save the image so the work survives a container re-create:
#     docker commit scout_slam capstone/ros-slam:r35.4.1-nav2
#
# Safe to re-run (idempotent). Memory: nav2_costmap_2d is the heaviest compile (~1.5 GB).
# STOP THE VLM CONTAINER while this builds (host: docker stop <vlm_container>) or the
# Xavier's 6.8 GB will OOM-kill the compiler. Swap must be on.
set -euo pipefail

DEPS_WS="${DEPS_WS:-/workspace/deps_ws}"
NAV2_TAG="${NAV2_TAG:-1.1.9}"
JOBS="${JOBS:-2}"

say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33mWARN: %s\033[0m\n' "$*"; }
die() { printf '\033[1;31mERROR: %s\033[0m\n' "$*"; exit 1; }

# ---- 0. environment -------------------------------------------------------------------------
for f in /opt/ros/humble/install/setup.bash /opt/ros/humble/setup.bash; do
  if [ -f "$f" ]; then set +u; source "$f"; set -u; break; fi
done
command -v ros2 >/dev/null || die "ros2 not found - run this inside the scout_auto container"
if [ -f "$DEPS_WS/install/setup.bash" ]; then set +u; source "$DEPS_WS/install/setup.bash"; set -u; fi
echo "ROS_DISTRO=${ROS_DISTRO:-?}  DEPS_WS=$DEPS_WS  NAV2_TAG=$NAV2_TAG  JOBS=$JOBS"
[ "${ROS_DISTRO:-}" = "humble" ] || die "expected ROS_DISTRO=humble"

avail_mb=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
swap_mb=$(awk '/SwapTotal/ {print int($2/1024)}' /proc/meminfo)
echo "MemAvailable=${avail_mb} MB  Swap=${swap_mb} MB"
[ "$swap_mb" -ge 1000 ] || warn "swap is off/small - enable it before building (sudo swapon -a on the HOST)"
if [ "$avail_mb" -lt 2500 ]; then
  warn "only ${avail_mb} MB free. Stop the VLM container first, or the compiler will be killed."
  [ "${FORCE:-0}" = "1" ] || die "re-run with FORCE=1 to build anyway"
fi

# ---- 1. system packages ---------------------------------------------------------------------
say "apt packages"
apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
  git libboost-program-options-dev libzmq3-dev python3-yaml >/dev/null

# ---- 2. sources -----------------------------------------------------------------------------
mkdir -p "$DEPS_WS/src"
cd "$DEPS_WS/src"

have() { ros2 pkg prefix "$1" >/dev/null 2>&1; }

# clone <dir> <url> <branch-or-tag>  (shallow, skipped when the dir already exists)
clone() {
  local dir="$1" url="$2" ref="$3"
  if [ -d "$dir/.git" ] || [ -d "$dir" ]; then echo "  have source: $dir"; return 0; fi
  git clone -q --depth 1 -b "$ref" "$url" "$dir"
  echo "  cloned $dir @ $ref"
}

# need <ros-package> <dir> <url> <ref>: only fetch the source when the package is missing
need() {
  local pkg="$1"; shift
  if have "$pkg"; then echo "  ok (already installed): $pkg"; else echo "  MISSING: $pkg"; clone "$@"; fi
}

say "sources (only what is missing)"
clone navigation2 https://github.com/ros-navigation/navigation2.git "$NAV2_TAG"
clone depthimage_to_laserscan https://github.com/ros-perception/depthimage_to_laserscan.git ros2
need angles              angles              https://github.com/ros/angles.git                         1.15.0
need bondcpp             bond_core           https://github.com/ros/bond_core.git                      humble
need laser_geometry      laser_geometry      https://github.com/ros-perception/laser_geometry.git      humble
need diagnostic_updater  diagnostics         https://github.com/ros/diagnostics.git                    3.0.0
need map_msgs            navigation_msgs     https://github.com/ros-planning/navigation_msgs.git       humble
need behaviortree_cpp_v3 BehaviorTree.CPP    https://github.com/BehaviorTree/BehaviorTree.CPP.git      3.8.6
need image_geometry      vision_opencv       https://github.com/ros-perception/vision_opencv.git       humble

# ---- 3. build -------------------------------------------------------------------------------
say "colcon build (one package at a time, $JOBS compile jobs - this takes a while)"
cd "$DEPS_WS"
export MAKEFLAGS="-j${JOBS}"
colcon build --symlink-install --parallel-workers 1 --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  --packages-up-to \
    nav2_bt_navigator nav2_controller nav2_planner nav2_behaviors nav2_lifecycle_manager \
    nav2_navfn_planner nav2_regulated_pure_pursuit_controller nav2_velocity_smoother \
    depthimage_to_laserscan

# ---- 4. verify ------------------------------------------------------------------------------
say "verify"
set +u; source "$DEPS_WS/install/setup.bash"; set -u
fail=0
for p in nav2_bt_navigator nav2_controller nav2_planner nav2_behaviors nav2_lifecycle_manager \
         nav2_navfn_planner nav2_regulated_pure_pursuit_controller nav2_velocity_smoother \
         nav2_costmap_2d nav2_msgs depthimage_to_laserscan; do
  if have "$p"; then echo "  [OK]   $p"; else echo "  [MISS] $p"; fail=1; fi
done
[ "$fail" = 0 ] || die "some packages are missing - read the colcon output above"

say "done"
echo "Next: build the nav2_scout package, then  docker commit scout_slam capstone/ros-slam:r35.4.1-nav2  (HOST)"
