#!/usr/bin/env bash
# Run INSIDE the dustynv/ros:humble-ros-base-l4t-r35.4.1 container (Ubuntu 20.04, Humble built from
# source, so `apt install ros-humble-*` is NOT available). Builds everything stage 1 needs from source.
# UNTESTED on the Jetson - expect to iterate (missing ROS deps get cloned the same way).
# Memory is tight (6.8 GB shared): builds use 2 jobs; make sure swap is on.
# When it finishes, from the HOST run: docker commit scout_slam capstone/ros-slam:r35.4.1
set -euo pipefail

JOBS="${JOBS:-2}"
export MAKEFLAGS="-j${JOBS}"
export DEBIAN_FRONTEND=noninteractive
SRC=/opt/src
DEPS_WS=/workspace/deps_ws          # persists on the host through the /workspace mount
LIBREALSENSE_TAG="${LIBREALSENSE_TAG:-v2.54.2}"      # last SDK line with L515 support
REALSENSE_ROS_TAG="${REALSENSE_ROS_TAG:-4.54.1}"
RTABMAP_TAG="${RTABMAP_TAG:-0.21.10-humble}"         # library and rtabmap_ros pinned to the same tag
RTABMAP_ROS_TAG="${RTABMAP_ROS_TAG:-$RTABMAP_TAG}"
RS_CUDA="${RS_CUDA:-OFF}"           # ON = GPU depth alignment (try after it works)

set +u; source /opt/ros/humble/install/setup.bash; set -u
mkdir -p "$SRC"

echo "== 1. system build dependencies =="
apt-get update
apt-get install -y --no-install-recommends \
  git cmake build-essential pkg-config curl \
  libssl-dev libusb-1.0-0-dev libudev-dev \
  libpcl-dev libsqlite3-dev libboost-all-dev libyaml-cpp-dev \
  libsuitesparse-dev \
  python3-pip python3-rosdep python3-colcon-common-extensions python3-vcstool python3-serial

echo "== 2. librealsense ${LIBREALSENSE_TAG} (RSUSB backend: no kernel patches) =="
if [ ! -d "$SRC/librealsense" ]; then
  git clone --depth 1 -b "$LIBREALSENSE_TAG" https://github.com/IntelRealSense/librealsense.git "$SRC/librealsense"
fi
mkdir -p "$SRC/librealsense/build" && cd "$SRC/librealsense/build"
cmake .. -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON -DBUILD_WITH_CUDA="$RS_CUDA" \
  -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_WITH_TM2=OFF \
  -DCMAKE_INSTALL_PREFIX=/usr/local
make -j"$JOBS" && make install && ldconfig

echo "== 3. RTAB-Map library ${RTABMAP_TAG} =="
if [ ! -d "$SRC/rtabmap" ]; then
  git clone --depth 1 -b "$RTABMAP_TAG" https://github.com/introlab/rtabmap.git "$SRC/rtabmap"
fi
mkdir -p "$SRC/rtabmap/build" && cd "$SRC/rtabmap/build"
cmake .. -DCMAKE_BUILD_TYPE=Release -DWITH_QT=OFF -DBUILD_APP=OFF -DBUILD_TOOLS=OFF \
  -DBUILD_EXAMPLES=OFF -DWITH_PYTHON=OFF -DCMAKE_INSTALL_PREFIX=/usr/local
make -j"$JOBS" && make install && ldconfig

echo "== 4. ROS 2 packages from source =="
mkdir -p "$DEPS_WS/src" && cd "$DEPS_WS/src"
[ -d realsense-ros ]       || git clone --depth 1 -b "$REALSENSE_ROS_TAG" https://github.com/IntelRealSense/realsense-ros.git
[ -d rtabmap_ros ]         || git clone --depth 1 -b "$RTABMAP_ROS_TAG" https://github.com/introlab/rtabmap_ros.git
[ -d robot_localization ]  || git clone --depth 1 -b humble-devel https://github.com/cra-ros-pkg/robot_localization.git
[ -d teleop_twist_keyboard ] || git clone --depth 1 -b dashing https://github.com/ros2/teleop_twist_keyboard.git

cd "$DEPS_WS"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init || true
rosdep update || true
# -r: keep going when a key has no apt package on focal; whatever is still missing shows up in colcon.
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble || true
colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-up-to realsense2_camera rtabmap_odom rtabmap_slam robot_localization teleop_twist_keyboard

echo
echo "Done. In every new shell:"
echo "  source /opt/ros/humble/install/setup.bash && source $DEPS_WS/install/setup.bash"
echo "Check the camera:  rs-enumerate-devices -s"
echo "Then build the robot package:"
echo "  cd /workspace/robot_ws && colcon build --symlink-install && source install/setup.bash"
echo "Save this image from the HOST:  docker commit scout_slam capstone/ros-slam:r35.4.1"
