#!/usr/bin/env bash
# CONTAINER (scout_auto): camera-only A/B run. usage: cam_ab.sh <label> [seconds]
# Starts Stage 1 with EKF/rtabmap off (camera + base_controller locked + rsp), waits, then reports
# UVC errors/min, watchdog count, colour/aligned rates and realsense CPU.
L=$1; T=${2:-120}; LOG=/workspace/logs/task7/cam_$L.log
source /workspace/robot_ws/install/setup.bash
bash /workspace/debug/stop_stage1.sh >/dev/null
setsid ros2 launch robot_base stage1_slam.launch.py motors_enabled:=false use_ekf:=false use_rtabmap:=false check_running:=false > $LOG 2>&1 &
sleep 25
P=$(pgrep -f "[r]ealsense2_camera_node --ros"); c0=$(awk '{print $14+$15}' /proc/$P/stat); e0=$(grep -c control_transfer $LOG); w0=$(grep -c watchdog $LOG)
timeout 40 python3 /workspace/debug/cpu_probe.py tf 1 >/dev/null 2>&1   # warm DDS
python3 - <<PY
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
rclpy.init(); n = rclpy.create_node('cam_ab'); c = {'c': 0, 'd': 0}; last = {}; gap = {'c': 0.0, 'd': 0.0}
def mk(k):
    def cb(m):
        t = time.time(); c[k] += 1
        if k in last: gap[k] = max(gap[k], t - last[k])
        last[k] = t
    return cb
n.create_subscription(CameraInfo, '/camera/color/camera_info', mk('c'), qos_profile_sensor_data)
n.create_subscription(CameraInfo, '/camera/aligned_depth_to_color/camera_info', mk('d'), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < $T: rclpy.spin_once(n, timeout_sec=0.1)
print(f"colour {c['c']/$T:.1f} Hz (max gap {gap['c']:.2f}s)  aligned {c['d']/$T:.1f} Hz (max gap {gap['d']:.2f}s)")
PY
c1=$(awk '{print $14+$15}' /proc/$P/stat); e1=$(grep -c control_transfer $LOG); w1=$(grep -c watchdog $LOG)
D=$((T+5))
echo "$L: control_transfer $(( (e1-e0)*60/D ))/min  watchdog $((w1-w0)) in ${D}s  realsense CPU $(( (c1-c0)/D ))%  $(grep -o 'USB type: [0-9.]*' $LOG)"
bash /workspace/debug/stop_stage1.sh >/dev/null
