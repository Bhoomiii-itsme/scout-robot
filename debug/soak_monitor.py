#!/usr/bin/env python3
"""Read-only soak monitor (publishes nothing). Every PERIOD s prints one line:
rates of /vo, /odometry/filtered, colour + aligned camera_info, /wheel/odom, /scan, /safety/stop;
mean stamp delay of /vo and /odometry/filtered; max camera gap; odom->base_footprint TF age;
node count; load; RAM used; CPU/GPU temperature; new UVC errors/watchdogs; /cmd_vel msgs (must stay 0).
usage: soak_monitor.py <seconds> <period> <stage1 log> [csv out]
"""
import csv, subprocess, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

DUR, PER, LOG = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3]
OUT = sys.argv[4] if len(sys.argv) > 4 else None
rclpy.init(); n = rclpy.create_node('soak_monitor')
T = {'vo': ('/vo', Odometry), 'ekf': ('/odometry/filtered', Odometry), 'col': ('/camera/color/camera_info', CameraInfo),
     'dep': ('/camera/aligned_depth_to_color/camera_info', CameraInfo), 'wheel': ('/wheel/odom', Odometry),
     'scan': ('/scan', LaserScan), 'stop': ('/safety/stop', Bool)}
cnt = {k: 0 for k in T}; dly = {'vo': [], 'ekf': []}; last = {}; gap = {'col': 0.0, 'dep': 0.0}
cmd = [0]; tf_stamp = [None]; stop_true = [0]
def mk(k):
    def cb(m):
        now = time.time(); cnt[k] += 1
        if k in dly:
            s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; dly[k].append(now - s)
        if k in gap:
            if k in last: gap[k] = max(gap[k], now - last[k])
            last[k] = now
        if k == 'stop' and m.data: stop_true[0] += 1
    return cb
for k, (t, ty) in T.items():
    n.create_subscription(ty, t, mk(k), qos_profile_sensor_data if k in ('col', 'dep', 'scan') else 10)
n.create_subscription(Twist, '/cmd_vel', lambda m: cmd.__setitem__(0, cmd[0] + 1), 10)
def on_tf(m):
    for tr in m.transforms:
        if tr.child_frame_id == 'base_footprint' and tr.header.frame_id == 'odom':
            tf_stamp[0] = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
n.create_subscription(TFMessage, '/tf', on_tf, QoSProfile(depth=50))
def sh(c):
    try: return subprocess.run(c, shell=True, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception: return ''
def errs():
    return int(sh(f"grep -c control_transfer {LOG}") or 0), int(sh(f"grep -c watchdog {LOG}") or 0)
def temps():
    out = {}
    for z in sh("for z in /sys/class/thermal/thermal_zone*; do echo $(cat $z/type) $(cat $z/temp); done").splitlines():
        p = z.split()
        if len(p) == 2 and p[0] in ('CPU-therm', 'GPU-therm'): out[p[0][:3]] = int(p[1]) / 1000
    return out
hdr = ['t_min', 'vo_hz', 'ekf_hz', 'col_hz', 'dep_hz', 'wheel_hz', 'scan_hz', 'stop_hz', 'stop_true_frac', 'vo_delay_s',
       'ekf_delay_s', 'cam_gap_max_s', 'tf_age_s', 'nodes', 'load1', 'ram_used_mb', 'cpu_c', 'gpu_c', 'uvc_err', 'watchdog', 'cmd_vel_msgs']
w = csv.writer(open(OUT, 'w')) if OUT else None
if w: w.writerow(hdr)
print(' '.join(hdr), flush=True)
t0 = time.time(); e0, wd0 = errs(); nxt = t0 + PER
while time.time() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() < nxt: continue
    nxt += PER; now = time.time()
    mem = dict(l.split(':') for l in open('/proc/meminfo'))
    used = (int(mem['MemTotal'].split()[0]) - int(mem['MemAvailable'].split()[0])) / 1024
    e1, wd1 = errs(); tp = temps()
    row = [round((now - t0) / 60, 1)] + [round(cnt[k] / PER, 1) for k in T] + [
        round(stop_true[0] / max(cnt['stop'], 1), 2),
        round(sum(dly['vo']) / max(len(dly['vo']), 1), 3), round(sum(dly['ekf']) / max(len(dly['ekf']), 1), 3),
        round(max(gap.values()), 2), round(now - tf_stamp[0], 3) if tf_stamp[0] else -1,
        len(n.get_node_names()), open('/proc/loadavg').read().split()[0], round(used), tp.get('CPU', -1), tp.get('GPU', -1),
        e1 - e0, wd1 - wd0, cmd[0]]
    print(' '.join(str(x) for x in row), flush=True)
    if w: w.writerow(row)
    for k in cnt: cnt[k] = 0
    for k in dly: dly[k] = []
    for k in gap: gap[k] = 0.0
    stop_true[0] = 0; e0, wd0 = e1, wd1
