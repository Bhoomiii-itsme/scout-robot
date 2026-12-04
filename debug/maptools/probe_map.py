"""Read-only probe for map quality: topic rates, EKF yaw drift at rest, camera tilt from the
accelerometer and from a floor-plane fit, VO quality. python3 probe_map.py [seconds]"""
import sys, time, math
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Image, CameraInfo, Imu
from nav_msgs.msg import Odometry
T = float(sys.argv[1]) if len(sys.argv) > 1 else 30
rclpy.init(); n = Node('probe_map')
st = {k: [] for k in ('rgb', 'depth', 'vo', 'ekf', 'imu', 'wheel')}
acc = []; yaw = []; gyr = []; depth = {'m': None}; K = {}; vo_cov = []; delay = {'vo': [], 'depth': []}
def yw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def now(): return n.get_clock().now().nanoseconds*1e-9
def stamp(m): return m.header.stamp.sec + m.header.stamp.nanosec*1e-9
sd = qos_profile_sensor_data
n.create_subscription(Image, '/camera/color/image_raw', lambda m: st['rgb'].append(time.monotonic()), sd)
def ond(m):
    st['depth'].append(time.monotonic()); depth['m'] = m; delay['depth'].append(now()-stamp(m))
n.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', ond, sd)
n.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: K.__setitem__('k', m.k), sd)
def onvo(m):
    st['vo'].append(time.monotonic()); vo_cov.append(m.twist.covariance[0]); delay['vo'].append(now()-stamp(m))
n.create_subscription(Odometry, '/vo', onvo, 10)
def onekf(m): st['ekf'].append(time.monotonic()); yaw.append((time.monotonic(), yw(m.pose.pose.orientation)))
n.create_subscription(Odometry, '/odometry/filtered', onekf, 10)
n.create_subscription(Odometry, '/wheel/odom', lambda m: st['wheel'].append(time.monotonic()), 10)
def onimu(m):
    st['imu'].append(time.monotonic())
    a = m.linear_acceleration
    if a.x or a.y or a.z: acc.append((a.x, a.y, a.z))
    gyr.append((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
n.create_subscription(Imu, '/camera/imu', onimu, sd)
end = time.time() + T
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.02)
for k, v in st.items():
    g = np.diff(v)
    print(f'{k:6s} {len(v)/T:6.1f} Hz' + (f'  max gap {g.max()*1000:5.0f} ms' if len(g) else ''))
for k, v in delay.items():
    if v: print(f'{k} header delay median {np.median(v)*1000:.0f} ms')
if yaw:
    y = np.unwrap([p[1] for p in yaw]); print(f'EKF yaw change over {yaw[-1][0]-yaw[0][0]:.0f} s at rest: {math.degrees(y[-1]-y[0]):+.2f} deg ({math.degrees(y[-1]-y[0])/(yaw[-1][0]-yaw[0][0])*60:+.2f} deg/min)')
if gyr:
    g = np.array(gyr); print('gyro mean (optical x,y,z) deg/s', np.round(np.degrees(g.mean(0)), 3), ' std', np.round(np.degrees(g.std(0)), 3))
if acc:
    a = np.array(acc).mean(0)   # optical frame: x right, y down, z forward; gravity reaction along -y when level
    # the accelerometer measures the reaction to gravity = +g along UP. Level camera: up = -y (optical y is down).
    # Nose tilted up by t: the forward axis z leans up, so up.z = sin(t) -> a_z = +g sin(t).
    pitch_up = math.degrees(math.atan2(a[2], -a[1]))
    roll = math.degrees(math.atan2(a[0], -a[1]))
    print(f'accel mean {np.round(a,3)} |g|={np.linalg.norm(a):.2f}  -> camera pitch {pitch_up:+.2f} deg '
          f'(sign: + = nose up), roll {roll:+.2f} deg')
m = depth['m']
if m is not None and 'k' in K:
    k = K['k']; fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    d = np.frombuffer(m.data, dtype='<u2').reshape(m.height, m.step//2)[:, :m.width].astype(np.float32)*0.001
    v, u = np.mgrid[0:m.height, 0:m.width]
    sel = (d > 0.2) & (d < 3.0) & (v > cy + 40)
    z = d[sel]; x = (u[sel]-cx)*z/fx; yy = (v[sel]-cy)*z/fy
    # floor in optical frame: points with y (down) roughly camera height. RANSAC plane
    P = np.stack([x, yy, z], 1); best = None
    rng = np.random.default_rng(0)
    for _ in range(300):
        s = P[rng.choice(len(P), 3, replace=False)]
        nrm = np.cross(s[1]-s[0], s[2]-s[0]); L = np.linalg.norm(nrm)
        if L < 1e-9: continue
        nrm /= L; dd = -nrm @ s[0]; inl = np.abs(P@nrm+dd) < 0.015
        if abs(nrm[1]) > 0.8 and (best is None or inl.sum() > best[0]): best = (inl.sum(), nrm, dd)
    if best:
        _, nrm, dd = best
        if nrm[1] > 0: nrm, dd = -nrm, -dd   # normal points up (-y)
        h = abs(dd); pitch = math.degrees(math.atan2(-nrm[2], -nrm[1]))
        print(f'floor plane: {best[0]} of {len(P)} pts, camera height {h:.3f} m, pitch {pitch:+.2f} deg (+ = nose down)')
    else: print('floor plane: not found (floor not in view?)')
n.destroy_node(); rclpy.shutdown()
