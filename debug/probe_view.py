"""Read-only: colour brightness, depth validity per region, /scan ranges, /vo quality."""
import time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('probe_view'); s = {}
n.create_subscription(Image, '/camera/color/image_raw', lambda m: s.__setitem__('c', m), qos_profile_sensor_data)
n.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', lambda m: s.__setitem__('d', m), qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan', lambda m: s.__setitem__('s', m), qos_profile_sensor_data)
vo = []
n.create_subscription(Odometry, '/vo', lambda m: vo.append(m), 10)
end = time.time() + 8
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
if 'c' in s:
    c = np.frombuffer(s['c'].data, np.uint8).reshape(s['c'].height, s['c'].width, -1)
    print(f'colour {s["c"].encoding}: mean {c.mean():.0f}/255, std {c.std():.0f}  (dark/covered if mean<15 or std<5)')
    np.save('/workspace/logs/stack/last_color.npy', c)
if 'd' in s:
    d = np.frombuffer(s['d'].data, '<u2').reshape(s['d'].height, -1)
    for name, sl in (('top', d[:160]), ('mid', d[160:320]), ('bottom', d[320:])):
        v = sl[sl > 0]
        print(f'depth {name:6s}: valid {v.size/sl.size:5.1%}  median {np.median(v)/1000 if v.size else 0:.2f} m')
if 's' in s:
    r = np.array(s['s'].ranges); f = np.isfinite(r)
    print(f'/scan: {r.size} beams, finite {f.mean():.0%}, min {r[f].min() if f.any() else 0:.2f} m, median {np.median(r[f]) if f.any() else 0:.2f} m')
print(f'/vo: {len(vo)} msgs in 8 s; zero-covariance-lost msgs (cov>=9999): {sum(1 for m in vo if m.pose.covariance[0] >= 9999)}')
