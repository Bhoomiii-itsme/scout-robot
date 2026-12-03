"""Read-only: depth arrival gaps + what the floor band below the horizon actually contains."""
import sys, time, math
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
topic = sys.argv[1] if len(sys.argv) > 1 else '/camera/aligned_depth_to_color/image_raw'
info_t = sys.argv[2] if len(sys.argv) > 2 else '/camera/color/camera_info'
rclpy.init(); n = Node('probe_floor'); st = {'t': [], 'img': None, 'K': None}
def on_img(m):
    st['t'].append(time.monotonic()); st['img'] = m
n.create_subscription(Image, topic, on_img, qos_profile_sensor_data)
n.create_subscription(CameraInfo, info_t, lambda m: st.__setitem__('K', m.k), qos_profile_sensor_data)
end = time.time() + 12
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
t = np.diff(st['t'])
print(f'{topic}: {len(st["t"])} msgs in 12 s, mean gap {t.mean()*1000:.0f} ms, max gap {t.max()*1000:.0f} ms, gaps>1s: {(t>1).sum()}' if len(t) else 'no msgs')
m, K = st['img'], st['K']
if m is None or K is None: sys.exit()
d = np.frombuffer(m.data, dtype='<u2').reshape(m.height, m.step // 2)[:, :m.width].astype(np.float32) * 0.001
fx, fy, cx, cy = K[0], K[4], K[2], K[5]
print(f'{m.width}x{m.height} {m.encoding} fx={fx:.0f} fy={fy:.0f} cx={cx:.0f} cy={cy:.0f}; valid overall {np.count_nonzero(d)/d.size:.0%}')
for v in range(int(cy), m.height, 20):
    row = d[v, int(cx) - 60:int(cx) + 60]; ok = row[row > 0]
    zexp = 0.1095 * fy / (v - cy) if v > cy else float('inf')
    print(f'row {v:3d}  floor-expected {zexp:5.2f} m   valid {ok.size/row.size:4.0%}   median {np.median(ok) if ok.size else 0:5.2f} m')
