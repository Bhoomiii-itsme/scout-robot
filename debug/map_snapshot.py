"""Save a picture of rtabmap's current map (read-only: asks the running rtabmap over ROS, never opens rtabmap.db).

    python3 map_snapshot.py OUT.png [last_n]

Grey = unknown, white = free, black = obstacle. The robot's path (rtabmap's pose graph) is drawn on top:
older poses blue, the newest `last_n` poses (default 150) red, the very last pose a green dot.
"""
import sys
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.srv import GetMap

OUT = sys.argv[1] if len(sys.argv) > 1 else "/workspace/logs/map_snapshot.png"
LAST_N = int(sys.argv[2]) if len(sys.argv) > 2 else 150
SCALE = 4                                  # pixels per map cell in the picture

rclpy.init()
n = rclpy.create_node("map_snapshot")


def call(cli, req, what, timeout=60.0):
    if not cli.wait_for_service(timeout_sec=20.0):
        sys.exit(f"{what}: service not available")
    fut = cli.call_async(req)
    end = time.time() + timeout
    while not fut.done() and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if not fut.done():
        sys.exit(f"{what}: no answer in {timeout:.0f} s")
    return fut.result()


m = call(n.create_client(GetMap, "/rtabmap/get_map"), GetMap.Request(), "get_map").map
i = m.info
if i.width == 0:
    sys.exit("rtabmap returned an empty map")
g = np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width)
img = np.full(g.shape, 160, np.uint8)       # unknown
img[(g >= 0) & (g <= 25)] = 255             # free
img[g >= 65] = 0                            # obstacle
img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
img = cv2.resize(img, (i.width * SCALE, i.height * SCALE), interpolation=cv2.INTER_NEAREST)


def px(x, y):
    c = (x - i.origin.position.x) / i.resolution
    r = (y - i.origin.position.y) / i.resolution
    return int(c * SCALE), int(r * SCALE)


poses = []
try:
    from rtabmap_msgs.srv import GetMap as GetMapData
    req = GetMapData.Request()
    req.global_map, req.optimized, req.graph_only = True, True, True
    d = call(n.create_client(GetMapData, "/rtabmap/get_map_data"), req, "get_map_data").data
    poses = sorted(zip(d.graph.poses_id, d.graph.poses), key=lambda t: t[0])
except SystemExit as e:
    print(f"path not drawn ({e})")
except Exception as e:  # noqa: BLE001
    print(f"path not drawn: {e}")

pts = [px(p.position.x, p.position.y) for _, p in poses]
cut = max(0, len(pts) - LAST_N)
for k in range(1, len(pts)):
    cv2.line(img, pts[k - 1], pts[k], (0, 0, 255) if k >= cut else (255, 120, 0), 2)
if pts:
    cv2.circle(img, pts[-1], 6, (0, 170, 0), -1)
img = cv2.flip(img, 0)                      # map y up
cv2.putText(img, f"{i.width}x{i.height} cells @ {i.resolution:.2f} m, {len(pts)} poses (red = last {min(LAST_N, len(pts))})",
            (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
cv2.imwrite(OUT, img)
print(f"saved {OUT}: {i.width}x{i.height} cells, {i.resolution:.3f} m/cell, frame {m.header.frame_id}, {len(pts)} poses")
