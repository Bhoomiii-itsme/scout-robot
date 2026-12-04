"""Coloured top-down picture (orthophoto) of one rtabmap session, from a COPY of rtabmap.db.

    python3 db_color_topdown.py COPY.db MAP_ID OUT.png [max_z_m]

Each saved view's colour image + depth image is projected into 3D with its camera calibration and the
node's (raw odometry) pose, then seen from above: every 2.5 cm cell keeps the colour of the HIGHEST point
below max_z (default 1.2 m, so the ceiling is left out). Robot path drawn on top, green dot = last pose.
"""
import ctypes
import os
import struct
import sqlite3
import sys

import cv2
import numpy as np

DB, MAP_ID, OUT = sys.argv[1], int(sys.argv[2]), sys.argv[3]
MAX_Z = float(sys.argv[4]) if len(sys.argv) > 4 else 1.2
RES, STEP, MAX_RANGE = 0.025, 3, 3.5


def calib(blob):
    # rtabmap CameraModel::serialize: 11 int header, K(9d) D(nd) R(9d) P(12d), localTransform(12f)
    h = struct.unpack("<11i", blob[:44])
    ks, ds, rs, ps, ls = h[6:11]
    o = 44
    K = np.frombuffer(blob, np.float64, ks, o).reshape(3, 3); o += 8 * ks
    o += 8 * (ds + rs + ps)
    L = np.frombuffer(blob, np.float32, ls, o).reshape(3, 4)
    return K, L, (h[4], h[5])


def to44(m):
    T = np.eye(4); T[:3] = m; return T


def pose(b):
    return to44(np.frombuffer(b[:48], np.float32).reshape(3, 4).astype(np.float64))


_rvl = ctypes.CDLL(os.path.join(os.path.dirname(os.path.abspath(__file__)), "librvl.so"))  # gcc -O2 -shared -fPIC -o librvl.so rvl.c


def depth_image(blob):
    """rtabmap depth: "DEPTHRVL" + int32 cols, rows + RVL data (uint16 mm), else a PNG/TIFF image."""
    if blob[:8] == b"DEPTHRVL":
        w, h = struct.unpack("<2i", blob[8:16])
        out = np.zeros(w * h, np.uint16)
        src = ctypes.create_string_buffer(blob[16:] + b"\0" * 8, len(blob) - 8)
        if _rvl.rvl_decode(src, out.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)), w * h) != 0:
            return None
        return out.reshape(h, w)
    return cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_UNCHANGED)


c = sqlite3.connect(f"file:{DB}?mode=ro", uri=True)
rows = c.execute("select n.pose,d.image,d.depth,d.calibration from Node n join Data d on d.id=n.id "
                 "where n.map_id=? order by n.id", (MAP_ID,)).fetchall()
P_all, C_all, path = [], [], []
for pb, ib, db, cb in rows:
    if not (pb and ib and db and cb):
        continue
    T = pose(pb)
    path.append(T[:2, 3])
    K, L, _ = calib(cb)
    img = cv2.imdecode(np.frombuffer(ib, np.uint8), cv2.IMREAD_COLOR)
    dep = depth_image(db)
    if img is None or dep is None:
        continue
    d = dep.astype(np.float32) / (1000.0 if dep.dtype == np.uint16 else 1.0)
    if d.shape[:2] != img.shape[:2]:
        img = cv2.resize(img, (d.shape[1], d.shape[0]))
    sy = d.shape[0] / max(1, _[1]) if _[1] else 1.0          # depth may be a scaled image
    fx, fy, cx, cy = K[0, 0] * sy, K[1, 1] * sy, K[0, 2] * sy, K[1, 2] * sy
    v, u = np.mgrid[0:d.shape[0]:STEP, 0:d.shape[1]:STEP]
    z = d[v, u]
    ok = (z > 0.2) & (z < MAX_RANGE)
    u, v, z = u[ok], v[ok], z[ok]
    pts = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z, np.ones_like(z)])
    W = (T @ to44(L) @ pts)[:3].T
    P_all.append(W); C_all.append(img[v, u])
P = np.vstack(P_all); C = np.vstack(C_all); path = np.array(path)
keep = P[:, 2] < MAX_Z
P, C = P[keep], C[keep]
lo = np.minimum(P[:, :2].min(0), path.min(0)) - 0.2
hi = np.maximum(P[:, :2].max(0), path.max(0)) + 0.2
Wd, Hd = (np.ceil((hi - lo) / RES).astype(int) + 1)
ix = ((P[:, :2] - lo) / RES).astype(int)
order = np.argsort(P[:, 2])                          # later writes win -> highest point per cell
img = np.full((Hd, Wd, 3), 40, np.uint8)
img[ix[order, 1], ix[order, 0]] = C[order]
S = max(1, int(1000 / max(Wd, Hd)))
img = cv2.resize(img, (Wd * S, Hd * S), interpolation=cv2.INTER_NEAREST)
px = (((path - lo) / RES) * S).astype(int)
for k in range(1, len(px)):
    cv2.line(img, tuple(px[k - 1]), tuple(px[k]), (0, 0, 255), 2)
cv2.circle(img, tuple(px[0]), 6, (255, 80, 0), -1)
cv2.circle(img, tuple(px[-1]), 6, (0, 200, 0), -1)
img = cv2.flip(img, 0)
pad = np.full((30, img.shape[1], 3), 255, np.uint8)
cv2.putText(pad, f"map {MAP_ID}: colour top view, {len(rows)} views, points below {MAX_Z} m, {RES*100:.1f} cm cells",
            (6, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
cv2.imwrite(OUT, np.vstack([pad, img]))
print(f"saved {OUT}: {len(P)} points, {Wd}x{Hd} cells, K fx={K[0,0]:.0f}, depth {dep.dtype} {dep.shape}, img {img.shape}")
