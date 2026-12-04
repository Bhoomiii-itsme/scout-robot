"""Draw every mapping session stored in a COPY of rtabmap.db (never the live one).

    python3 db_session_maps.py COPY.db OUT_DIR

For each map_id: the robot path (odometry poses saved with each node, blue -> red by time, green dot = last)
on top of the local occupancy cells each node saved (white = free/ground, black = obstacle).
Poses are the raw (unoptimised) ones stored per node, so a long session may look a little bent.
"""
import os
import sqlite3
import struct
import sys
import zlib

import cv2
import numpy as np

DB, OUT = sys.argv[1], sys.argv[2]
RES = 0.05
os.makedirs(OUT, exist_ok=True)
c = sqlite3.connect(f"file:{DB}?mode=ro", uri=True)


def pose(blob):
    if not blob or len(blob) < 48:
        return None
    m = np.frombuffer(blob[:48], np.float32).reshape(3, 4)
    return None if not np.isfinite(m).all() or not m.any() else m


def cells(blob):
    """rtabmap compressData2: zlib(data) + int32 rows, cols, type at the end."""
    if not blob or len(blob) < 12:
        return np.zeros((0, 2), np.float32)
    rows, cols, typ = struct.unpack("<iii", blob[-12:])
    raw = zlib.decompress(blob[:-12])
    ch = (typ >> 3) + 1
    a = np.frombuffer(raw, np.float32).reshape(-1, ch)
    return a[:, :2]


for map_id, n, t0, t1 in c.execute("select map_id,count(*),min(stamp),max(stamp) from Node group by map_id").fetchall():
    rows = c.execute("select n.id,n.pose,d.ground_cells,d.obstacle_cells,d.empty_cells from Node n "
                     "left join Data d on d.id=n.id where n.map_id=? order by n.id", (map_id,)).fetchall()
    path, free, occ = [], [], []
    for nid, pb, g, o, e in rows:
        P = pose(pb)
        if P is None:
            continue
        R, t = P[:2, :2], P[:2, 3]
        path.append(t.copy())
        for blob, dst in ((g, free), (e, free), (o, occ)):
            try:
                pts = cells(blob)
            except Exception:  # noqa: BLE001
                continue
            if len(pts):
                dst.append(pts @ R.T + t)
    if not path:
        print(f"map {map_id}: no poses")
        continue
    path = np.array(path)
    free = np.vstack(free) if free else np.zeros((0, 2))
    occ = np.vstack(occ) if occ else np.zeros((0, 2))
    allp = np.vstack([path, free, occ])
    lo, hi = allp.min(0) - 0.5, allp.max(0) + 0.5
    W, H = (np.ceil((hi - lo) / RES).astype(int) + 1)
    S = max(1, min(8, int(900 / max(W, H))))
    img = np.full((H, W, 3), 160, np.uint8)

    def ij(p):
        q = ((p - lo) / RES).astype(int)
        return q[:, 0], q[:, 1]

    VOTE = os.environ.get("VOTE") == "1"   # black only where obstacle hits outnumber free hits
    fh = np.zeros((H, W), np.int32); oh = np.zeros((H, W), np.int32)
    if len(free):
        x, y = ij(free); np.add.at(fh, (y, x), 1)
    if len(occ):
        x, y = ij(occ); np.add.at(oh, (y, x), 1)
    img[fh > 0] = 255
    img[(oh > fh) if VOTE else (oh > 0)] = 0
    img = cv2.resize(img, (W * S, H * S), interpolation=cv2.INTER_NEAREST)
    px = (((path - lo) / RES) * S).astype(int)
    for k in range(1, len(px)):
        f = k / len(px)
        cv2.line(img, tuple(px[k - 1]), tuple(px[k]), (int(255 * (1 - f)), 0, int(255 * f)), 2)
    cv2.circle(img, tuple(px[-1]), 6, (0, 170, 0), -1)
    img = cv2.flip(img, 0)
    dist = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    ext = hi - lo - 1.0
    label = f"map {map_id}: {n} nodes, {t1 - t0:.0f} s, path {dist:.1f} m, area {ext[0]:.1f} x {ext[1]:.1f} m"
    pad = np.full((30, img.shape[1], 3), 255, np.uint8)
    cv2.putText(pad, label, (6, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    out = os.path.join(OUT, f"session_map{map_id}{'_vote' if VOTE else ''}.png")
    cv2.imwrite(out, np.vstack([pad, img]))
    print(out, "|", label, "| t0", t0)
