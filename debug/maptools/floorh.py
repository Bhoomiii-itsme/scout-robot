"""Estimate true camera height/pitch above the floor from depth stored in an rtabmap DB (RVL)."""
import sqlite3, struct, sys, numpy as np
def rvl(b, n):
    words = np.frombuffer(b[: len(b) // 4 * 4], dtype='<u4'); wi = [0]; nib = [0, 0]  # buffer, count
    def nibble():
        if nib[1] == 0:
            nib[0] = int(words[wi[0]]); wi[0] += 1; nib[1] = 8
        nib[1] -= 1; v = (nib[0] >> 28) & 0xF; nib[0] = (nib[0] << 4) & 0xFFFFFFFF; return v
    def vle():
        v = 0; sh = 0
        while True:
            x = nibble(); v |= (x & 7) << sh; sh += 3
            if not (x & 8): return v
    out = np.zeros(n, np.uint16); i = 0; prev = 0
    while i < n:
        z = vle(); i += z
        nz = vle()
        for _ in range(nz):
            p = vle(); d = (p >> 1) ^ -(p & 1); cur = prev + d; out[i] = cur; i += 1; prev = cur
    return out
db, ids = sys.argv[1], [int(x) for x in sys.argv[2:]]
c = sqlite3.connect(db); K = (603.92, 603.84, 324.6, 243.85)
for i in ids:
    b = c.execute('select depth from Data where id=?', (i,)).fetchone()[0]
    w, h = struct.unpack_from('<ii', b, 8)
    d = rvl(b[16:], w * h).reshape(h, w).astype(np.float32) * 0.001
    v, u = np.mgrid[0:h, 0:w]; sel = (d > 0.3) & (d < 3.0) & (v > K[3] + 30)
    z = d[sel]; x = (u[sel] - K[2]) * z / K[0]; y = (v[sel] - K[3]) * z / K[1]
    P = np.stack([x, y, z], 1); rng = np.random.default_rng(0); best = None
    for _ in range(400):
        s = P[rng.choice(len(P), 3, replace=False)]; nr = np.cross(s[1] - s[0], s[2] - s[0]); L = np.linalg.norm(nr)
        if L < 1e-9: continue
        nr /= L; dd = -nr @ s[0]; k = (np.abs(P @ nr + dd) < 0.015).sum()
        if abs(nr[1]) > 0.85 and (best is None or k > best[0]): best = (k, nr, dd)
    if best:
        k, nr, dd = best
        if nr[1] > 0: nr, dd = -nr, -dd
        print(f'node {i}: floor {k}/{len(P)} pts, camera {abs(dd):.3f} m above floor, pitch {np.degrees(np.arctan2(-nr[2], -nr[1])):+.1f} deg (+=nose down)')
    else: print(f'node {i}: no floor')
