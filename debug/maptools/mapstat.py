"""mapstat.py NAME... : occupancy stats + png (x4) for reprocessed maps, and loop-closure / timing stats from logs."""
import sys, re, numpy as np, cv2
for n in sys.argv[1:]:
    g = cv2.imread(n + '_map.pgm', -1)
    if g is None: print(n, 'no map'); continue
    occ = int((g < 50).sum()); free = int((g > 230).sum())
    log = open(n + '.log', errors='ignore').read()
    ms = [int(x) for x in re.findall(r'nodes \[id=\d+ map=\d+ opt_graph=\d+\]\.\.\. (\d+)ms', log)]
    tot = re.findall(r'Total loop closures = (\d+) \(Loop=(\d+), Prox=(\d+)', log)
    rej = log.count('Rejecting all added loop closures')
    print(f'{n:12s} map {g.shape[1]}x{g.shape[0]} occupied {occ:5d} free {free:6d} occ/free {occ/max(free,1):.3f} | loops {tot[-1] if tot else "?"} rejected {rej} | median {np.median(ms) if ms else 0:.0f} ms/node')
    big = cv2.resize(g, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
    cv2.putText(big, n, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, 0, 2)
    cv2.imwrite(n + '_map.png', big)
