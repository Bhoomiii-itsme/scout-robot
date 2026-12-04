"""Copy every readable row of a (partly corrupt) rtabmap DB into a new file. dbrecover.py SRC DST"""
import sqlite3, sys
src = sqlite3.connect(f'file:{sys.argv[1]}?mode=ro', uri=True); dst = sqlite3.connect(sys.argv[2])
objs = src.execute("select type,name,sql from sqlite_master where sql is not null").fetchall()
for t, n, s in objs:
    if t == 'table': dst.execute(s)
for t, n, s in objs:
    if t != 'table': continue
    try: ids = [r[0] for r in src.execute(f'select rowid from "{n}"')]
    except Exception as e:
        ids = []; lo = 0
        # walk rowids in chunks to skip bad pages
        mx = 0
        try: mx = src.execute(f'select max(rowid) from "{n}"').fetchone()[0] or 0
        except Exception: pass
        ids = range(0, mx + 1)
    cols = len(src.execute(f'select * from "{n}" limit 0').description)
    ok = bad = 0
    for i in ids:
        try: r = src.execute(f'select * from "{n}" where rowid=?', (i,)).fetchone()
        except Exception: bad += 1; continue
        if r is None: continue
        dst.execute(f'insert into "{n}" values ({",".join("?"*cols)})', r); ok += 1
    dst.commit(); print(n, 'rows', ok, 'unreadable', bad)
for t, n, s in objs:
    if t in ('index', 'trigger', 'view'):
        try: dst.execute(s)
        except Exception as e: print('skip', n, e)
dst.commit()
