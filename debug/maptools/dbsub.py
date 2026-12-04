"""dbsub.py SRC DST FIRST LAST : copy nodes FIRST..LAST (with data, links, admin) into a new rtabmap DB"""
import sqlite3, sys
s = sqlite3.connect(sys.argv[1]); d = sqlite3.connect(sys.argv[2]); a, b = int(sys.argv[3]), int(sys.argv[4])
for t, n, q in s.execute("select type,name,sql from sqlite_master where sql is not null and type='table'"): d.execute(q)
def cp(t, where, args=()):
    cols = len(s.execute(f'select * from {t} limit 0').description); ph = ','.join('?' * cols)
    d.executemany(f'insert into {t} values ({ph})', s.execute(f'select * from {t} {where}', args))
for t in ('Node', 'Data', 'Statistics'): cp(t, 'where id between ? and ?', (a, b))
cp('Link', 'where from_id between ? and ? and to_id between ? and ?', (a, b, a, b))
for t in ('Admin', 'Info'): cp(t, '')
for t, n, q in s.execute("select type,name,sql from sqlite_master where sql is not null and type in ('index','trigger')"):
    try: d.execute(q)
    except Exception as e: print(e)
d.commit(); print('nodes', d.execute('select count(*) from Node').fetchone()[0])
