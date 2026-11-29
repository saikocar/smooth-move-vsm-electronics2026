"""Summarizes the output CSV files of sweep.sh (names yc<heading>_comp<true|false>_dd<m>_dpsi<deg>.csv) into a table of per-handover metrics.
Usage: python3 summary.py <CSV directory> [output csv]"""
import sys, os, re, glob, pandas as pd
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from metrics import events
rows = []
for p in sorted(glob.glob(os.path.join(sys.argv[1], 'yc*_comp*_dd*_dpsi*.csv'))):
    m = re.match(r'yc([\d.]+)_comp(true|false)_dd([\d.]+)_dpsi([\d.]+)\.csv', os.path.basename(p))
    for e in events(p):
        rows.append(dict(yc=float(m.group(1)), comp=m.group(2) == 'true', dd=float(m.group(3)), dpsi=float(m.group(4)), **e))
df = pd.DataFrame(rows)
out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(sys.argv[1], 'summary.csv')
df.to_csv(out, index=False)
pd.set_option('display.width', 200)
for yc in sorted(df.yc.unique()):
    print('== GNSS heading rotation', yc, 'deg')
    t = df[df.yc == yc].pivot_table(index=['dd', 'dpsi'], columns=['kind', 'comp'], values='rate_max').round(0)
    print(t.to_string())
