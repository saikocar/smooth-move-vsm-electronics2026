"""Preparation of the vehicle tests (2026-11-26): summary for selecting the limit j of the jerk-limited recovery law (clothoid) from the simulation of the campus lap.
Input: directory with out/r2camp_*.csv (r2_campus.sh, VSM and direct handover) and out/r2campj_*.csv (r2_campus_jerk.sh)
Output: per-handover values sil/r2_campus_jerk_events.csv and a table of the median (min-max) per condition (stdout)
  rate_max  maximum steering-wheel rate in the 1 s after the handover [deg/s] (from the steering command; same measure as Table 4 for the vehicle)
  dur_s     time until the correction has returned to 0 [s]
  dist_m    distance travelled meanwhile [m] (to check that it fits within the test section)
Handovers: N->G = LiDAR/NDT -> GNSS on the straight on the west side, G->N = GNSS -> LiDAR/NDT inside the roundabout circle
Runs in which the vehicle left the route right after start-up (1 m or more from the route in the 1 s before the handover) are excluded (as in r2_campus_events.csv).
Usage: python3 campus_jerk_summary.py <CSV directory>
"""
import sys, os, re, glob
import numpy as np, pandas as pd
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from metrics import events
from r2_summary import recovery

src = sys.argv[1]
rows = []
for f in sorted(glob.glob(os.path.join(src, 'r2camp*_*.csv'))):
    b = os.path.basename(f)[:-4]
    m = re.match(r'r2camp_(direct|vsm)_dd([\d.]+)_(\d)$', b) or re.match(r'r2camp[je]_((?:jerk|exp)[\d.]+)_dd([\d.]+)_(\d)$', b)
    if not m:
        continue
    meth, dd, rep = m.group(1), float(m.group(2)), int(m.group(3))
    d = pd.read_csv(f); d['tt'] = d.t - d.t.iloc[0]; d = d[d.sel.notna()].reset_index(drop=True)
    for e in events(f):
        if e['t'] < 5:   # handover at start-up that fixes the source to LiDAR/NDT (not a test handover)
            continue
        pre = (d.tt >= e['t'] - 1) & (d.tt < e['t'])
        off = float(np.nanmax(np.abs(d.cur_lat[pre]))) if pre.any() else np.nan
        dur, _ = recovery(d, e['t'], e['kind'])
        post = (d.tt >= e['t']) & (d.tt <= e['t'] + (dur if dur == dur else 0))
        v = float(np.nanmean(d.v[post])) if 'v' in d and post.any() else np.nan
        rows.append(dict(meth=meth, dd=dd, rep=rep, kind=e['kind'], rate=e['rate_max'], ay=e['ay_max'],
                         dur_s=dur, dist_m=dur * v if dur == dur and v == v else np.nan, off_route=off))
ev = pd.DataFrame(rows)
ev['bad_start'] = ev.off_route > 1.0
ev.to_csv(os.path.join(HERE, 'r2_campus_jerk_events.csv'), index=False)
g = ev[~ev.bad_start]
amb = g[(g.meth == 'vsm') & (g.dd == 0)].groupby('kind').rate.median()
print('VSM with difference 0 (baseline)', amb.round(1).to_dict(), '  excluded runs', int(ev.bad_start.sum()))
order = ['direct', 'vsm'] + sorted([m for m in g.meth.unique() if m.startswith('jerk')], key=lambda s: float(s[4:])) + sorted([m for m in g.meth.unique() if m.startswith('exp')], key=lambda s: float(s[3:]))
for kind in ['N->G', 'G->N']:
    print(f'\n== {kind} ==  steering-wheel rate median (min-max) [deg/s] / recovery time [s] / distance [m]')
    t = g[g.kind == kind].groupby(['meth', 'dd']).agg(med=('rate', 'median'), lo=('rate', 'min'), hi=('rate', 'max'),
                                                     dur=('dur_s', 'median'), dist=('dist_m', 'median'), ay=('ay', 'max'), n=('rate', 'size'))
    for meth in order:
        if meth not in t.index.get_level_values(0):
            continue
        s = t.loc[meth]
        cells = [f"{dd*100:.0f}cm {r.med:.0f}({r.lo:.0f}-{r.hi:.0f}) {r.dur:.1f}s {r.dist:.0f}m ay{r.ay:.2f} n{r.n}" for dd, r in s.iterrows()]
        print(f'{meth:>10}: ' + ' | '.join(cells))
