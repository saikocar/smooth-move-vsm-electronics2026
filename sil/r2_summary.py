"""Summarizes the simulation results of the second review round (2026-11-24).
Input: out/r2{A,B,C}_*.csv (written by r2_compare.sh, 100 Hz)
Output: CSV with one row per handover (stdout). Columns:
  case, method, diff, rep, kind (G->N entry / N->G exit),
  rate_max   maximum rate of the steering command in the 1 s after the handover (as steering-wheel angle, deg/s; same measure as for Tokoname, metrics.py)
  dev_max    maximum deviation of the steering command in the 2 s after the handover (deg)
  ay_max     maximum lateral acceleration in the 2 s after the handover (m/s^2, from the commanded steering angle)
  dur_s      time until the correction has returned to 0 (s): from the handover until the correction of the incoming source is within 1 mm and 0.01 deg
  lat_jump   jump of the lateral offset seen by the controller (cur_lat) across the handover, 0.1 s before/after (m)
Usage: python3 r2_summary.py out/r2*.csv > r2_events.csv
"""
import sys, re, numpy as np, pandas as pd
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from metrics import events


def recovery(d, t0, kind):
    s = d.tt.values
    c_d = (d.cL_d if kind == 'G->N' else d.cG_d).values
    c_p = (d.cL_psi if kind == 'G->N' else d.cG_psi).values
    after = s >= t0
    idx = np.where(after & (np.abs(c_d) <= 1e-3) & (np.abs(c_p) <= 0.01))[0]
    # right after the handover the correction is applied, so take the first time it has "returned" (if it is still 0, there was no correction = 0)
    dur = (s[idx[0]] - t0) if len(idx) else np.nan
    pre = (s >= t0 - 0.1) & (s < t0)
    post = (s >= t0) & (s <= t0 + 0.1)
    jump = np.nanmax(np.abs(d.cur_lat.values[post] - np.nanmean(d.cur_lat.values[pre]))) if post.any() and pre.any() else np.nan
    return dur, jump


def main(paths):
    rows = []
    for p in paths:
        name = p.split('/')[-1][:-4]
        mb = re.match(r'(r2(?:y0)?B)_(r[dp][\d.]+)_((?:dd|p)[\d.]+)$', name)  # runs with a swept recovery rate
        m = mb or re.match(r'(r2(?:y0)?[AC])_(.+?)_(d\d+|p[\d.]+|dd[\d.]+_p-?[\d.]+)(?:_(\d))?$', name)
        grp, meth, diff = (m.group(1), m.group(2), m.group(3)) if m else ('?', name, '')
        rep = (m.group(4) if m and m.lastindex >= 4 else None)
        d = pd.read_csv(p); d['tt'] = d.t - d.t.iloc[0]
        d = d[d.sel.notna()].reset_index(drop=True)
        for e in events(p):
            dur, jump = recovery(d, e['t'], e['kind'])
            rows.append(dict(case=name, group=grp, method=meth, diff=diff, rep=rep, kind=e['kind'],
                             rate_max=round(e['rate_max'], 1), dev_max=round(e['dev_max'], 1),
                             ay_max=round(e['ay_max'], 3), dur_s=round(dur, 2) if dur == dur else None,
                             lat_jump=round(jump, 4)))
    pd.DataFrame(rows).to_csv(sys.stdout, index=False)


if __name__ == '__main__':
    main(sys.argv[1:])
