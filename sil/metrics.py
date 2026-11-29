"""Computes per-handover metrics from the SIL CSV files.
Input: CSV written by run_one.sh (columns t, sel, steer_cmd [tyre angle rad], v, true_lat ...)
Output: for each handover, maximum rate of the steering command as steering-wheel angle [deg/s] (0.1 s differences, same measure as for the Tokoname records),
      maximum deviation from the value before the handover [deg], maximum lateral acceleration [m/s^2], change of the lateral position of the vehicle [m]."""
import sys, math, pandas as pd, numpy as np
GEAR, WB = 20.0, 4.4

def events(path, win=(-0.05, 1.0), win_dev=(-0.05, 2.0)):  # rate over the same 1 s window as for the Tokoname records
    d = pd.read_csv(path); d['tt'] = d.t - d.t.iloc[0]
    d = d[d.sel.notna()].reset_index(drop=True)
    s = d.tt.values; sw = np.degrees(d.steer_cmd.values) * GEAR
    k = 10
    rate = np.full(len(d), np.nan); rate[k:] = (sw[k:] - sw[:-k]) / (s[k:] - s[:-k])
    ay = d.v.values ** 2 * np.tan(d.steer_cmd.values) / WB
    out = []
    for i in d.index[d.sel.diff().fillna(0) != 0]:
        t0 = s[i]
        w = (s >= t0 + win[0]) & (s <= t0 + win[1])
        wd = (s >= t0 + win_dev[0]) & (s <= t0 + win_dev[1])
        pre = (s >= t0 - 0.5) & (s < t0)
        base = np.nanmean(sw[pre])
        post = (s >= t0 + 3) & (s <= t0 + 5)
        out.append(dict(kind='G->N' if d.sel[i] == 0 else 'N->G', t=round(t0, 2),
                        rate_max=np.nanmax(np.abs(rate[w])), dev_max=np.nanmax(np.abs(sw[wd] - base)),
                        ay_max=np.nanmax(np.abs(ay[wd])),
                        lat_shift=np.nanmean(d.true_lat.values[post]) - np.nanmean(d.true_lat.values[pre])))
    return out

if __name__ == '__main__':
    for p in sys.argv[1:]:
        for e in events(p):
            print(p.split('/')[-1], e)
