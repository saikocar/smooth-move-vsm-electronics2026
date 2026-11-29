"""Compares the rate of the steering command (as steering-wheel angle, deg/s) in the 1 s right after each handover with ordinary 1 s windows without a handover (2026-11-06).
Input: the Tokoname xlsx files (load.py) and event_metrics.csv. Rates are 0.1 s differences. The measured steering angle (CAN) is not used because its resolution is coarse (about 2.3 deg)."""
import numpy as np, pandas as pd
from load import load_all
D = load_all(); E = pd.read_csv('event_metrics.csv')
def rate(x, s, k=10):
    r = np.full(len(x), np.nan); r[k:] = (x[k:] - x[:-k]) / (s[k:] - s[:-k]); return r
H, B = [], []
for i, d in D.items():
    s = d.s.values; c = abs(rate(d.steer_cmd.values.astype(float) * 20, s))  # tyre angle x steering gear ratio 20
    tcs = [r.t_trig + r.lag for _, r in E[E.seg == i].iterrows()]
    for tc in tcs:
        w = (s >= tc - 0.05) & (s <= tc + 1.0); H.append(np.nanmax(c[w]))
    for t0 in np.arange(s[0] + 0.2, s[-1] - 1.1, 0.5):
        if min(abs(t0 + 0.05 - tc) for tc in tcs) < 2: continue
        w = (s >= t0) & (s <= t0 + 1.05); B.append(np.nanmax(c[w]))
H, B = np.array(H), np.array(B)
print('right after handover n=%d: median %.0f, max %.0f deg/s' % (len(H), np.median(H), H.max()))
print('ordinary 1 s n=%d: median %.0f, 90th percentile %.0f, max %.0f deg/s' % (len(B), np.median(B), np.percentile(B, 90), B.max()))
