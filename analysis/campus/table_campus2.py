"""Table 6 (comparison of the recovery laws on the bus), from the tests of 2026-11-28 and 2026-11-29 together. Handovers A (to GNSS) and B (to LiDAR/NDT), normal route.
Input: ../campus_<day>/events_<day>.csv (output of campus_events_20261128.py), lateral acceleration from the ISA-100C ../campus_20261129/imu_lateral_events_20261129.csv
Excluded laps are listed in EX (whole laps) and EX_A (handover A only).
  If a lap has several handovers in the same direction, only the first is used.
Output: LaTeX rows on screen, and the numbers quoted in the text (ranges, counts, lateral acceleration)
Usage: python3 table_campus2.py"""
import os, pandas as pd, numpy as np
H = os.path.dirname(os.path.abspath(__file__))
EX = {'20261128': {'18', '19', 'R1', 'P7'}, '20261129': {'D01'}}
EX_A = {'20261128': {'1', '16'}}
G = []
for d in EX:
    e = pd.read_csv(os.path.join(H, '..', f'campus_{d}', f'events_{d}.csv'), dtype={'lap': str})
    e = e[e.lap.notna() & (e.lap != '_end') & ~e.lap.isin(EX[d])]
    e = e.groupby(['lap', 'to'], sort=False).first().reset_index()
    e = e[~((e.to == 'LiDAR/NDT') & (e.vmin < 1.5))]
    e = e[~((e.to == 'GNSS') & e.lap.isin(EX_A.get(d, set())))]
    e['day'] = d; e['par'] = e.param.fillna(0).astype(float); G.append(e)
E = pd.concat(G, ignore_index=True)
E = E[E.route == 'normal']
LAW = [('rate', 0.0, 'Fixed rate'), ('jerk', 0.1, 'Jerk-limited, $j=0.1$'), ('exp', 2.0, r'First order, $\tau=2$~s')]
f = lambda x: '%.0f' % x
for pt, to, name in (('A', 'GNSS', 'Handover A (straight section)'), ('B', 'LiDAR/NDT', 'Handover B (arc of the roundabout)')):
    print(r'\multicolumn{7}{l}{\textit{%s}} \\' % name)
    for law, par, lab in LAW:
        row = [lab]
        for off in (0, 10, 20, 30, 40):
            c = E[(E.to == to) & (E.law == law) & (E.par == par) & (E.offset_cm == off)].rate_max
            row.append('%s (%s--%s)' % (f(c.median()), f(c.min()), f(c.max())) if len(c) > 1 else (f(c.iloc[0]) if len(c) else '--'))
        r = E[(E.to == to) & (E.law == law) & (E.par == par) & (E.offset_cm >= 10)].recovery_s
        row.append('%.1f--%.1f' % (r.min(), r.max()))
        print(' & '.join(row) + r' \\')
T6 = E[[(l, p) in {(l0, p0) for l0, p0, _ in LAW} for l, p in zip(E.law, E.par)]]   # only the three settings of Table 6
n = T6.groupby(['to', 'law', 'par', 'offset_cm']).size()
print('Table 6: repetitions per cell %d--%d, handovers %d (A %d / B %d)' % (n.min(), n.max(), len(T6), (T6.to == 'GNSS').sum(), (T6.to == 'LiDAR/NDT').sum()))
X = E.drop(T6.index)
print('additional settings at 40 cm, not in Table 6: %d handovers %s' % (len(X), X.groupby(['law', 'par']).size().to_dict()))
print('minimum speed at B: %.2f--%.2f m/s, at A: %.2f--%.2f' % (E[E.to == 'LiDAR/NDT'].vmin.min(), E[E.to == 'LiDAR/NDT'].vmin.max(), E[E.to == 'GNSS'].vmin.min(), E[E.to == 'GNSS'].vmin.max()))
print('maximum of |difference| - injected offset: %.1f cm' % (np.abs(np.abs(E.dd_cm) - E.offset_cm)[E.to == 'LiDAR/NDT'].max()))
# lateral acceleration (2026-11-29 only, ISA-100C)
I = pd.read_csv(os.path.join(H, '..', 'campus_20261129', 'imu_lateral_events_20261129.csv'), dtype={'lap': str})
I = I[I.lap.notna() & (I.lap != '_end') & (I.lap != 'D01')].groupby(['lap', 'to'], sort=False).first().reset_index()
for to in ('GNSS', 'LiDAR/NDT'):
    x = I[I.to == to]
    print('%s: maximum lateral acceleration, window %.2f--%.2f (median %.2f), baseline %.2f--%.2f (median %.2f) m/s2, n=%d' % (to, x.ay_max.min(), x.ay_max.max(), x.ay_max.median(), x.ay_base.min(), x.ay_base.max(), x.ay_base.median(), len(x)))
    for law in ('rate', 'jerk', 'exp'):
        y = x[(x.law == law) & (x.route == 'normal')]
        print('   %s: 0 cm %.2f / 40 cm %.2f' % (law, y[y.offset_cm == 0].ay_max.median(), y[y.offset_cm == 40].ay_max.median()))
