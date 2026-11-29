"""Entry handover at 10 km/h with differences of 5/10/20 cm: time history of the steering command (as steering-wheel angle), direct handover and Smooth Move side by side (diagnostic plot).
Input: <SIL work directory>/ok10/ok10_1_<mode>_dd<m>.csv. Output: ../review_round1_20261106/ok10_time.png"""
import os, numpy as np, pandas as pd, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
D = os.path.join(os.environ['SIL_WORK'], 'ok10')
C = {'route_direct': ('#eb6834', '--', 'Direct switch'), 'smooth': ('#2a78d6', '-', 'Smooth Move')}
fig, ax = plt.subplots(1, 3, figsize=(9, 2.8), sharey=True)
for a, dd in zip(ax, ['0.05', '0.10', '0.20']):
    for mode, (col, ls, lab) in C.items():
        d = pd.read_csv(os.path.join(D, 'ok10_1_%s_dd%s.csv' % (mode, dd)))
        d['tt'] = d.t - d.t.iloc[0]; d = d[d.sel.notna()].reset_index(drop=True)
        i = d.index[d.sel.diff().fillna(0) != 0][0]; t0 = d.tt[i]
        w = d[(d.tt > t0 - 1) & (d.tt < t0 + 4)]
        sw = np.degrees(w.steer_cmd) * 20
        a.plot(w.tt - t0, sw - sw[w.tt < t0].mean(), ls, color=col, lw=2, label=lab)
    a.axvline(0, color='#52514e', lw=0.6, ls=':')
    a.set_title('lateral discrepancy %d cm, 10 km/h' % int(float(dd) * 100), fontsize=8.5)
    a.set_xlabel('time from handover [s]'); a.grid(color='#e6e5e0', lw=0.6)
ax[0].set_ylabel('steering-wheel command\nchange [deg]'); ax[0].legend(frameon=False, fontsize=7)
for a in ax: a.spines['top'].set_visible(False); a.spines['right'].set_visible(False)
fig.tight_layout(); out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'review_round1_20261106', 'ok10_time.png')
fig.savefig(out, dpi=150); print('wrote', out)
