"""SIL figures and numbers of the article (from the output of paper_runs.sh, pap_<mode>_dd<..>_dpsi<..>.csv).
Output: ../paper/figs/sil_envelope.pdf, ../paper/figs/sil_time.pdf, ../review_round1_20261106/sil_paper_summary.csv, numbers to stdout.
Usage: python3 fig_paper.py <CSV directory>"""
import sys, os, re, glob, numpy as np, pandas as pd, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from metrics import events, GEAR
D = sys.argv[1]
HERE = os.path.dirname(os.path.abspath(__file__))
FIGS = os.path.join(HERE, '..', 'paper', 'figs')
C_SM, C_DS, INK, GRID = '#2a78d6', '#eb6834', '#52514e', '#e6e5e0'
LAB = {'route_direct': 'Direct switch (previous)', 'smooth': 'VSM'}
STY = {'route_direct': (C_DS, '--', 's'), 'smooth': (C_SM, '-', 'o')}
plt.rcParams.update({'font.size': 8, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.edgecolor': '#b0afaa',
                     'axes.labelcolor': INK, 'xtick.color': INK, 'ytick.color': INK})

def parse(b):
    m = re.match(r'pap_(smooth|route_direct)_dd(m?)([\d.]+)_dpsi(m?)([\d.]+)\.csv', b)
    dd = float(m.group(3)) * (-1 if m.group(2) else 1)   # value given to the driver node (negative = Tokoname direction)
    dp = float(m.group(5)) * (-1 if m.group(4) else 1)
    return m.group(1), dd, dp

rows = []
for p in sorted(glob.glob(os.path.join(D, 'pap_*.csv'))):
    mode, dd, dp = parse(os.path.basename(p))
    x = pd.read_csv(p); x['tt'] = x.t - x.t.iloc[0]; x = x[x.sel.notna()].reset_index(drop=True)
    for e in events(p):
        # settled position due to the heading difference: mean true lateral position 8-15 s after the entry handover minus the mean over the 1 s before the handover
        t0 = e['t']; s = x.tt.values
        pre = x.true_lat[(s > t0 - 1) & (s < t0)].mean(); post = x.true_lat[(s > t0 + 8) & (s < t0 + 15)].mean()
        rows.append(dict(mode=mode, dd_cm=abs(dd) * 100, dpsi=dp, settle_cm=(post - pre) * 100, **e))
df = pd.DataFrame(rows)
df = df[df.dd_cm <= 40.0 + 1e-6]  # 50 cm is exactly at the 0.5 m acceptance limit of the correction, so it is excluded
df.to_csv(os.path.join(HERE, '..', 'review_round1_20261106', 'sil_paper_summary.csv'), index=False)

# ---- Figure: envelope of the rate ----
fig, ax = plt.subplots(2, 2, figsize=(7.0, 5.0), sharey=True)
for c, (k, title) in enumerate([('G->N', r'GNSS$\to$LiDAR/NDT (section entrance)'), ('N->G', r'LiDAR/NDT$\to$GNSS (section exit)')]):
    for r, (var, sel, xl) in enumerate([('dd_cm', df.dpsi == 0, r'Lateral discrepancy $|\Delta d|$ [cm]'),
                                        ('dpsi', df.dd_cm == 0, r'Heading discrepancy $\Delta\psi$ [deg]')]):
        a = ax[r, c]
        sub = df[(df.kind == k) & sel]
        for mode in ['route_direct', 'smooth']:
            col, ls, mk = STY[mode]
            s = sub[sub['mode'] == mode].sort_values(var)
            a.plot(s[var], s.rate_max, ls, color=col, lw=2, marker=mk, ms=4, label=LAB[mode])
        if var == 'dd_cm':
            a.axvspan(1.3, 11.4, color=INK, alpha=0.08, lw=0)
            a.annotate('Tokoname', (6.3, 0.97), xycoords=('data', 'axes fraction'), ha='center', va='top', fontsize=6.5, color=INK)
        a.set_xlabel(xl)
        if c == 0: a.set_ylabel('Peak steering-wheel rate\nwithin 1 s [deg/s]')
        if r == 0: a.set_title(title, fontsize=8.5, color=INK)
        a.grid(axis='y', color=GRID, lw=0.6)
ax[1, 0].legend(frameon=False, loc='upper center')
fig.tight_layout(); fig.savefig(os.path.join(FIGS, 'sil_envelope.pdf')); fig.savefig(os.path.join(FIGS, 'sil_envelope.png'), dpi=150)

# ---- Figure: time histories (entry, 7.7 cm and 30 cm) ----
fig, ax = plt.subplots(2, 2, figsize=(7.0, 4.6), sharex=True)
for c, tag in enumerate(['0.077', '0.30']):
    for mode in ['route_direct', 'smooth']:
        col, ls, _ = STY[mode]
        x = pd.read_csv(os.path.join(D, 'pap_%s_ddm%s_dpsi0.csv' % (mode, tag)))
        x['tt'] = x.t - x.t.iloc[0]; x = x[x.sel.notna()].reset_index(drop=True)
        i = x.index[x.sel.diff().fillna(0) != 0][0]; t0 = x.tt[i]
        w = x[(x.tt > t0 - 1) & (x.tt < t0 + 2.5)]  # cut here: the route enters a curve 3 s later
        sw = np.degrees(w.steer_cmd) * GEAR
        ax[0, c].plot(w.tt - t0, sw - sw[w.tt < t0].mean(), ls, color=col, lw=2, label=LAB[mode])
        lat = w.true_lat * 100
        ax[1, c].plot(w.tt - t0, lat - lat[w.tt < t0].mean(), ls, color=col, lw=2)
    ax[0, c].set_title(r'$|\Delta d|$ = %s cm' % ('7.7' if tag == '0.077' else '30'), fontsize=8.5, color=INK)
    ax[1, c].set_xlabel('Time from handover [s]')
    for a in ax[:, c]:
        a.axvline(0, color=INK, lw=0.6, ls=':'); a.grid(color=GRID, lw=0.6)
ax[0, 0].set_ylabel('Change of steering-wheel\ncommand [deg]'); ax[1, 0].set_ylabel('Lateral position\nof vehicle [cm]')
ax[0, 0].legend(frameon=False, fontsize=7)
fig.tight_layout(); fig.savefig(os.path.join(FIGS, 'sil_time.pdf')); fig.savefig(os.path.join(FIGS, 'sil_time.png'), dpi=150)

# ---- Numbers ----
pd.set_option('display.width', 200)
print(df[df.dpsi == 0].pivot_table(index='dd_cm', columns=['kind', 'mode'], values=['rate_max', 'dev_max']).round(1).to_string())
print(df[df.dd_cm == 0].pivot_table(index='dpsi', columns=['kind', 'mode'], values=['rate_max', 'dev_max', 'settle_cm']).round(1).to_string())
