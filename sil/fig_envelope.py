"""Figure of the SIL results: maximum rate of the steering command (as steering-wheel angle) in the 1 s right after the handover vs. the size of the difference.
Input: summary.csv written by summary.py. Output: ../paper/figs/sil_envelope.pdf (and png).
Usage: python3 fig_envelope.py <summary.csv> [GNSS heading rotation deg, default 0.1 = Tokoname setting]"""
import sys, os, pandas as pd, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
df = pd.read_csv(sys.argv[1]); yc = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
df = df[(df.yc == yc) & (df.dd <= 0.5) & (df.dpsi <= 3.0)]  # differences beyond the correction limit of 0.5 m and the 3 deg acceptance check are not considered
C_SM, C_DS, INK = '#2a78d6', '#eb6834', '#52514e'
plt.rcParams.update({'font.size': 8, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.edgecolor': '#b0afaa', 'axes.labelcolor': INK, 'xtick.color': INK, 'ytick.color': INK})
fig, ax = plt.subplots(2, 2, figsize=(7.0, 5.0), sharey=True)
kinds = [('G->N', r'GNSS$\to$LiDAR/NDT (section entrance)'), ('N->G', r'LiDAR/NDT$\to$GNSS (section exit)')]
for c, (k, title) in enumerate(kinds):
    for r, (var, other, scale, xl) in enumerate([('dd', 'dpsi', 100, r'Lateral discrepancy $|\Delta d|$ [cm]'),
                                                 ('dpsi', 'dd', 1, r'Heading discrepancy $|\Delta\psi|$ [deg]')]):
        a = ax[r, c]
        sub = df[(df.kind == k) & (df[other] == 0)]
        for comp, col, ls, mk, lab in [(False, C_DS, '--', 's', 'Direct switch'), (True, C_SM, '-', 'o', 'VSM')]:
            s = sub[sub.comp == comp].sort_values(var)
            a.plot(s[var] * scale, s.rate_max, ls, color=col, lw=2, marker=mk, ms=4, label=lab)
        if var == 'dd':
            a.axvspan(1.3, 11.4, color=INK, alpha=0.08, lw=0)
            a.annotate('Tokoname', (6.3, 0.97), xycoords=('data', 'axes fraction'), ha='center', va='top', fontsize=6.5, color=INK)
        a.set_xlabel(xl)
        if c == 0: a.set_ylabel('Peak steering-wheel rate\nwithin 1 s [deg/s]')
        if r == 0: a.set_title(title, fontsize=8.5, color=INK)
        a.grid(axis='y', color='#e6e5e0', lw=0.6)
ax[1, 0].legend(frameon=False, loc='upper left')
fig.tight_layout()
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'paper', 'figs', 'sil_envelope')
fig.savefig(out + '.pdf'); fig.savefig(out + '.png', dpi=150)
print('wrote', out + '.pdf')
