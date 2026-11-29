"""Second review round (2026-11-24): figure of the trade-off between "time to recover" and "maximum steering-wheel rate in the 1 s after the handover" for each recovery law.
Input: directory with the out/r2prof_*.csv files (written by r2_profiles.sh)
Output: paper/figs/recovery_tradeoff.pdf and the values per point sil/r2_profiles_events.csv
Usage: python3 fig_profiles.py <CSV directory>
"""
import sys, os, re, glob
import numpy as np, pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from metrics import events
from r2_summary import recovery

src = sys.argv[1]
rows = []
for f in sorted(glob.glob(os.path.join(src, 'r2prof_*.csv'))):
    m = re.match(r'r2prof_([a-z]+)([\d.]+)_(d\d+|p\d)(?:_r(\d))?\.csv', os.path.basename(f))
    fam, par, diff, rep = m.group(1), float(m.group(2)), m.group(3), int(m.group(4) or 1)
    d = pd.read_csv(f); d['tt'] = d.t - d.t.iloc[0]; d = d[d.sel.notna()].reset_index(drop=True)
    for e in events(f):
        if e['kind'] != 'G->N' or e['t'] < 5:
            continue
        dur, jump = recovery(d, e['t'], e['kind'])
        rows.append(dict(family=fam, param=par, diff=diff, rep=rep, rate_max=e['rate_max'], ay_max=e['ay_max'], dur_s=dur))
ev = pd.DataFrame(rows)
ev.to_csv(os.path.join(HERE, 'r2_profiles_events.csv'), index=False)
# runs with difference 0 (no correction): ordinary steering-wheel rate at this location (present even without recovery)
amb = ev[ev['diff'] == 'd00'].rate_max
amb_med = float(amb.median()) if len(amb) else None
# repetitions of the same condition: median as the marker, min-max as a vertical line
agg = (ev[ev['diff'] != 'd00'].groupby(['family', 'param', 'diff'])
       .agg(dur_s=('dur_s', 'median'), rate_med=('rate_max', 'median'), rate_lo=('rate_max', 'min'),
            rate_hi=('rate_max', 'max'), n=('rate_max', 'size')).reset_index())
agg.to_csv(os.path.join(HERE, 'r2_profiles_summary.csv'), index=False)

# colours: 4 categorical colours (default palette order, validated). Labels are written directly at the line ends; marker shapes also differ
FAM = [('rate', 'Fixed rate (VSM)', '#2a78d6', 'o', lambda p: f'{p:g} m/s'),
       ('jerk', 'Jerk-limited (clothoid)', '#eb6834', 's', lambda p: f'{p:g} m/s³'),
       ('exp', 'First order', '#1baf7a', '^', lambda p: f'τ={p:g} s'),
       ('fixed', 'Fixed duration', '#eda100', 'D', lambda p: f'T={p:g} s')]
NMIN = int(os.environ.get('NMIN', '3'))  # points with fewer repetitions than this are not drawn
PANELS = [('d10', 'Lateral 10 cm', 45), ('d40', 'Lateral 40 cm', 45), ('p3', 'Heading 3°', 90)]  # upper limit of the vertical axis (the one outlier is outside the plot and mentioned in the caption)
plt.rcParams.update({'font.size': 8, 'axes.spines.top': False, 'axes.spines.right': False})
fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.7))
for ax, (dk, title, ytop) in zip(axs, PANELS):
    for fam, name, col, mk, lab in FAM:
        s = agg[(agg.family == fam) & (agg['diff'] == dk) & (agg.n >= NMIN)].dropna(subset=['dur_s']).sort_values('dur_s')
        if s.empty:
            continue
        ax.vlines(s.dur_s, s.rate_lo, s.rate_hi, color=col, lw=0.9, alpha=0.6)
        ax.plot(s.dur_s, s.rate_med, '-', color=col, lw=1.5, marker=mk, ms=4.5, mec='white', mew=0.8, label=name)
    if amb_med is not None:
        ax.axhline(amb_med, color='#8a8a85', lw=1.0, ls='--', zorder=0)
        if dk == 'p3':
            ax.text(0.98, amb_med, 'no offset', transform=ax.get_yaxis_transform(),
                    ha='right', va='bottom', fontsize=7, color='#5c5c58')
    ax.set_title(title, fontsize=8.5)
    ax.set_xlabel('Recovery time [s]')
    ax.grid(color='#e5e5e2', lw=0.6); ax.set_axisbelow(True)
    ax.set_xlim(left=0); ax.set_ylim(0, ytop)
axs[0].set_ylabel('Peak steering-wheel rate [°/s]')
axs[0].legend(frameon=False, fontsize=7, loc='upper right')
fig.tight_layout()
out = os.path.join(HERE, '..', 'paper', 'figs', 'recovery_tradeoff.pdf')
fig.savefig(out); fig.savefig(out.replace('.pdf', '.png'), dpi=200)
print('wrote', out, len(ev), 'events')
print('no-offset reference', amb_med, list(amb))
print(agg.pivot_table(index=['family', 'param'], columns='diff', values=['rate_med', 'rate_lo', 'rate_hi', 'dur_s']).round(1).to_string())
