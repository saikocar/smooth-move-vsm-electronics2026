"""Vehicle tests on the campus, 2026-11-28: figure of the steering-wheel rate for each recovery law (figure of the article, second review round).
Input: ../campus_20261128/events_20261128.csv (output of campus_events_20261128.py), ../../sil/r2_campus_jerk_events.csv (simulation of the campus lap)
Output: ../../paper/figs/campus_recovery.pdf (.png) and the values per cell ../campus_20261128/cells_20261128.csv
  (a) handover inside the roundabout circle (GNSS->LiDAR/NDT): maximum steering-wheel rate in the 1 s after the handover vs. injected lateral offset. Vehicle (filled, median and min-max) and simulation (open, dotted)
  (b) at an offset of 40 cm: steering-wheel rate vs. time until the correction has fully recovered. Normal route (filled) and route with a 40 s stop (open)
Excluded laps are listed in EXCL. If a lap has several handovers inside the circle, only the first is used.
Adding days: DAYS=20261128,20261129 (default: 20261128 only). Lap names are prefixed with the date before merging. For days after 2026-11-28, laps whose minimum speed around the handover is below VMIN (default 1.5 m/s) and
  the laps listed in EXCL_<date> (e.g. EXCL_20261129=D07,S03) are excluded and printed. Output: cells_<dates joined by _>.csv. The figure is drawn from the merged values."""
import os
import numpy as np, pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, '..', 'campus_20261128')
DAYS = os.environ.get('DAYS', '20261128').split(',')
VMIN = float(os.environ.get('VMIN', '1.5'))
EXCL = {'20261128': {'18', '19', 'R1', 'P7'}}
G = []
for day in DAYS:
    e = pd.read_csv(os.path.join(HERE, '..', f'campus_{day}', f'events_{day}.csv'), dtype={'lap': str})
    g = e[(e.to == 'LiDAR/NDT') & e.lap.notna() & (e.lap != '_end')].groupby('lap', sort=False).first().reset_index()
    ex = set(EXCL.get(day, set())) | set(filter(None, os.environ.get(f'EXCL_{day}', '').split(',')))
    if day != '20261128': ex |= set(g.lap[g.vmin < VMIN])
    print(day, 'excluded laps:', sorted(ex & set(g.lap)), g[g.lap.isin(ex)][['lap', 'vmin', 'law', 'param', 'offset_cm']].to_string(index=False))
    g = g[~g.lap.isin(ex)].copy(); g['day'] = day; g['lap'] = day[4:] + '_' + g.lap; G.append(g)
g = pd.concat(G, ignore_index=True)
g['par'] = g.param.fillna(0).astype(float)
cells = (g.groupby(['route', 'law', 'par', 'offset_cm'])
         .agg(n=('rate_max', 'size'), med=('rate_max', 'median'), lo=('rate_max', 'min'), hi=('rate_max', 'max'),
              rec_s=('recovery_s', 'median'), dd_cm=('dd_cm', 'median'), dpsi_deg=('dpsi_deg', 'median'), vmin=('vmin', 'min'))
         .reset_index())
cells.to_csv(os.path.join(HERE, '..', f'campus_{DAYS[-1]}', f'cells_{"_".join(DAYS)}.csv'), index=False)

s = pd.read_csv(os.path.join(HERE, '..', '..', 'sil', 'r2_campus_jerk_events.csv'))
s = s[(s.kind == 'G->N') & (~s.bad_start)]
sil = s.groupby(['meth', 'dd']).rate.median().reset_index()

LAW = [('rate', 0.0, 'vsm', 'Fixed rate (0.1 m/s)', '#2a78d6', 'o'),
       ('jerk', 0.1, 'jerk0.1', 'Jerk-limited, $j$ = 0.1', '#eb6834', 's'),
       ('exp', 2.0, 'exp2', r'First order, $\tau$ = 2 s', '#1baf7a', '^')]
plt.rcParams.update({'font.size': 8, 'axes.spines.top': False, 'axes.spines.right': False})
fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.2, 2.9))
amb = cells[(cells.route == 'normal') & (cells.offset_cm == 0)]
lo0, hi0 = amb.med.min(), amb.med.max()   # 2026-11-29: range of the medians (so that a single outlying lap does not widen the band)
a1.axhspan(lo0, hi0, color='#e8e8e4', zorder=0)
a1.text(34, lo0 + 0.4, 'no offset (medians)', ha='center', va='bottom', fontsize=7, color='#5c5c58')
for law, par, sm, name, col, mk in LAW:
    c = cells[(cells.route == 'normal') & (cells.law == law) & (cells.par == par)].sort_values('offset_cm')
    a1.vlines(c.offset_cm, c.lo, c.hi, color=col, lw=0.9, alpha=0.6)
    a1.plot(c.offset_cm, c.med, '-', color=col, lw=1.5, marker=mk, ms=4.5, mec='white', mew=0.8, label=name + ' (bus)')
    q = sil[sil.meth == sm].sort_values('dd')
    if len(q):
        a1.plot(q.dd * 100, q.rate, ':', color=col, lw=1.0, marker=mk, ms=4, mfc='white', mec=col, mew=0.9, label=name + ' (simulation)')
a1.set_xlabel('Injected lateral offset [cm]'); a1.set_ylabel('Peak steering-wheel rate [°/s]')
a1.set_xlim(-2, 42); a1.set_ylim(0, 80); a1.set_xticks([0, 10, 20, 30, 40])
a1.grid(color='#e5e5e2', lw=0.6); a1.set_axisbelow(True)
a1.set_title('(a) Handover B, bus and simulation', fontsize=8.5)
a1.legend(frameon=False, fontsize=6.2, loc='upper left', ncol=1)

FAM = [('rate', 'Fixed rate', '#2a78d6', 'o', lambda p: '0.1 m/s'),
       ('jerk', 'Jerk-limited', '#eb6834', 's', lambda p: f'$j$={p:g}'),
       ('exp', 'First order', '#1baf7a', '^', lambda p: rf'$\tau$={p:g} s')]
for route, fill in (('normal', True), ('stop40', False)):
    for law, name, col, mk, lab in FAM:
        c = cells[(cells.route == route) & (cells.law == law) & (cells.offset_cm == 40)].dropna(subset=['rec_s']).sort_values('rec_s')
        if c.empty:
            continue
        a2.vlines(c.rec_s, c.lo, c.hi, color=col, lw=0.9, alpha=0.6)
        a2.plot(c.rec_s, c.med, '-' if fill else '--', color=col, lw=1.2, marker=mk, ms=4.5,
                mfc=col if fill else 'white', mec='white' if fill else col, mew=0.8,
                label=f'{name}' + ('' if fill else ', with 40-s stop'))
        for _, r in c.iterrows():
            a2.annotate(lab(r.par), (r.rec_s, r.med), xytext=(4, 2) if fill else (4, -8), textcoords='offset points', fontsize=6, color='#3c3c38')
a2.set_xlabel('Recovery time [s]'); a2.set_xlim(0, 37); a2.set_ylim(0, 95); a2.set_yticks(range(0, 81, 10))
a2.grid(color='#e5e5e2', lw=0.6); a2.set_axisbelow(True)
a2.set_title('(b) Handover B, 40 cm, bus', fontsize=8.5)
a2.legend(frameon=False, fontsize=6.2, loc='upper right', bbox_to_anchor=(1.0, 1.0), ncol=2, columnspacing=0.8, handlelength=1.6)
fig.tight_layout()
out = os.path.join(HERE, '..', '..', 'paper', 'figs', 'campus_recovery.pdf')
fig.savefig(out); fig.savefig(out.replace('.pdf', '.png'), dpi=200)
pd.set_option('display.width', 200)
print(cells.round(1).to_string(index=False))
print(sil.round(1).to_string(index=False))
