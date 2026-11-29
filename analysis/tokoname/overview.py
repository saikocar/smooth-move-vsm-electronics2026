"""Overview of the 10 segments: lateral offset (GNSS/NDT), difference, steering command, measured steering angle."""
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from load import *
C = dict(g='#2a78d6', n='#eb6834', d='#52514e', cmd='#1baf7a', act='#4a3aa7')
D = load_all()
fig, ax = plt.subplots(4, 10, figsize=(30, 11), sharex='col')
for k, (i, d) in enumerate(D.items()):
    a = ax[:, k]
    a[0].plot(d.s, d.d_gnss, C['g'], lw=1, label='GNSS'); a[0].plot(d.s, d.d_ndt, C['n'], lw=1, label='NDT')
    a[1].plot(d.s, d['diff'], C['d'], lw=1)
    a[2].plot(d.s, d.steer_cmd, C['cmd'], lw=1)
    a[3].plot(d.s, d.steer_act, C['act'], lw=1)
    a[0].set_title(f'#{i} {d.clock.iloc[0].strftime("%H:%M")} wp{d.wp.iloc[0]}', fontsize=9)
    for x in a: x.grid(alpha=.3, lw=.5)
    a[1].axhline(0, color='k', lw=.5)
ax[0,0].set_ylabel('lateral dev [m]'); ax[1,0].set_ylabel('NDT−GNSS [m]')
ax[2,0].set_ylabel('steer cmd [deg]'); ax[3,0].set_ylabel('steer act [deg]')
ax[0,0].legend(fontsize=8)
for x in ax[3]: x.set_xlabel('t [s]')
fig.tight_layout(); fig.savefig('../figs/overview_10seg.png', dpi=80)
