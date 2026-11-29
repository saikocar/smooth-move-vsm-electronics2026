"""Figure of the article: maximum rate of the steering command (as steering-wheel angle) in the 1 s right after the handover compared with ordinary 1 s windows without a handover (empirical distributions).
Computed as in handover_steer_rate.py (0.1 s differences, window [t_c-0.05, t_c+1.0]; ordinary windows start every 0.5 s, excluding windows that start within 2 s of a handover).
Output: ../paper/figs/steer_rate_dist.pdf and the numbers quoted in the text (stdout)."""
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from load import load_all

GEAR = 20.0
plt.rcParams.update({'font.family': 'serif', 'font.serif': ['Times New Roman', 'Nimbus Roman', 'DejaVu Serif'],
    'font.size': 8, 'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
    'axes.linewidth': 0.6, 'lines.linewidth': 1.0, 'axes.grid': True, 'grid.alpha': 0.3, 'grid.linewidth': 0.4,
    'savefig.dpi': 300, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.02, 'mathtext.fontset': 'stix'})
CS = '#1baf7a'; CK = '#8a8984'


def rate(x, s, k=10):
    r = np.full(len(x), np.nan); r[k:] = (x[k:] - x[:-k]) / (s[k:] - s[:-k]); return r


def windows():
    D = load_all(); E = pd.read_csv('event_metrics.csv')
    H, B = [], []
    for i, d in D.items():
        s = d.s.values; c = abs(rate(d.steer_cmd.values.astype(float) * GEAR, s))
        tcs = [r.t_trig + r.lag for _, r in E[E.seg == i].iterrows()]
        for tc in tcs:
            w = (s >= tc - 0.05) & (s <= tc + 1.0); H.append(np.nanmax(c[w]))
        for t0 in np.arange(s[0] + 0.2, s[-1] - 1.1, 0.5):
            if min(abs(t0 + 0.05 - tc) for tc in tcs) < 2: continue
            w = (s >= t0) & (s <= t0 + 1.05); B.append(np.nanmax(c[w]))
    return np.array(H), np.array(B)


if __name__ == '__main__':
    H, B = windows()
    print('handover n=%d median %.0f max %.0f' % (len(H), np.median(H), H.max()))
    print('ordinary n=%d median %.0f p90 %.0f max %.0f' % (len(B), np.median(B), np.percentile(B, 90), B.max()))
    fig, ax = plt.subplots(figsize=(3.5, 2.0))
    for x, col, lab, mk in ((B, CK, f'Ordinary driving ({len(B)} windows)', None),
                            (H, CS, f'After handover ({len(H)} handovers)', 'o')):
        xs = np.sort(x); ys = np.arange(1, len(xs) + 1) / len(xs)
        ax.step(xs, ys, where='post', color=col, lw=1.3, label=lab)
        if mk: ax.plot(xs, ys, mk, ms=2.5, color=col)
    ax.set_xlabel('Maximum steering-wheel rate in a 1-s window [deg/s]')
    ax.set_ylabel('Cumulative fraction')
    ax.set_xlim(0, 170); ax.set_ylim(0, 1.02)
    ax.legend(frameon=False, loc='lower right')
    fig.savefig('../paper/figs/steer_rate_dist.pdf'); plt.close(fig)
    print('wrote ../paper/figs/steer_rate_dist.pdf')
