"""Campus tests: how the bus actually moved laterally during recovery, measured against the LiDAR/NDT pose before correction (/ndt_pose_orig).
Rationale: the offset was injected into the GNSS pose only, so the uncorrected LiDAR/NDT pose is affected neither by the injected offset nor by the VSM correction. It is taken as the reference for the position of the bus (it is itself an estimate of one localizer; in laps without an offset it agreed with the GNSS/INS pose to 3.1 cm on average, standard deviation 1.9 cm).
  Before handover B (GNSS -> LiDAR/NDT) the bus follows the offset GNSS pose and runs about -offset from the path in the reference; after the handover it returns to the path as the correction is removed.
Output per handover B: mean lateral deviation from the path in the reference 3 to 1 s before the switch (d0) and 15 to 20 s after it (d1), the movement d1 - d0,
  the times at which 10 % and 90 % of the movement are reached (t10, t90), and the largest lateral speed; a CSV and a table of medians per law and offset.
Usage: python3 recovery_trajectory.py <bag directory of the VSM computer> <events_<day>.csv> <output CSV>"""
import sys, glob, os, math, numpy as np, pandas as pd
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
H = os.path.dirname(os.path.abspath(__file__))
R = pd.read_csv(os.path.join(H, '..', '..', 'sil', 'route', 'sentankei_smooth_move_mgrs_loop26_b120.csv'))
P = R[['x', 'y']].to_numpy()

def lateral(x, y):
    """Signed lateral deviation from the path (polyline), left positive"""
    best = (1e9, 0.0)
    for i in range(len(P) - 1):
        a, b = P[i], P[i + 1]; d = b - a; L2 = d @ d
        if L2 < 1e-9: continue
        u = max(0.0, min(1.0, ((x - a[0]) * d[0] + (y - a[1]) * d[1]) / L2))
        px, py = a[0] + u * d[0], a[1] + u * d[1]; dist = math.hypot(x - px, y - py)
        if dist < best[0]:
            s = d[0] * (y - a[1]) - d[1] * (x - a[0]); best = (dist, math.copysign(dist, s))
    return best[1]

def load(bagdir, t_events):
    ts = get_typestore(Stores.ROS1_NOETIC); out = []
    for f in sorted(glob.glob(os.path.join(bagdir, 'rotary_*.bag'))):
        with Reader(f) as r:
            if r.end_time * 1e-9 < min(t_events) - 10 or r.start_time * 1e-9 > max(t_events) + 25: continue
            cs = [c for c in r.connections if c.topic == '/ndt_pose_orig']
            for c, t, raw in r.messages(connections=cs):
                s = t * 1e-9
                if not any(te - 6 <= s <= te + 22 for te in t_events): continue
                m = ts.deserialize_ros1(raw, c.msgtype); out.append((s, m.pose.position.x, m.pose.position.y))
    return np.array(sorted(out))

def main(bagdir, evcsv, outcsv):
    e = pd.read_csv(evcsv, dtype={'lap': str})
    e = e[(e.to == 'LiDAR/NDT') & e.lap.notna() & (e.lap != '_end')].groupby('lap', sort=False).first().reset_index()
    N = load(bagdir, list(e.t))
    rows = []
    for _, r in e.iterrows():
        m = (N[:, 0] >= r.t - 6) & (N[:, 0] <= r.t + 22)
        if m.sum() < 100: continue
        t = N[m, 0] - r.t; d = np.array([lateral(x, y) for x, y in N[m, 1:]])
        k = np.ones(5) / 5; d = np.convolve(d, k, 'same')
        d0 = d[(t >= -3) & (t <= -1)].mean(); d1 = d[(t >= 15) & (t <= 20)].mean(); D = d1 - d0
        after = t >= 0; f = (d[after] - d0) / D if abs(D) > 0.03 else np.full(after.sum(), np.nan)
        ta = t[after]
        t10 = ta[np.argmax(f >= 0.1)] if np.any(f >= 0.1) else np.nan; t90 = ta[np.argmax(f >= 0.9)] if np.any(f >= 0.9) else np.nan
        v = np.gradient(d, t); vmax = np.abs(v[(t >= 0) & (t <= 15)]).max()
        rows.append(dict(lap=r.lap, law=r.law, param=r.param, offset_cm=r.offset_cm, route=r.route, d0_cm=d0 * 100, d1_cm=d1 * 100,
                         moved_cm=D * 100, t10_s=t10, t90_s=t90, vlat_max_cm_s=vmax * 100, recovery_s=r.recovery_s))
    O = pd.DataFrame(rows); O.to_csv(outcsv, index=False)
    pd.set_option('display.width', 200)
    print(O.groupby(['route', 'law', 'param', 'offset_cm'], dropna=False)[['moved_cm', 't10_s', 't90_s', 'vlat_max_cm_s', 'recovery_s']].median().round(1).to_string())

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3])
