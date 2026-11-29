"""From the rosbags of the roundabout tests on the university campus (2026-11-28, comparison of recovery laws), computes per-handover metrics and the time series around each handover.
Computed as in campus_events.py (2026-11-07/08, Table 4): the difference from the two poses 0.3 s before the handover; the steering-wheel rate as the maximum of the
0.1 s difference of the steering command (tyre angle x 20) from 0.05 s before to 1 s after the handover. In addition: minimum vehicle speed from 5 s before to 2 s after the handover, and the time until the correction has fully recovered.
Input: the bag directory written by record_smooth_move_rotary.sh, and the log of lap settings lap_log.txt (written by lap_next.sh)
Output (in ../campus_20261128/ relative to this file):
  events_20261128.csv   per-handover metrics with lap, recovery law, offset and route (normal / 40 s stop)
  segments_20261128/    (only with SEG=1) time series per handover (10 s before to 40 s after: poses, selected source, corrections, steering command, speed, automatic steering); not included in this repository
Usage: [DAY=20261129] <venv>/bin/python campus_events_20261128.py BAGDIR LAP_LOG (DAY defaults to 20261128; output ../campus_<DAY>/events_<DAY>.csv)
Route: route=stop40 at the end of a lap_log line (written by lap_next.sh from 2026-11-29); otherwise from the lap name (2026-11-28: E3, P1-P7, O1, O2; 2026-11-29: laps starting with S)"""
import sys, os, glob, math, re, datetime as dt
import numpy as np, pandas as pd
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
POSE = ['/ndt_pose', '/RTK_gnss_pose', '/current_pose']
COR = ['/smooth_transition_correct_ndt', '/smooth_transition_correct_gnss']
TOP = POSE + COR + ['/localizer_select', '/localizer_select_num', '/ctrl_cmd', '/microbus/can_receive501', '/current_velocity', '/closest_waypoint']
PRE = 0.3
DAY = os.environ.get('DAY', '20261128')
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', f'campus_{DAY}')
STOP40 = {'20261128': ('E3', 'P1', 'P2', 'P3', 'P4', 'P5', 'P6', 'P7', 'O1', 'O2')}
def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

def load(d):
    ts = get_typestore(Stores.ROS1_NOETIC); R = {t: [] for t in TOP}
    for f in sorted(glob.glob(os.path.join(d, 'rotary_*.bag'))):
        with Reader(f) as r:
            add = {}
            for c in r.connections:
                if c.msgtype not in ts.types:
                    add.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef, 'data') else c.msgdef, c.msgtype))
            if add: ts.register(add)
            cs = [c for c in r.connections if c.topic in TOP]
            for c, t, raw in r.messages(connections=cs):
                m = ts.deserialize_ros1(raw, c.msgtype); tt = t * 1e-9; tp = c.topic
                if tp in POSE: R[tp].append((tt, m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation)))
                elif tp in COR: R[tp].append((tt, m.distance_correct, m.angle_correct_deg))
                elif tp in ('/localizer_select', '/localizer_select_num', '/closest_waypoint'): R[tp].append((tt, m.data))
                elif tp == '/ctrl_cmd': R[tp].append((tt, math.degrees(m.cmd.steering_angle) * 20))
                elif tp == '/microbus/can_receive501': R[tp].append((tt, int(m.steer_auto)))
                elif tp == '/current_velocity': R[tp].append((tt, m.twist.linear.x))
    return {k: np.array(sorted(v)) if v else np.zeros((0, 2)) for k, v in R.items()}

def at(a, t):
    i = np.searchsorted(a[:, 0], t) - 1; return a[max(i, 0)]

def laps(path, day):
    """lap_log.txt -> (start time, lap, recovery law, value, offset m). Laps 1 and 2 were set by hand and are added here."""
    base = dt.datetime.strptime(day, '%Y%m%d')
    L = [('10:34:06', '1', 'rate', '', 0.0, ''), ('10:52:30', '2', 'rate', '', -0.40, '')] if day == '20261128' else []
    for l in open(path):
        p = l.split()
        if len(p) < 5 or p[2] != 'lap': continue
        if p[0] != f'{day[:4]}-{day[4:6]}-{day[6:]}': continue   # 2026-11-29: the lap log also keeps the lines of earlier days (laps of another day with the same time of day had been mixed in)
        rt = next((x[6:] for x in p if x.startswith('route=')), '')
        if p[4] == 'redo': L.append((p[1], p[3], p[5], p[6], float(p[7]), rt)); continue
        if p[4] == 'rate': L.append((p[1], p[3], 'rate', '', float(p[5]), rt))
        elif p[4] in ('jerk', 'exp'): L.append((p[1], p[3], p[4], p[5], float(p[6]), rt))
        else: L.append((p[1], '_end', 'end', '', 0.0, rt))
    df = pd.DataFrame(L, columns=['hms', 'lap', 'law', 'param', 'offset_m', 'route'])
    df['route'] = [r if r else ('stop40' if (str(l)[:2] in STOP40.get(day, ()) or (day != '20261128' and str(l).startswith('S'))) else 'normal') for l, r in zip(df.lap, df.route)]
    df['t'] = [base.replace(hour=int(h[:2]), minute=int(h[3:5]), second=int(h[6:8])).timestamp() for h in df.hms]
    return df.sort_values('t').drop_duplicates('lap', keep='last').sort_values('t').reset_index(drop=True)

def main(bagdir, lapl):
    R = load(bagdir); L = laps(lapl, DAY)
    cmd = R['/ctrl_cmd']; s = cmd[:, 0]; c = cmd[:, 1]
    k = np.searchsorted(s, s - 0.1); ok = k < np.arange(len(s)); rate = np.full(len(s), np.nan)
    rate[ok] = np.abs((c[ok] - c[k[ok]]) / (s[ok] - s[k[ok]]))
    sel = R['/localizer_select_num']; sel = sel[np.isin(sel[:, 1], [0, 1])]
    sw = [(sel[i, 0], int(sel[i, 1])) for i in range(1, len(sel)) if sel[i, 1] != sel[i - 1, 1]]
    cp = R['/current_pose']; v = R['/current_velocity']
    seg = os.path.join(OUT, f'segments_{DAY}')
    if os.environ.get('SEG') == '1': os.makedirs(seg, exist_ok=True)
    rows = []
    for t0, to in sw:
        g = at(R['/RTK_gnss_pose'], t0 - PRE); n = at(R['/ndt_pose'], t0 - PRE)
        yr = g[3]; dx = n[1] - g[1]; dy = n[2] - g[2]
        dd = -math.sin(yr) * dx + math.cos(yr) * dy
        dpsi = math.degrees((n[3] - g[3] + math.pi) % (2 * math.pi) - math.pi)
        w = (cp[:, 0] >= t0 - 0.1) & (cp[:, 0] <= t0 + 0.3); P = cp[w]
        steps = [abs(-math.sin(P[i - 1, 3]) * (P[i, 1] - P[i - 1, 1]) + math.cos(P[i - 1, 3]) * (P[i, 2] - P[i - 1, 2])) for i in range(1, len(P))]
        ww = (s >= t0 - 0.05) & (s <= t0 + 1.0)
        vw = v[(v[:, 0] >= t0 - 5) & (v[:, 0] <= t0 + 2)]
        # end of recovery: first time after the handover at which the correction of the incoming source stops changing
        cr = R['/smooth_transition_correct_gnss' if to == 1 else '/smooth_transition_correct_ndt']
        cr = cr[(cr[:, 0] >= t0) & (cr[:, 0] <= t0 + 60)]
        rec = np.nan
        if len(cr) > 2:
            ch = np.where(np.any(np.abs(np.diff(cr[:, 1:], axis=0)) > 1e-6, axis=1))[0]
            if len(ch): rec = cr[ch[-1] + 1, 0] - t0
        lp = L[L.t <= t0].iloc[-1] if (L.t <= t0).any() else None
        name = dt.datetime.fromtimestamp(t0).strftime('%H%M%S')
        # extract the time series (only with SEG=1; not produced by default because it needs the full recordings)
        segd = {}
        if os.environ.get('SEG') != '1': TOPS = []
        else: TOPS = TOP
        for tp in TOPS:
            a = R[tp]
            if not len(a): continue
            a = a[(a[:, 0] >= t0 - 10) & (a[:, 0] <= t0 + 40)]
            cols = {'/ctrl_cmd': ['steer_wheel_cmd_deg'], '/current_velocity': ['v_mps'], '/microbus/can_receive501': ['steer_auto']}.get(tp)
            if tp in POSE: cols = ['x', 'y', 'yaw']
            elif tp in COR: cols = ['distance_correct', 'angle_correct_deg']
            elif cols is None: cols = ['data']
            d = pd.DataFrame(a[:, 1:], columns=cols); d.insert(0, 't_rel', a[:, 0] - t0); d.insert(0, 'topic', tp)
            segd[tp] = d
        if segd: pd.concat(segd.values(), ignore_index=True).to_csv(os.path.join(seg, f'{name}_{"to_GNSS" if to == 1 else "to_NDT"}.csv.gz'), index=False, float_format='%.6g')
        rows.append(dict(time=dt.datetime.fromtimestamp(t0).strftime('%H:%M:%S'), t=t0, to='GNSS' if to == 1 else 'LiDAR/NDT',
                         lap=None if lp is None else lp.lap, law=None if lp is None else lp.law, param=None if lp is None else lp.param,
                         offset_cm=None if lp is None else round(-lp.offset_m * 100),
                         route=None if lp is None else lp.route,
                         dd_cm=round(dd * 100, 1), dpsi_deg=round(dpsi, 2), step_cm=round(max(steps) * 100, 1) if steps else np.nan,
                         rate_max=round(float(np.nanmax(rate[ww])), 1) if ww.any() else np.nan,
                         vmin=round(float(vw[:, 1].min()), 2) if len(vw) else np.nan, recovery_s=round(rec, 1) if rec == rec else np.nan))
    E = pd.DataFrame(rows); os.makedirs(OUT, exist_ok=True); E.to_csv(os.path.join(OUT, f'events_{DAY}.csv'), index=False)
    pd.set_option('display.width', 220); print(E.drop(columns='t').to_string(index=False))

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
