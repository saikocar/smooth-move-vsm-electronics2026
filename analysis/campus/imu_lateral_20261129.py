"""Campus tests of 2026-11-29: measured lateral acceleration and lateral jerk around each handover, from the ISA-100C IMU recorded on the computer running the GNSS-based localization (ROS 2).
Input: ROS 2 bag directory of the computer running the GNSS-based localization (output of the IMU recording script), per-handover metrics events_*.csv (output of campus_events_20261128.py; time t is on the clock of the vehicle computer running VSM),
      clock offset between the two computers: give OFFSET_S (VSM computer - GNSS computer, s), or give VSM_BAGDIR (bag directory of the vehicle computer running VSM) to measure it automatically (default).
      Automatic: /localization/kinematic_state on the computer running the GNSS-based localization (its own clock) and /RTK_gnss_pose as received and recorded by the vehicle computer running VSM (same signal, clock of that computer):
      their yaw rates are aligned by cross-correlation (FFT) every 10 min and the offset is interpolated (for use when the clocks of the two computers are not synchronized).
      If the offset is large, set OFFSET_COARSE to the difference of the date outputs from check_imu.sh (searches +/- 60 s)
Output: for each handover, from 0.5 s before to 2.5 s after: maximum lateral acceleration |a_y|, maximum lateral jerk |da_y/dt| (after a 2 Hz low-pass filter),
      and for comparison omega_z x v (yaw rate x speed; robust to a mistaken axis orientation). The same values from 5 s to 1 s before the handover (baseline) are also given.
Usage: <venv>/bin/python imu_lateral_20261129.py GNSS_BAGDIR EVENTS_CSV [OUT_CSV]"""
import sys, os, glob, math, numpy as np, pandas as pd
from rosbags.highlevel import AnyReader
from pathlib import Path
OFF = os.environ.get('OFFSET_S')
FC = float(os.environ.get('FC_HZ', '2.0'))

def lowpass(t, x, fc):
    """First-order low-pass filter (applied forward and backward to remove the phase lag)"""
    if len(x) < 3: return x
    dt = np.median(np.diff(t)); a = dt / (dt + 1 / (2 * np.pi * fc))
    y = np.empty_like(x); y[0] = x[0]
    for i in range(1, len(x)): y[i] = y[i - 1] + a * (x[i] - y[i - 1])
    z = np.empty_like(y); z[-1] = y[-1]
    for i in range(len(y) - 2, -1, -1): z[i] = z[i + 1] + a * (y[i] - z[i + 1])
    return z

def yawrate(t, yaw):
    y = np.unwrap(yaw); tt = np.arange(t[0], t[-1], 0.01); yy = np.interp(tt, t, y)
    return tt, lowpass(tt, np.gradient(yy, tt), 2.0)

def vsm_yaw(vsm_dir):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    ts = get_typestore(Stores.ROS1_NOETIC); out = []
    for f in sorted(glob.glob(os.path.join(vsm_dir, 'rotary_*.bag'))):
        with Reader(f) as r:
            add = {}
            for c in r.connections:
                if c.msgtype not in ts.types: add.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef, 'data') else c.msgdef, c.msgtype))
            if add: ts.register(add)
            cs = [c for c in r.connections if c.topic == '/RTK_gnss_pose']
            for c, t, raw in r.messages(connections=cs):
                q = ts.deserialize_ros1(raw, c.msgtype).pose.orientation
                out.append((t * 1e-9, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    return np.array(sorted(out))

def clock_offset(K, N, win=600.0, maxlag=60.0):
    """Every 10 min, aligns the yaw rate of the GNSS computer with that of the VSM computer by cross-correlation (FFT) and returns the offset (VSM computer - GNSS computer): [(GNSS-computer time, offset, correlation)].
    Search range: OFFSET_COARSE (rough offset measured with date, default 0) ± maxlag s."""
    c0 = float(os.environ.get('OFFSET_COARSE', '0'))
    ta, wa = yawrate(K[:, 0], K[:, 2]); tn, wn = yawrate(N[:, 0], N[:, 1])
    est = []; t0 = ta[0]; dt = 0.01
    while t0 < ta[-1]:
        m = (ta >= t0) & (ta < t0 + win)
        if m.sum() > 1000 and np.std(wa[m]) > 1e-3:
            g = np.arange(t0 + c0 - maxlag, t0 + win + c0 + maxlag, dt)       # time grid on the VSM-computer clock
            y = np.interp(g, tn, wn, left=0, right=0)
            x = np.interp(g - c0, ta, wa, left=0, right=0) * ((g - c0 >= t0) & (g - c0 < t0 + win))
            x = x - x[x != 0].mean() if (x != 0).any() else x; y = y - y.mean()
            n = 1 << int(np.ceil(np.log2(2 * len(g))))
            cc = np.fft.irfft(np.fft.rfft(y, n) * np.conj(np.fft.rfft(x, n)), n)
            lags = np.concatenate([np.arange(0, n // 2), np.arange(-n // 2, 0)]) * dt
            k = np.abs(lags) <= maxlag; i = np.argmax(np.where(k, cc, -np.inf)); L = c0 + lags[i]
            yy = np.interp(ta[m] + L, tn, wn, left=np.nan, right=np.nan); ok = ~np.isnan(yy)
            r = np.corrcoef(wa[m][ok], yy[ok])[0, 1] if ok.sum() > 500 else 0
            if r > 0.8: est.append((t0 + win / 2, L, r))
        t0 += win
    return np.array(est)

def load(bagdir):
    paths = [Path(p) for p in sorted(glob.glob(os.path.join(bagdir, '*'))) if os.path.isdir(p) or p.endswith(('.db3', '.mcap'))]
    paths = [p for p in paths if os.path.isdir(p)] or [Path(bagdir)]
    I = []; K = []
    for p in paths:
        from rosbags.typesys import Stores, get_typestore
        with AnyReader([p], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:   # the bags of this computer do not contain the message definitions
            imu = [c for c in r.connections if c.msgtype == 'sensor_msgs/msg/Imu' and c.topic.endswith('novatel_oem7/imu/data')]
            kin = [c for c in r.connections if c.topic == '/localization/kinematic_state']
            for c, t, raw in r.messages(connections=imu + kin):
                m = r.deserialize(raw, c.msgtype); s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                if c in imu:
                    I.append((s, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.z))
                else:
                    q = m.pose.pose.orientation
                    K.append((s, m.twist.twist.linear.x, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    return np.array(sorted(I)), np.array(sorted(K))

def main(bagdir, evcsv, out):
    I, K = load(bagdir)
    print('imu', len(I), 'kin', len(K))
    if OFF is not None:
        off = lambda x: np.full(len(x), float(OFF))
    else:
        E = clock_offset(K, vsm_yaw(os.environ['VSM_BAGDIR']))
        print('clock offset (VSM computer - GNSS computer, every 10 min):'); print(np.round(E, 3))
        off = lambda x: np.interp(x, E[:, 0], E[:, 1])
    t = I[:, 0] + off(I[:, 0])
    ay = {ax: lowpass(t, I[:, k], FC) for ax, k in (('x', 1), ('y', 2))}
    v = np.interp(t, K[:, 0] + off(K[:, 0]), K[:, 1]) if len(K) else np.full(len(t), np.nan)
    wv = lowpass(t, I[:, 4] * v, FC)
    ev = pd.read_csv(evcsv); rows = []
    for _, e in ev.iterrows():
        w = (t >= e.t - 0.5) & (t <= e.t + 2.5); b = (t >= e.t - 5) & (t <= e.t - 1)
        if w.sum() < 10: continue
        r = dict(time=e.time, lap=e.lap, to=e.to, law=e.law, param=e.param, offset_cm=e.offset_cm, route=e.route)
        for ax, a in ay.items():
            j = np.gradient(a, t)
            r[f'a{ax}_max'] = np.abs(a[w]).max(); r[f'j{ax}_max'] = np.abs(j[w]).max()
            r[f'a{ax}_base'] = np.abs(a[b]).max() if b.any() else np.nan
        r['wv_max'] = np.nanmax(np.abs(wv[w])); r['wv_base'] = np.nanmax(np.abs(wv[b])) if b.any() else np.nan
        rows.append(r)
    R = pd.DataFrame(rows); R.to_csv(out, index=False)
    pd.set_option('display.width', 200); print(R.round(3).to_string(index=False))

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else 'imu_lateral_events.csv')
