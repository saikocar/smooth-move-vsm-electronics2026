"""Campus tests of 2026-11-29: groups the measured lateral acceleration and lateral jerk per handover (output of imu_lateral_20261129.py) into the same cells as Table 6 (route, recovery law, parameter, offset).
Input: output CSV of imu_lateral_20261129.py (default ../campus_20261129/imu_lateral_events_20261129.csv) and the per-handover metrics of the same day ../campus_20261129/events_20261129.csv
Excluded laps: as in fig_campus_recovery.py (laps whose minimum speed around the handover is below VMIN = 1.5 m/s, and the laps listed in EXCL_20261129). If a lap has several handovers in the same direction, only the first is used.
Which axis is lateral depends on the mounting, so both ay and ax are given, together with omega_z x v, which does not depend on the axis orientation (and the baseline values *_base).
Output: ../campus_20261129/imu_cells_20261129.csv and a table on screen (handover point A = to GNSS, B = to LiDAR/NDT)
Usage: python3 imu_cells_20261129.py [IMU_CSV]"""
import os, sys, pandas as pd
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(HERE, '..', 'campus_20261129')
VMIN = float(os.environ.get('VMIN', '1.5'))
imu = pd.read_csv(sys.argv[1] if len(sys.argv) > 1 else os.path.join(D, 'imu_lateral_events_20261129.csv'), dtype={'lap': str})
ev = pd.read_csv(os.path.join(D, 'events_20261129.csv'), dtype={'lap': str})
ex = set(filter(None, os.environ.get('EXCL_20261129', '').split(',')))
first_b = ev[(ev.to == 'LiDAR/NDT') & ev.lap.notna()].groupby('lap').first()
ex |= set(first_b.index[first_b.vmin < VMIN])
print('excluded laps:', sorted(ex))
g = imu[imu.lap.notna() & (imu.lap != '_end') & ~imu.lap.isin(ex)].groupby(['lap', 'to'], sort=False).first().reset_index()
g['point'] = g.to.map({'GNSS': 'A', 'LiDAR/NDT': 'B'}); g['par'] = g.param.fillna(0).astype(float)
cols = [c for c in ('ay_max', 'jy_max', 'ax_max', 'jx_max', 'wv_max', 'ay_base', 'ax_base', 'wv_base') if c in g]
C = g.groupby(['point', 'route', 'law', 'par', 'offset_cm'])[cols].median()
C.insert(0, 'n', g.groupby(['point', 'route', 'law', 'par', 'offset_cm']).size())
C = C.reset_index(); C.to_csv(os.path.join(D, 'imu_cells_20261129.csv'), index=False)
pd.set_option('display.width', 220); print(C.round(3).to_string(index=False))
