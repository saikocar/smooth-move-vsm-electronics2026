# Virtual Sensor Mounting (Smooth Move): code and data for the Electronics article

Scripts, simulation configuration and per-handover results for
*Virtual Sensor Mounting for Smooth Handover Between GNSS- and LiDAR-Based Localization in Autonomous Buses* (Electronics, under review).

## Contents

| Folder | What it contains |
|---|---|
| `node/` | Source of the VSM node (`localizer_smooth_transition`, ROS 1) used in the tests on the campus and in the simulation. The recovery law is selected at start-up with the private parameter `recovery_mode` (`rate` = fixed rate, default; `jerk` = jerk-limited; `exponential` = first order; `fixed_time`; `smooth`), with `rate_d`, `rate_psi_deg`, `smooth_acc_d`, `smooth_acc_psi_deg`, `jerk_d`, `jerk_psi_deg`, `recovery_tau_s`, `recovery_time_s`. Without parameters it behaves as the fixed-rate node (0.1 m/s, 0.1 deg/s). |
| `sil/` | Software-in-the-loop simulation: container definition, the ROS 1 packages that connect the vehicle simulator to the localization and control nodes of the bus, the launch and run scripts, and the scripts that produced the simulated results and figures. The routes of the test on the campus are in `sil/route/`. |
| `analysis/tokoname/` | Processing of the field data of Tokoname (Supplementary Materials S1–S10 of the article). |
| `analysis/campus/` | Processing of the tests on the campus (8, 28 and 29 November 2026): per-handover metrics, lateral acceleration, Table 6, figures, measured steering angle. |
| `data/` | Per-handover results: `campus_20261108/` (Table 4), `campus_20261128/` and `campus_20261129/` (the two test days of the recovery-law comparison; Table 6 and Figure 14 use both; the lap orders of 28 November with their seeds are in `campus_20261128/`), `sil/` (simulation runs). |

## Second campus test day (29 November 2026)

`data/campus_20261129/` holds the results of the second test day. On the route with a 1-s stop, two randomized blocks covered the three recovery laws (fixed rate, jerk-limited with $j$ = 0.1, first order with $\tau$ = 2 s) with injected offsets of 0 to 40 cm; on the route with a 40-s stop, one block used the first-order law with $\tau$ = 5 s together with the other two laws. The lateral acceleration was measured with the IMU of the GNSS receiver at 100 Hz; the clocks of the on-board computers were synchronized by NTP to about 1 ms.

| File | What it contains |
|---|---|
| `events_20261129.csv` | Per-handover metrics (output of `analysis/campus/campus_events_20261128.py` with `DAY=20261129`) |
| `imu_lateral_events_20261129.csv` | Lateral acceleration and jerk around each handover (output of `analysis/campus/imu_lateral_20261129.py`) |
| `imu_cells_20261129.csv` | The same, grouped by route, law, parameter and offset (output of `analysis/campus/imu_cells_20261129.py`) |
| `cells_20261128_20261129.csv` | Steering-wheel rate per cell, both test days merged (output of `analysis/campus/fig_campus_recovery.py`) |
| `lap_log_20261129.txt` | Lap settings as applied, one line per lap |

`data/campus_20261128/recovery_trajectory_20261128.csv` holds the lateral movement of the bus during recovery at handover B, measured against the LiDAR/NDT pose before correction (output of `analysis/campus/recovery_trajectory.py`; Section 3.6 of the article).

## Reproducing Table 6 and Figure 14 from the published files

The scripts read `../campus_<day>/` and `../../sil/` relative to `analysis/campus/` and write the figure to `../../paper/figs/`. From the repository root:

```bash
mkdir -p work/analysis work/sil work/paper/figs
cp -r analysis/campus work/analysis/
ln -s ../../data/campus_20261128 work/analysis/campus_20261128
ln -s ../../data/campus_20261129 work/analysis/campus_20261129
ln -s ../../data/sil/r2_campus_jerk_events.csv work/sil/
cd work/analysis/campus
python3 table_campus2.py                                              # rows of Table 6
DAYS=20261128,20261129 EXCL_20261129=D01 python3 fig_campus_recovery.py   # Figure 14 -> work/paper/figs/
```

Both days are needed: `table_campus2.py` reads the events of 28 and 29 November and the lateral acceleration of 29 November. `work/` is ignored by git. `table_campus2.py` also prints the lateral-acceleration ranges quoted in Section 3.6. It prints the number of handovers in Table 6 (129) and, separately, those with the additional parameters at 40 cm (j = 0.2, tau = 3 and 4 s), which are not in Table 6.

## What needs the recordings

The per-handover CSVs in `data/` were extracted from the rosbag recordings, which are not included (see below). The following scripts therefore need the recordings and are provided to document the processing: `analysis/campus/campus_events_20261128.py` (per-handover metrics), `imu_lateral_20261129.py` (lateral acceleration), `recovery_trajectory.py` (movement during recovery), `can_steer_20261128.py` and `can_steer_resolution_20261128.py` (measured steering angle), and the scripts in `analysis/tokoname/` (field data of Tokoname). The simulated results in `data/sil/` can be regenerated with the simulation (below), which needs the source of the vehicle software.

## Requirements

Analysis: Python 3 with numpy, pandas, matplotlib and scipy; `rosbags` for the scripts that read recordings; `openpyxl` for the Tokoname workbooks. Simulation: the container in `sil/Containerfile` (ROS 1 Melodic).

## Not included

- The route and recordings of the field trial in Tokoname were made in a project commissioned by Aichi Prefecture; they are available from the corresponding author on reasonable request with the permission of the project. The per-handover time series are provided as Supplementary Materials S1–S10 of the article.
- The rosbag recordings of the tests on the campus are available from the corresponding author on request.

## Running the simulation

The simulation runs the ROS 1 (Melodic) Autoware.AI nodes of the bus in a container (`sil/Containerfile`). The source of the vehicle software is not included; `sil/make_ws.sh` lists the packages it builds. Two versions of the VSM node are used in the simulation (selected by the launch argument `smooth_type`). `sil/patched/localizer_smooth_transition_v2.cpp` is identical to `node/localizer_smooth_transition.cpp`, the version used on the campus; it is used for the comparison of recovery laws and for the simulation of the campus route (`sil/r2_profiles*.sh`, `sil/r2_campus*.sh`, `sil/r2_p3_isolate.sh`). `sil/patched/localizer_smooth_transition.cpp` (the default of `sil.launch`, used by `sil/r2_compare.sh` for direct switching versus VSM at the speeds of Tokoname) is the VSM node in the version used in Tokoname, with one change to the original vehicle source: four local variables of the timer callback that returns the correction (`callbackReturnTimer`) were made `static`, because they were assigned only on the first call and read uninitialized on later calls. `sil/run_one.sh <name> <roslaunch arguments>` runs one case and writes a CSV of the poses, the selected source, the corrections and the steering command at 100 Hz.

## Status

This repository accompanies the revised manuscript. Paths are given by environment variables: `SIL_WORK` (the work directory of the simulation, which holds `sil/`, `vehicle_bin/` and the outputs of the runs), `SRC_ROS1` (the ROS 1 source of the vehicle software, mounted into the container by `sil/run_one.sh`) and `TOKONAME_MAP_DIR` (the vector map of the Tokoname route, used by `analysis/tokoname/tokoname_roadwidth.py` and not distributed). The workbook names read by `analysis/tokoname/load.py` are kept as in the original data delivery.

## License

Code: Apache License 2.0 (`LICENSE`). Data in `data/`: CC BY 4.0. See `NOTICE` for the origin of the VSM node and the message definitions.
