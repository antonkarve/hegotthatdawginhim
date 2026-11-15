# One-off P1 analysis scripts (2026-11-15)

Kept so the findings logged in `docs/mission_nav/HISTORY_MISSION_NAV.md` (2026-11-15 entries) can be reproduced. They are analysis scripts, not maintained code: no tests, minimal argument handling. Run with the ROS environment sourced; the bag path is the first argument unless stated.

| Script | Produced | Usage |
|---|---|---|
| `imu_gaps.py` | IMU / leg-odometry rates and gaps, nearest-IMU pairing | `python3 imu_gaps.py <bag>` |
| `ceiling.py` (+ `fhelp.py`) | IMU tilt verified against the ceiling plane (corr 1.00 / 0.97) | `python3 ceiling.py <bag> out.npy` (run from this folder) |
| `floor3.py` | floor-height histogram by bag phase (floor height still UNVERIFIED) | `python3 floor3.py <bag>` |
| `walk.py` | distance and turning per 10 s window | `python3 walk.py <bag>` |
| `sideview.py` | side views of raw and base_link lidar points | `python3 sideview.py <bag> out.png 5,60,200` |
| `replay.sh` | recorded replay of bridge + slice + SLAM (tilt on/off) | `OUT_DIR=/tmp/r ./replay.sh tilt_on true 81` |
| `drift.py` | SLAM correction to leg odometry, tilt A/B maps | `python3 drift.py <out dir> <replay1> <replay2>` |
| `near.py`, `nearmap.py` | where close scan returns fall around the robot | `python3 nearmap.py out.png <replay1> <replay2>` |
| `odom_order.py` | odometry stamp ordering in recorded replays | `python3 odom_order.py <replay1> [<replay2>]` |

`LITE3_LAB_WALK_BAG` (default `~/bags/lite3_20261111_113315`) and `WS` (default `~/lite3_ws`) set the paths in `replay.sh`.
