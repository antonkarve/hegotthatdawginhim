# P1 H2 (day 1): `lite3_launcher` checks; measurements void

- **Test:** P1 H2, Part A (start `lite3_launcher` and check it) and Part B up to B5 (procedure: `../../plans/PLAN_P1_PERCEPTION.md`, "H2").
- **Date and run by:** 2026-11-18, Anton, on the NUC over SSH.
- **Commit (NUC):** `23d8e53` (`nuc/commit.txt`).
- **Stack:** `lite3_launcher` from `/home/user/ros2_ws/install/lite3_launcher`, `ros2 launch lite3_launcher lite3.launch.py slam:=True`. Robot in `lite3_manual`.
- **Result:** Part A **passed**. Part B is **void**: the right side camera did not publish (`nuc/rates_t2.txt`: `/perception/detections/right` n=0). Earlier, its driver had logged `Failed opening device /dev/camera2: Permission denied (13)`. A reboot fixed it. Part B was repeated in full on 2026-11-19 (`../2026-11-19_P1_H2/`), which holds the H2 result.

## Part A results

| Check | Result |
|---|---|
| A1 drivers | `/livox/lidar` 10.00 Hz, `/livox/imu` 189.7 Hz, `/camera/color/image_raw/compressed` 29.96 Hz. `base_link -> livox_frame` = [0.187, 0, 0.125] m, pitch 15.0 deg |
| A2 launch log | `Got base_link -> livox_frame; relaying /fastlio/odometry -> /odom`; `Managed nodes are active` for SLAM and Nav2; no `process has died`, `ERROR` or `FATAL` |
| A3 nodes | All 19 expected nodes present; `fastlio_mapping` running; all 8 lifecycle nodes `active [3]` |
| A4 health topics | `/fastlio/odometry`, `/odom`, `/scan` 10.00 Hz (max gap 104 ms); `/local_costmap/costmap` 1.67 Hz; `/global_costmap/costmap` 0.65 Hz; `/map` 0.50 Hz while standing. `map -> base_link` resolves |
| A5 velocity commands | `/cmd_vel`, `/nav_cmd_vel`, `/joy_cmd_vel`: no messages in 10 s |

Findings:

- `/tf` is published with the robot in `lite3_manual`: `lite3_launcher` publishes it, not the robot mode.
- Both costmaps publish below their configured `publish_frequency` (2 and 1 Hz), with perception off. This belongs to the stack, not perception.
- Live rates differ from the 2026-11-11 bag: the front camera runs at 30 Hz (bag: 23.5 Hz), and `/livox/imu` at 190 Hz (bag: about 26 Hz).

## Files

`nuc/` (written to `~/perception_logs/2026-11-18_P1_H2` on the NUC):

| File | Content |
|---|---|
| `commit.txt` | Commit under test |
| `check_drivers.txt`, `check_livox_mount.txt` | A1 |
| `lite3_launcher.log`, `lite3_launcher_prefix.txt`, `check_launcher_log.txt` | A2 |
| `nodes.txt`, `check_nodes.txt`, `check_lifecycle.txt` | A3 |
| `check_stack_rates.txt`, `check_tf_map_base.txt` | A4 |
| `check_cmd_vel.txt` | A5 |
| `perception_*.yaml` | B1 variants |
| `nav_base_still.txt`, `cpu_stack_base_still.txt`, `top_processes.txt`, `nav_base_walk.txt`, `cpu_stack_base_walk.txt` | B2, B3; superseded by the 2026-11-19 run, not used |
| `nav_.txt`, `cpu_stack_.txt` | A stack block run with `RUN` unset; not used |
| `side_cameras.log`, `launch_t2.log`, `rates_t2.txt`, `cpu_perception_t2.txt`, `nav_t2.txt`, `cpu_stack_t2.txt` | B4, B5 `t2` without the right camera; void |
