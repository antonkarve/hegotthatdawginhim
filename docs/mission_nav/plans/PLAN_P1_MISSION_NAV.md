# Plan P1: SLAM and height slice

Branch: `mission_nav/p1-slam`, from `main` at `99b3cb2`.

Status: approved as written by Luke on 2026-11-15 (decisions P1-D1 to P1-D9). AUTO work needs no further input; HUMAN tests need the robot and are listed with procedures.

## Goal and scope

From `SPEC_MISSION_NAV.md` section 7, P1:

> Height slice, SLAM and odometry choice (section 9), compute budget.

Also spec 5.4 (height slice), 5.5 (SLAM and odometry; must pause mapping during stairs crossings) and D1 (2D map from a lidar height slice).

In scope: making a usable `odom` frame from the robot's data, the height slice, slam_toolbox, launch integration, bag-replay test, compute measurement, odometry choice.

Out of scope: Nav2 and the costmaps (P3), exploration (P3), the stairs crossing that will call the pause service (P4), fast_lio unless the baseline fails (P1-D3).

## What the bag showed (spec section 2.11)

Bag `~/bags/lite3_20261111_113315/` (250 s, 18.8 m walked). It is used as the spec's `lab_walk` bag.

1. Nothing publishes `odom -> base_link` (`/tf` is empty).
2. `/leg_odom`, `/leg_odom2` and `/imu/data` are stamped with a robot clock about 1.79e9 s behind the lidar's wall-clock stamps. SLAM looks up odometry at each scan's stamp, so without correction every lookup fails.
3. Leg odometry is planar (roll and pitch always 0). Body tilt is only in `/imu/data`.
4. `/leg_odom2` has empty frame ids.

Hence a small bridge node is the first task.

## Decisions for approval

| # | Decision | Reason | Alternative |
|---|---|---|---|
| P1-D1 | **New `odom_bridge` node in `lite3_mission`.** Reads `/leg_odom2` (pose and twist) and `/imu/data`; restamps onto the lidar's clock; publishes TF `odom -> base_footprint` (x, y, yaw) and `base_footprint -> base_link` (z from leg odometry, roll and pitch from the IMU), plus `/mission_nav/odom` (`nav_msgs/Odometry`, `odom` -> `base_footprint`) for Nav2 in P3. Logic in ROS-free `core/clock_sync.py` and `core/frames.py` | Fixes findings 1-4 in one place with plain Python; the frames match REP 105 | A C++ package such as `robot_localization` (does not fix the clock) |
| P1-D2 | **Clock correction:** offset = lower envelope (minimum) of `receive_time - header_stamp` over the last `offset_window_s` (5 s); corrected stamp = stamp + offset. Reset the window if the offset jumps by more than `offset_reset_s` (1 s). In bag replay `receive_time` is `/clock` | Minimum delay is the best estimate of a fixed clock offset; robust to delivery jitter; works live and in replay | Stamp with arrival time (adds jitter) |
| P1-D3 | **Odometry choice, candidate (a) first:** slam_toolbox on the slice with the bridged leg odometry. fast_lio candidates (b) and (c) are tried only if (a) fails the HUMAN map check | (a) needs only installed packages and Python. fast_lio is C++ built from source, not on the dev machine, and the bag's IMU at 26 Hz is probably too slow for it | Evaluate all three now |
| P1-D4 | **Slice in `base_footprint`** (gravity-aligned, z = 0 at floor level): `min_height` 0.10 m, `max_height` 0.30 m, `range_min` 0.45 m, `range_max` 12 m, `angle_increment` 0.5 degrees. Starting values | Below the lowest wall top (0.35 m), so people outside the arena stay out; above floor noise; `range_min` drops the robot's own legs. Slicing in `base_link` would tilt with the body: 3 degrees of pitch shifts the band by about 0.16 m at 3 m | Slice in `base_link` |
| P1-D5 | **IMU tilt is switchable:** `use_imu_tilt` (default true). Task 1 first checks the IMU's roll and pitch on the bag; if they look wrong (the bag shows ranges to about 40 degrees), the default becomes false and that is logged | The IMU's orientation convention is unverified | Trust it blindly |
| P1-D6 | **slam_toolbox `online_async`**, from the package's `mapper_params_online_async.yaml`, with `base_frame: base_footprint`, `scan_topic: /mission_nav/scan`, resolution 0.05 m, `max_laser_range` 12 m | Standard Humble choice; async keeps CPU bounded on the NUC | `online_sync` (heavier) |
| P1-D7 | **Launch:** `mission_nav.launch.py` gains `odom_bridge`, `pointcloud_to_laserscan` (`/livox/points` -> `/mission_nav/scan`) and `slam_toolbox`, with argument `slam` (default true). The P0 tests (G3, G5-G7) keep launching everything; their node list grows from 7 to 10 | One launch for the robot; the P0 tests become stricter, not weaker | A separate SLAM launch file |
| P1-D8 | **Bag-replay test** (`test_p1_bag_replay.py`) reads the bag path from `LITE3_LAB_WALK_BAG` (default `~/bags/lite3_20261111_113315`). If the bag is missing it skips with a clear message; a skip is not a pass. It replays at rate 1.0, so it takes about 4.5 min | Gate needs a repeatable bag test; the bag is not in git | Replay faster (changes timing) |
| P1-D9 | **Pause service note:** `/slam_toolbox/pause_new_measurements` (`slam_toolbox/srv/Pause`) is a toggle with an empty request; the response `status` gives the new state (corrected 2026-11-15: `status` is always `true`; the state is the parameter `paused_new_measurements`, see G9). The P4 stairs behaviour must track the state, not assume it. Recorded in spec 2.7 | Verified on the installed package (2.6.10) | none |

## Tasks

Commit after each task; run its AUTO tests first; push after each commit.

1. **Check the IMU and odometry on the bag** (throwaway script in the session scratchpad, results logged in history). Roll and pitch of `/imu/data` while the robot stands still and while it walks; whether yaw from the IMU agrees with leg-odometry yaw; whether `/leg_odom2` twist is in the body frame. Decide `use_imu_tilt` (P1-D5).
2. **`core/clock_sync.py`** (`OffsetEstimator`: `update(receive_s, stamp_s) -> offset_s`, window, reset on jump) with pytest: constant offset plus random delay gives the minimum; jump resets; window forgets old samples.
3. **`core/frames.py`** (quaternion helpers; `split_pose(x, y, z, yaw, roll, pitch)` into footprint and base_link parts) with pytest: zero tilt; known roll/pitch round-trip; yaw wrap.
4. **`odom_bridge_node.py`** plus `mission_nav.yaml` entries (topics, frames, `offset_window_s`, `offset_reset_s`, `use_imu_tilt`, `imu_max_age_s` 0.2). IMU sample chosen by nearest robot-clock stamp (both inputs share that clock). Launch test `test_odom_bridge.py` with fake `/leg_odom2` and `/imu/data` stamped about 3000 s: TF `odom -> base_link` is available at the current ROS time; `base_footprint` has z = 0; `/mission_nav/odom` carries corrected stamps and frame ids.
5. **`config/slice.yaml`** and **`config/slam.yaml`** (P1-D4, P1-D6); add the three nodes to `mission_nav.launch.py` (P1-D7); extend `NODE_NAMES` in `test_launch.py`. Check: the P0 tests still pass, and slam_toolbox exits cleanly on SIGINT (risk below).
6. **`test_p1_bag_replay.py`** (P1-D8): `mission_nav_bag.launch.py` plus `ros2 bag play --clock`; a probe samples TF `map -> base_link` at 10 Hz of sim time from the first `/map` message to the end of the replay. A sample counts as available if the lookup succeeds and the transform is under 0.5 s old. Also checks `/map` was published and is non-empty. Saves the final map (`/slam_toolbox/save_map`) to the session scratchpad for the HUMAN map check.
7. **Spec and history**: spec 2.7 (pause toggle), 5.4 (slice frame and values), 5.5 (odometry chain), section 2.1 diagram (`odom_bridge`); bags table (this bag = `lab_walk`); propose `base_footprint` for `docs/SPEC.md` section 6 (shared: text in the history, not edited).
8. **Gate**: AUTO tests; HUMAN procedures below handed to the owner.

## Files

- `src/mission_nav/lite3_mission/lite3_mission/core/{clock_sync,frames}.py`, `nodes/odom_bridge_node.py`
- `src/mission_nav/lite3_mission/config/{mission_nav,slice,slam}.yaml`
- `src/mission_nav/lite3_mission/launch/mission_nav.launch.py`
- `src/mission_nav/lite3_mission/test/{test_clock_sync,test_frames,test_odom_bridge,test_p1_bag_replay,test_launch}.py`
- `src/mission_nav/lite3_mission/{package.xml,setup.py}` (dependencies: `tf2_ros`, `geometry_msgs`, `sensor_msgs`, `slam_toolbox`, `pointcloud_to_laserscan`, `rosbag2`)
- `docs/mission_nav/SPEC_MISSION_NAV.md`, `docs/mission_nav/HISTORY_MISSION_NAV.md`

## Gate tests

Spec P1 tests (G1-G4) plus added tests (G5-G8).

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | Bag replay of `lab_walk` (`test_p1_bag_replay.py`) | `/map` published; `map` -> `odom` -> `base_link` TF available for > 95% of the replay (target) |
| G2 | HUMAN | Map from `lab_walk` viewed in RViz | Walls continuous, no doubled walls; owner judges usable |
| G3 | HUMAN | On the NUC with perception running | Mission_nav CPU and RAM recorded; total RAM under 6 GB with margin (target: mission_nav < 1.5 GB) |
| G4 | HUMAN | Odometry choice | Candidate chosen and logged in history with measurements |
| G5 | AUTO (added) | `colcon build` and `colcon test` for the five mission_nav packages, incl. the P0 tests | Exit 0, no warnings, all tests pass, 0 skipped |
| G6 | AUTO (added) | pytest `test_clock_sync.py`, `test_frames.py` | All pass |
| G7 | AUTO (added) | `test_odom_bridge.py` | TF and odometry as in task 4 |
| G8 | AUTO (added) | `ros2 service type /slam_toolbox/pause_new_measurements` with the launch running | `slam_toolbox/srv/Pause` |
| G9 | AUTO (added 2026-11-15) | `test_p1_pause.py` (bag replay to 120 s) | Paused at 60 s: no `/pose` arriving from 65 s to 89.5 s and no processed scan taken from 60.5 s to 89.5 s (criterion refined 2026-11-15, owner-approved), one distinct map, TF `map -> base_link` > 95 %; resumed at 90 s: `/pose` resumes and the map changes; state read from `paused_new_measurements` |

### Gate run (2026-11-15)

- **Branch and commit to test:** `mission_nav/p1-slam` at `2ff02b8` (rebased on `origin/main` `99b3cb2`, no-op; clean build).
- **AUTO results:** G1 PASS (98.7 % on `0c57309`, same code; > 95 % asserted again on `2ff02b8`), G5 PASS (46 tests, 0 failures, 0 skipped; build without warnings), G6 PASS, G7 PASS, G8 PASS (`slam_toolbox/srv/Pause`).
- **Saved maps for G2** (outside git): `~/bags/p1_maps/lite3_p1_map.{pgm,yaml,png}` (run on `0c57309`, 313 x 308 cells) and `~/bags/p1_maps/lite3_p1_map_gate.{pgm,yaml,png}` (gate run, 370 x 331 cells). The two replays give visibly different maps (slam_toolbox async is not deterministic between runs); judge both for G2.

### G2 procedure (HUMAN): map check

- **Setup:** dev machine, branch `mission_nav/p1-slam` at the commit given in the gate report, built. The map saved by G1 is at the path given in the gate report; to watch it build live instead, use the steps below.
- **Steps:**
  1. Terminal 1: `source install/setup.bash && ros2 launch lite3_mission mission_nav_bag.launch.py`
  2. Terminal 2: `ros2 bag play ~/bags/lite3_20261111_113315 --clock`
  3. Terminal 3: `rviz2`, Fixed Frame `map`; add Map (`/map`, Durability Transient Local), LaserScan (`/mission_nav/scan`), TF.
  4. Watch the whole replay.
- **Expected:** walls appear as continuous lines; walls seen again after turning land on top of the old ones (no doubled or rotated copies); the scan stays aligned with the map; no blobs from people or objects outside the area.
- **Pass:** owner judges the map usable for navigation.
- **Record:** a screenshot of the final map; any place walls doubled (time in the replay); whether people outside the walls show up.

### G3 procedure (HUMAN): compute budget on the NUC

- **Setup:** the robot powered and standing still on open, flat floor; our software never sends motion (locomotion manager has no robot output in P1). Branch `mission_nav/p1-slam` built on the NUC (`colcon build --symlink-install`), `ROS_DOMAIN_ID` set. Perception is started automatically if `lite3_perception` is installed; it is not on `main` yet, in which case the script says so and measures mission_nav alone.
- **Steps:**
  1. Tape-measure the height of the lidar's centre above the floor with the robot standing. Expected 0.40-0.45 m (leg odometry z about 0.28-0.32 m plus 0.125 m mount). This checks the open floor-height fact (spec 5.4).
  2. `source install/setup.bash && python3 src/mission_nav/tools/g3_compute.py --floor-bag` (about 7 minutes, hands-off; nobody within 2 m of the robot during the first 30 s floor recording). It measures live topic rates (`/livox/points`, `/livox/imu`, `/imu/data`, `/leg_odom2`), lists `/tf` publishers, checks that nothing already publishes `odom -> base_link`, records the slam_toolbox version, records a 30 s floor bag, then launches and takes four RSS/CPU snapshots 30 s apart after a 2 minute warm-up.
  3. Optionally, during the snapshots, walk the robot with the vendor remote for one minute (owner's call) to load SLAM.
- **Expected and pass:** total used RAM under about 5 GB; mission_nav processes together under 1.5 GB (target). The script prints OK/OVER for both.
- **Record:** the tape measurement; the output folder `~/g3_<date>_<time>/` (`summary.txt`, `floor_bag/`), copied to the dev machine; whether the robot was walked.
- **Dev-machine preview (2026-11-15, 16 cores, bag replay, no perception):** mission_nav 564 MB RSS, 21 % of one core.

### G4 procedure (HUMAN): odometry choice

- If G2 passes with candidate (a): record "(a) chosen", with the G1 TF availability, the G2 notes and the G3 numbers. Done.
- If G2 fails: stop. The agent proposes a P1 extension for fast_lio (candidates b, c) for owner approval.

## Facts to verify

- slam_toolbox 2.6.10 on Humble: node `slam_toolbox`, subscribes `/scan` (remappable via `scan_topic`), publishes `/map` and TF; pause service `/slam_toolbox/pause_new_measurements` (`slam_toolbox/srv/Pause`, toggle). Verified on the dev machine 2026-11-15. Same version on the robot: verified 2026-11-18 (2.6.10-1jammy, Group 9 computer).
- `pointcloud_to_laserscan` 2.0.1: subscribes `cloud_in`, publishes `scan`; parameters `target_frame`, `transform_tolerance`, `min_height`, `max_height`, `angle_min`, `angle_max`, `angle_increment`, `scan_time`, `range_min`, `range_max`, `use_inf`, `inf_epsilon`, `queue_size`. Verified 2026-11-15.
- `odom` z = 0 at floor level (leg odometry z about 0.32 m standing): UNVERIFIED, judged in G2 (floor points in the scan would show it is wrong).
- The robot clock offset seen in the bag also exists on the live robot: verified 2026-11-18 (`/leg_odom2` and `/imu/data` stamps about 2800 s, `/livox/*` wall-clock).
- `/leg_odom2` twist frame (body or odom): checked in task 1.

## Risks and open questions

- **slam_toolbox shutdown.** In a manual check it did not exit promptly on SIGINT. If the P0 clean-exit tests fail because of it, I stop and ask; I will not loosen the exit-code check without approval.
- **IMU orientation** may be unusable (P1-D5); then the slice tilts with the body and the band may need widening.
- **Bag environment:** the bag's surroundings are unknown (lab, not the arena); a good map here is necessary but not sufficient.
- **Mid-360 sparsity:** one 10 Hz frame may leave gaps in the slice; if the map is patchy, try accumulating frames or a lower `angle_increment`.
- Review items still pending from 2026-11-15 (`Hint` stamp meaning, perception PAUSED/MANUAL, stairs-hint de-duplication) are not part of P1.
