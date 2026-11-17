# Mission_nav Section History

Entries follow `AGENTS.md` section 7 and are appended at the bottom.

## 2026-11-14 | P0 | SPEC change proposals 1-9 agreed
- By: Luke (recorded via Claude Code)
- Changed: `docs/mission_nav/proposals/Proposed changes to docs SPEC.md from mission_nav.md` (added)
- Why: mission_nav proposed nine changes to `docs/SPEC.md` (2026-11-12): `MissionState` PAUSED and MANUAL (item 1); lidar model and field of view, ToF sensor, motion command path and stair gait (items 2-4, section 3); `tof_link` frame (item 5, section 6); room finding, stairs hints and confirmation of `AttentionRequest`, `MissionState` and the section 7.3 rows (items 6-8); Drone Launch Area open question (item 9, section 10). Anton (perception owner) agreed to all nine items unchanged on 2026-11-14. Applying them to the shared files follows in a separate shared-only commit made by a person with `ALLOW_SHARED=1`.
- Tests: none (documentation only)
- Open: apply items 1-9 to shared files; clean build and `ros2 interface show lite3_interfaces/msg/MissionState` after the `MissionState.msg` change (needs the WSL ROS environment); facts in items 2-4 remain UNVERIFIED

## 2026-11-14 | P0 | Design notes from owner planning
- By: Luke (recorded via Claude Code)
- Changed: `docs/mission_nav/DESIGN_NOTES_MISSION_NAV.md` (added)
- Why: carries the owner's planning-session decisions into the repository as input for `SPEC_MISSION_NAV.md`: D1 2D map from a lidar height slice; D2 `twist_mux` plus a single locomotion manager commanding the robot (control rules C1-C5; Nav2 BT plugins rejected); D3 scripted stairs crossing with a Nav2 keepout zone; D4 VL53L7CX ToF via ESP32 over USB serial; D5 rooms found from the mission_nav map; D6 mission state reporting; D7 SLAM and odometry still undecided. Also lists open items O1-O6, hardware checks and items waiting on others. `docs/SPEC.md` wins on any conflict. The file can be deleted once its content is in the section spec.
- Tests: none (documentation only)
- Open: O1-O6 to be answered while drafting the section spec; the notes refer to the proposals file as `SPEC_CHANGE_PROPOSALS_2026-11-12.md`, but it is committed as `proposals/Proposed changes to docs SPEC.md from mission_nav.md`

## 2026-11-14 | P0 | Section spec drafted; design notes and proposals folded in
- By: Luke (drafted via Claude Code)
- Changed: `docs/mission_nav/SPEC_MISSION_NAV.md` (first full draft, sections 1-10); removed `docs/mission_nav/DESIGN_NOTES_MISSION_NAV.md` and `docs/mission_nav/proposals/`
- Why: the section spec now carries every decision, assumption, open item, hardware check and reference from the design notes (D1-D7) and the agreed SPEC change proposals 1-9, checked item by item before removal. Both sources remain in git history: proposals at commit `1feca04`, design notes at commit `c11de45`. Owner answers to the open items: O1 software stop is the `twist_mux` pause lock with the vendor remote as hardware backup (takeover method UNVERIFIED; teleop through ROS and MANUAL detection TODO); O2 terrain crossed by Nav2 at reduced speed, gait TODO; O3 curtains get a slow straight push after a fresh hint plus own lidar/ToF check; O4 exploration method left pending (custom frontier node or existing package plus room node); O5 packages `lite3_mission`, `lite3_locomotion`, `lite3_tof`, `lite3_mission_nav_interfaces`, `firmware/esp32_tof/`; O6 phases P0-P7 with dates. Agent additions for owner review: internal topic names, draft `CrossStairs`/`PushCurtain`/`SetGait` types, ToF as `sensor_msgs/Image`, numeric defaults and gate criteria (starting values).
- Owner override (AGENTS.md 4.3.5): the ToF hardware and firmware part of P4 may start in parallel with P1-P3.
- Tests: none (documentation only)
- Open: SPEC proposals 1-9 not yet applied to shared files (text at commit `1feca04`); O4; height-slice reference frame (spec 5.4); attention-request outcome feedback to perception (TODO(both)); shared-file proposals for SPEC section 4 packages line and AGENTS.md section 9 mission_nav conventions

## 2026-11-14 | P0 | SPEC proposals 1-9 applied to shared files
- By: Luke (edits prepared via Claude Code; shared commit made by Luke with `ALLOW_SHARED=1`)
- Changed: `docs/SPEC.md` sections 3, 6, 7.2, 7.3, 10 and 11; `src/lite3_interfaces/msg/MissionState.msg` (`STATE_PAUSED=7`, `STATE_MANUAL=8`), in shared-only commit `5bcacf6`
- Why: apply the nine proposals Anton agreed unchanged on 2026-11-14. Contract changelog row added for items 1, 6, 7, 8; initial contract now agreed by both owners. Item 5 URDF edit skipped: no URDF/xacro exists in `src/lite3_bringup/` yet, so `tof_link` is only in the SPEC 6 frames table. Markdown escapes from the exported proposal text were removed.
- Tests (on `5bcacf6`, WSL Ubuntu 22.04, ROS 2 Humble, clean build after removing `build/`, `install/`, `log/`): `colcon build --symlink-install --packages-up-to lite3_interfaces` finished; `colcon test --packages-select lite3_interfaces` ran 0 tests, 0 failures (the package defines no tests); `ros2 interface show lite3_interfaces/msg/MissionState` lists `STATE_PAUSED=7` and `STATE_MANUAL=8` with 0-6 unchanged
- Open: add `tof_link` to the URDF once it exists (shared change); facts in items 2-4 remain UNVERIFIED; perception must clean-build after this merges

## 2026-11-15 | P0 | Spec branch merged; codebase review; P0 plan drafted
- By: Claude Code (agent), merge on the owner's instruction
- Changed: merged `mission_nav/spec-proposals` into `main` (fast-forward to `560550b`, branch deleted locally and on origin; documentation and the agreed shared change only, so no AUTO tests apply). Added `docs/mission_nav/plans/PLAN_P0_MISSION_NAV.md` on `mission_nav/p0-skeleton`.
- Why: owner asked for the merge and for the P0 plan. The owner will be away from the dev machine on 2026-11-15 and approves by mobile, so the plan settles its design choices up front (P0-D1 to P0-D8): a fifth helper package `lite3_mission_nav_common` for contract QoS and parameter helpers; typed parameters with no code defaults; third-party configs deferred to their phases; no `nav2_msgs` in P0 because it is not installed and `sudo` needs the owner; P0 checks the draft section 4 fields; stubs never publish velocity (new gate G7); mission control starts PAUSED with the lock set (new gate G6).
- Review findings left pending by the owner (2026-11-15): (1) D1 assumption that wall tops are always in lidar view: with the Mid-360's -7 degree lower limit, walls closer than about (lidar height - wall height) / tan 7 deg get no points if the lidar sits above the walls; lidar mount height can be read from `/tf_static` in perception's bag `lite3_20261111_113754`; (2) `Hint.msg` does not define what `header.stamp` means, so the curtain freshness rule may not work with perception's 2 Hz re-publishing (contract, TODO(both)); (3) perception spec 8.9 has no behaviour for PAUSED and MANUAL (perception's file); (4) stairs hints have no id and repeat at 2 Hz, so the stairs registry needs a merge rule (P4); (5) perception verified `livox_frame` and the camera TF chain from the bag, while this spec still marks them UNVERIFIED; (6) spec line 11 still points to the proposals at `1feca04` although they are applied.
- Tests: none (documentation and merge only)
- Open: owner approval of `PLAN_P0_MISSION_NAV.md`; review items 1-6 above

## 2026-11-15 | P0 | P0 plan approved
- By: Luke (approval recorded by Claude Code)
- Changed: `docs/mission_nav/plans/PLAN_P0_MISSION_NAV.md` (status, execution notes)
- Why: owner approved the plan as written, including P0-D1 (`lite3_mission_nav_common` helper package, a deviation from spec section 3's four packages). After P0, the next step is the P1 plan, using a bag the owner is copying from their laptop (expected under `~/lite3_ws/bags/`). Owner will install the P1-P3 ROS packages (`nav2_msgs`, `navigation2`, `slam_toolbox`, `twist_mux`, `pointcloud_to_laserscan`) and `vision_msgs`.
- Tests: none
- Open: none beyond the earlier entry

## 2026-11-15 | P0 | Skeleton implemented
- By: Claude Code (agent)
- Changed: `src/mission_nav/` packages `lite3_mission_nav_interfaces` (CrossStairs, PushCurtain, SetGait drafts), `lite3_mission_nav_common` (contract QoS, typed parameters, node entry point), `lite3_mission` (mission_control, exploration, stairs_registry stubs; `ContractState` enum; launch files), `lite3_locomotion` (locomotion_manager, stairs_behaviour, curtain_behaviour stubs), `lite3_tof` (tof_node stub); `firmware/` with `COLCON_IGNORE`; spec section 3 tree and P0 gate table; `src/mission_nav/CLAUDE.md` section notes
- Why: per `PLAN_P0_MISSION_NAV.md` (approved). Mission control starts PAUSED, publishes the pause lock at 1 Hz; behaviours abort every goal and set_gait refuses every request with `not_implemented`; no node publishes velocity or talks to the robot.
- Shutdown fix: the first gate run had one intermittent segfault (exit -11) at SIGINT shutdown; 1 crash in a further 20 `colcon test` runs. The faulthandler traceback showed `rclpy` `Node.destroy_node()` called after rclpy's own SIGINT handler had already shut the context down. `spin.py` now disables rclpy's signal handlers, maps SIGINT and SIGTERM to `KeyboardInterrupt`, spins with a 0.1 s timeout and destroys the node before shutdown (commit `ca49fc7`). Afterwards: 0 crashes in 20 runs; SIGINT and SIGTERM both exit 0 in about 0.2 s. The gate criterion (clean exit codes) was not changed.
- Tests: see gate entry
- Open: none for P0

## 2026-11-15 | P0 | GATE P0 PASSED
- By: Claude Code (agent)
- Commit tested: `ca49fc7` on `mission_nav/p0-skeleton`, rebased on `origin/main` `560550b` (no-op), clean build (`build/`, `install/`, `log/` removed), WSL Ubuntu 22.04, ROS 2 Humble, `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77`
- Tests:
  - G1 AUTO `colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common`: exit 0, 6 packages, 0 warnings. PASS
  - G2 AUTO `colcon test --packages-select` the five packages: 29 tests, 0 errors, 0 failures, 0 skipped. PASS
  - G3 AUTO `test_launch.py`: seven processes and seven nodes alive after 10 s; clean exit codes. PASS
  - G4 AUTO `ros2 interface show` for CrossStairs, PushCurtain, SetGait and `test_interfaces.py` (9 cases): fields match spec section 4. PASS
  - G5 AUTO `ros2 topic info -v`: `/mission/state` publisher `mission_control` RELIABLE TRANSIENT_LOCAL; `/perception/hints` subscriber `mission_control` RELIABLE VOLATILE; `/perception/attention` subscriber `mission_control` RELIABLE TRANSIENT_LOCAL; depth per `test_contract_qos.py`; also `test_contract_topics.py`. PASS
  - G6 AUTO late subscriber on `/mission/state` receives `STATE_PAUSED`. PASS
  - G7 AUTO no message on `/cmd_vel/behaviour`, `/cmd_vel/nav`, `/cmd_vel/mux` in 10 s. PASS
  - No HUMAN tests in P0.
- Open: merge awaits the owner's instruction (`AGENTS.md` 8.3)

## 2026-11-15 | P0 | P0 merged; robot facts verified from bag
- By: Claude Code (agent), merge on the owner's instruction
- Changed: merged `mission_nav/p0-skeleton` into `main` (fast-forward to `99b3cb2`; `main` had not moved, so AUTO tests were not re-run; branch deleted locally and on origin). On `mission_nav/p1-slam`: `SPEC_MISSION_NAV.md` new section 2.11 and updates to 2.1, 5.4 and 8.
- Why: owner's bag `lite3_20261111_113315` (zip in `~/bags/`, extracted to `~/bags/lite3_20261111_113315/`) read with `ros2 bag info` and `rosbag2_py`. Verified: topic types and frames of `/livox/points`, `/imu/data`, `/leg_odom`, `/leg_odom2`; static TF incl. `base_link -> livox_frame` (0.187, 0, 0.125) m pitched down about 15 deg. Found: `/tf` empty (nothing publishes `odom -> base_link`); robot topics stamped with a robot clock about 1.79e9 s behind the lidar's wall-clock stamps (stable offset); leg odometry has no roll or pitch; `/leg_odom2` has empty frame ids. These shape P1: leg odometry must be restamped and combined with IMU roll/pitch before SLAM.
- Tests: none (data inspection; scripts were throwaway, in the session scratchpad)
- Open: P1 plan not yet written (next step); owner to install `ros-humble-{slam-toolbox,pointcloud-to-laserscan,nav2-msgs,navigation2,twist-mux,vision-msgs}` (not installed as of 2026-11-15); live-robot checks of the clock offset and IMU rates

## 2026-11-15 | P1 | P1 plan drafted; installed packages verified
- By: Claude Code (agent)
- Changed: added `docs/mission_nav/plans/PLAN_P1_MISSION_NAV.md`
- Why: owner installed `ros-humble-{slam-toolbox 2.6.10, pointcloud-to-laserscan 2.0.1, nav2-msgs, navigation2, nav2-bringup, twist-mux, vision-msgs}` (checked with `dpkg -l`). Verified on the installed packages: slam_toolbox pause service `/slam_toolbox/pause_new_measurements` (`slam_toolbox/srv/Pause`, a toggle with an empty request, response `status`); `pointcloud_to_laserscan` topics `cloud_in` -> `scan` and its parameter names. The plan settles decisions P1-D1 to P1-D9 (odom bridge with clock correction and IMU tilt, slice in `base_footprint`, slam_toolbox online_async, candidate (a) first) for one approval.
- Tests: none (planning)
- Open: owner approval of the P1 plan; slam_toolbox did not exit promptly on SIGINT in a manual check (risk listed in the plan)

## 2026-11-15 | P1 | P1 plan approved; local agent permissions set
- By: Luke (approval recorded by Claude Code)
- Changed: `PLAN_P1_MISSION_NAV.md` status; local, gitignored `.claude/settings.local.json` (not in the repository)
- Why: owner approved the P1 plan as written, including P1-D1 (new `odom_bridge` node), P1-D3 (candidate (a) first) and P1-D7 (P0 launch tests grow to 10 nodes). To reduce mobile prompts, the owner approved a local allowlist: colcon, ros2, launch_test, pytest, python3, lint tools, ROS setup sourcing, routine git commands and pushes to `origin mission_nav/*`. Denied: sudo, force pushes, `--no-verify`. Pushes to `main` always prompt.
- Tests: none
- Open: none

## 2026-11-15 | P1 | Task 1: IMU and odometry checked on the bag
- By: Claude Code (agent)
- Changed: none (analysis; throwaway script in the session scratchpad)
- Why: P1-D5 needs to know whether `/imu/data` orientation is usable. Bag `lite3_20261111_113315`, `/leg_odom2` and `/imu/data` paired by nearest robot-clock stamp (median gap 1.9 ms, max 20 ms). Standing still (n = 724): roll median -0.1 deg, pitch median 0.1 deg; acceleration median (-0.09, -0.02, 9.77) m/s^2, so the IMU frame is level with z up and orientation is gravity-referenced. Walking above 0.2 m/s (n = 1324): roll 5-95 % range -6.7 to +4.8 deg, pitch -27.9 to +12.5 deg; odom z median 0.28 m (0.32 m still). IMU yaw equals leg-odometry yaw over the whole bag (545 deg of net turn each, 0.0 deg difference at start and end), so leg odometry takes its heading from this IMU. `/leg_odom2` twist matches finite-difference velocity in the body frame (median error 0.046 m/s) and not in the odom frame (0.39 m/s).
- Decision: `use_imu_tilt` defaults to true (P1-D5). Twist is published as body-frame (child `base_footprint`).
- Tests: none
- Open: the walking pitch range is large; G2 will show whether the slice stays clean

## 2026-11-15 | P1 | Tasks 2-7: odom bridge, slice, SLAM, bag test, spec
- By: Claude Code (agent)
- Changed: `lite3_mission` `core/clock_sync.py`, `core/frames.py`, `nodes/odom_bridge_node.py`, `config/{mission_nav,slice,slam}.yaml`, `launch/mission_nav.launch.py` (adds `odom_bridge`, `pointcloud_to_laserscan`, `slam_toolbox`), tests `test_clock_sync.py`, `test_frames.py`, `test_odom_bridge.py`, `test_p1_bag_replay.py`, `test_launch.py` (10 nodes); `SPEC_MISSION_NAV.md` sections 2.1, 2.7, 3, 5.4, 5.5, 7 (bags table, P1 gate table incl. added tests G5-G8), 8. Commits `f47025b`..`0c57309`.
- Why: per `PLAN_P1_MISSION_NAV.md` tasks 2-7. Deviations: (1) slam_toolbox `min_laser_range` set to 0.45 m to match the slice `range_min` (was 0.0 from the package default); (2) the bag test writes the final `/map` as PGM + YAML itself (path from `LITE3_P1_MAP_OUT`, default under the system temp directory) instead of calling `/slam_toolbox/save_map`, which shells out to `nav2_map_server`'s map saver and adds a dependency for a test artefact only.
- First bag replay (commit `0c57309`): TF `map -> base_link` available for 2265 of 2295 samples (98.7 %); map 313 x 308 cells at 0.05 m; replay 255 s; all ten processes incl. slam_toolbox exited cleanly on SIGINT (the shutdown risk in the plan did not occur). `odom_bridge` warned twice "no IMU sample near leg odometry stamp" over the replay (tilt set to 0 for those samples).
- Proposed shared change (not made; needs both owners, `docs/SPEC.md` section 6): replace the `odom` row's publisher `TODO(mission_nav): fast_lio or leg odometry` with "mission_nav (`odom_bridge`, leg odometry plus IMU tilt; final choice at mission_nav P1 gate)"; add a row `base_footprint` | "Gravity-aligned frame under `base_link`, z = 0 at floor level; parent of `base_link`" | "mission_nav (`odom_bridge`, dynamic TF)"; change the `base_link` row's publisher to "`odom_bridge` (parent `base_footprint`); child frames from the URDF"; replace the floor-reference TODO(both) with "Floor-level frame: `base_footprint`". Reason: `base_link` now has a dynamic parent, so a future URDF in `lite3_bringup` must have `base_link` as its root and must not add a fixed `base_footprint` joint; perception can use `base_footprint` for heights above the floor.
- Tests: `test_p1_bag_replay.py` via `launch_test` PASS (above); full gate run follows
- Open: SPEC 6 proposal; `odom` z = 0 at floor level still UNVERIFIED (G2)

## 2026-11-15 | P1 | AUTO gate tests pass; HUMAN tests handed to owner
- By: Claude Code (agent)
- Commit tested: `2ff02b8` on `mission_nav/p1-slam`, rebased on `origin/main` `99b3cb2` (no-op), clean build (`build/`, `install/`, `log/` removed), WSL Ubuntu 22.04, ROS 2 Humble, `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77`
- Tests:
  - G1 AUTO `test_p1_bag_replay.py` in `colcon test`: PASS (255 s; asserts > 95 %; the stand-alone run on `0c57309`, same code, measured 2265/2295 = 98.7 %). `/map` non-empty, 370 x 331 cells.
  - G5 AUTO `colcon build --symlink-install --packages-up-to` the five packages: exit 0, no warnings; `colcon test --packages-select` the five packages: 46 tests, 0 errors, 0 failures, 0 skipped (stderr holds only the flake8 plugin's `SelectableGroups` deprecation warning from Humble's environment). PASS
  - G6 AUTO `test_clock_sync.py`, `test_frames.py`: PASS
  - G7 AUTO `test_odom_bridge.py`: PASS
  - G8 AUTO `ros2 service type /slam_toolbox/pause_new_measurements` with `mission_nav.launch.py` running (domain 78): `slam_toolbox/srv/Pause`. PASS. All ten nodes then exited on SIGINT.
  - G2, G3, G4 HUMAN: pending, procedures in `PLAN_P1_MISSION_NAV.md`.
- Observation: two replays of the same bag gave visibly different maps (313 x 308 and 370 x 331 cells); slam_toolbox async processing depends on timing. Both saved under `~/bags/p1_maps/` for G2.
- Open: G2-G4 by the owner; SPEC 6 proposal (previous entry)

## 2026-11-15 | P1 | G2 map check passed by owner
- By: Luke (judged on phone from the two saved maps; recorded by Claude Code)
- Changed: none
- Why: owner viewed `~/bags/p1_maps/lite3_p1_map.png` (run on `0c57309`) and `lite3_p1_map_gate.png` (gate run on `2ff02b8`): "the maps look fine, they have the same layout, just shifted and rotated". The difference between runs is the map origin and orientation, not the structure. G2 judged from the saved maps, not a live RViz replay.
- Tests: G2 HUMAN PASS (Luke, 2026-11-15)
- Open: G3 (NUC compute) needs the robot; G4 follows G3. The optional off-device analysis items 1-7 proposed this session were not taken up.

## 2026-11-15 | P1 | Research: overall approach checked against similar projects
- By: Claude Code (agent), on the owner's request
- Changed: `SPEC_MISSION_NAV.md` 5.8 (robot interface from DEEP Robotics' `Lite3_ROS` README)
- Why: owner asked for a check of the overall approach against similar projects while away. Findings that support the design: a Robonix deployment for a Lite 3 with a MID-360 uses the same stack (slam_toolbox, Nav2, frontier exploration); a published wheelchair system slices 3D lidar in a gravity-aligned band in `base_footprint` with 0.5 degree bins, as P1-D4 does. Fact verified from official docs: `Lite3_ROS` `transfer` takes `/cmd_vel` (`Twist`) and publishes `/leg_odom`, `/leg_odom2`, `/imu/data`, `/joint_states`; commands act only in App auto mode. Inputs for later phases (not decided here): (P2) give the twist_mux pause lock a timeout > 0 so the lock engages if mission control dies (twist_mux 4.3.0 locks support this); App status topics from `jetson2app` may give MANUAL detection; no stair or gait command is documented anywhere found. (P3) `explore_lite` (m-explore-ros2) is not in the Humble apt repos here and supports slam_toolbox only on an experimental branch, which favours O4 option 1 (own frontier node); `nav2_mppi_controller` 1.1.20 is installed and has an Omni model that can use the Lite 3's lateral motion; Go2 users report slam_toolbox lagging on fast turns (tune `minimum_travel_*`, keep speeds modest). (Fallback) FAST-LIO2 with the MID-360's built-in IMU is the common community choice; whether `/livox/imu` really runs at only 26 Hz live decides whether candidate (b) is viable.
- Tests: none (research)
- Open: `transfer` running on our robot, App status topic names, heartbeat, gait command (hardware checks); live `/livox/imu` rate

## 2026-11-15 | P1 | Owner override: P2 AUTO groundwork before P1 merge
- By: Luke (by phone; recorded by Claude Code)
- Changed: none
- Why: owner is away from the robot today, so P1 G3/G4 cannot run. Owner approved (a) off-robot P1 analysis items 1-7 (floor check, drift numbers, pause-service test, IMU-gap check, bridge robustness tests, IMU tilt A/B, G3 measurement script) and (b) an override of `AGENTS.md` 4.3.5 to start P2 AUTO-only groundwork before the P1 gate passes and merges. P2 still needs its plan approved before implementation (4.1); no P2 HUMAN test runs before P1 is merged.
- Tests: none
- Open: P2 plan approval

## 2026-11-15 | P1 | Off-robot analysis: IMU tilt verified, drift, floor, IMU rate, pause, bridge robustness
- By: Claude Code (agent)
- Changed: `core/tilt_buffer.py` (new), `nodes/odom_bridge_node.py`, tests `test_tilt_buffer.py`, `test_odom_bridge_robustness.py`, `test_p1_pause.py` (G9); spec 2.7 and plan P1-D9 corrected. Commits `68a792e`, `ee43d88`. Analysis scripts and replays in the session scratchpad (not in git).
- IMU tilt verified (P1-D5): body pitch and roll fitted from the ceiling plane in the lidar cloud (static TF only, 1244 frames) match `/imu/data` orientation: pitch corr 1.00, slope 0.99, median |diff| 0.2 deg, p90 0.9 deg; roll corr 0.97, median 0.2 deg, p90 1.3 deg. The body really pitches -30 to +13 deg in this bag (also while standing, likely posture commands). `use_imu_tilt: true` is confirmed. Tilt A/B replays: with tilt off the slice loses everything behind the robot when pitched and misplaces returns; with tilt on, rear wall returns appear when the body pitches nose-up (correct geometry). Final maps 300 x 287 (on) and 430 x 309 (off) cells.
- Leg-odometry drift seen by SLAM (`map -> odom` over the replay, 18.8 m walked, 1838 deg turned): end 0.89 m / 8.4 deg (tilt on), 0.95 m / 11.1 deg (tilt off), about 5 % of distance and 0.5 % of turning. Largest correction: about 20 deg of heading at 157 s, right after the 150-153 s gap where all robot topics dropped out together.
- Floor height (`odom` z = 0 at floor level): still UNVERIFIED. The floor is rarely visible in this cluttered lab bag. A strong horizontal surface 0.07 m below `base_link` appears only in the first 10 s, while leg odometry reports z = 0.32 m (robot possibly lying down with leg z not reflecting it, or a raised surface); no floor layer is seen at the expected 0.28 m below `base_link` while walking. Lower-envelope and plane-fit floor estimates were tried and rejected as unreliable (they lock onto clutter). Needs a tape measurement of lidar height above the floor with the robot standing (expected 0.40-0.45 m) and a short open-floor bag; added to the G3 procedure.
- IMU rates: `/imu/data`, `/leg_odom2` and `/livox/imu` all recorded at about 25 Hz with the same 0.2-0.43 s gaps at 150-153 s; a Livox IMU normally runs much faster, so 26 Hz is very likely a recording or network limit. Live rates are measured by the G3 script. In the bag the nearest IMU sample is always within 20 ms of each odometry message; the two live-replay warnings come from those gaps (odometry arriving just before its IMU sample).
- Bridge fixes: (1) IMU buffer moved to `core/tilt_buffer.py`; the old buffer was never pruned after a backwards robot-clock jump (robot reboot) and grew without bound (1587 samples one minute after a simulated reboot, versus about 27 now), with an O(n) search per message. (2) Odometry whose corrected stamp is not newer than the last one is dropped: during a replay stall (bag file switch at about 118 s) the old code published 19 messages with identical stamps, which tf2 rejects as repeated data.
- Pause service (G9): `status` is `true` on both calls (success, not the new state; P1-D9 corrected); the state is the parameter `paused_new_measurements`. Paused 30 s: no scans processed, map unchanged, TF `map -> base_link` 214/214; after resume scans and map updates resume.
- Tests: `test_tilt_buffer.py` 7 passed; `test_odom_bridge_robustness.py` OK (clock jump, IMU dropout and recovery, stale message); `test_odom_bridge.py` (G7) OK; `test_p1_pause.py` OK (125 s); flake8 and pep257 pass
- Open: floor height (tape measurement); live IMU rates; full gate re-run on the final commit

## 2026-11-15 | P1 | G9 pause test intermittent at the resume boundary
- By: Claude Code (agent)
- Changed: `test_p1_pause.py` failure message now lists each counted `/pose` with arrival time and scan stamp (criteria unchanged); earlier commit `def6052` moved the window end to the moment the resume request is sent (did not fix it)
- Why: G9 failed in the full-suite re-run and in 2 of 5 stand-alone runs; every run produced 3 `/pose` messages, and in failures one moved from "after resume" into the pause window. Detail from a failing run: pose arrived +30.00 s after the pause call (the resume call), scan stamped +29.88 s, i.e. a scan taken 0.12 s before the resume, in flight when the pause lifted and correctly accepted by slam_toolbox. The probe's clock only advances with `/clock`, so this pose gets the same time as the recorded resume. The pause itself works in every run (map unchanged, TF available, no scan stamped inside the pause processed).
- Proposed fix (needs owner approval, AGENTS.md 4.4): count a pose as "processed while paused" when its scan stamp lies in [pause call + 0.5 s, resume call - 0.5 s], instead of by arrival time. This tests the actual meaning of the pause (no scan taken during it is processed); the 0.5 s margins cover one scan period plus delivery latency at each edge.
- Tests: `test_p1_pause.py` 5 runs: 3 pass, 2 fail as above; further run: fail with the detail above
- Open: owner decision on the G9 criterion; G9 counts as failing until then

## 2026-11-15 | P1 | G9 criterion refined (owner-approved); P4 stairs gaps recorded
- By: Luke (approval by phone, "proceed with both items", read as option C plus the P4 gaps); implemented by Claude Code
- Changed: `test_p1_pause.py` (EDGE_S 0.5 s), spec P1 gate table row G9, plan G9 row; spec 2.7 new P4 open items (mapping during a manual stairs crossing; re-localisation after the pause)
- Why: G9 counted a scan taken 0.12 s before the resume call, accepted by slam_toolbox once the pause lifted, as "processed while paused". New criterion (option C, stricter than judging by scan time alone): fail if a `/pose` arrives between 5 s after the pause call and 0.5 s before the resume call, or if any processed scan was taken between 0.5 s after the pause call and 0.5 s before the resume call. Other G9 checks unchanged.
- Tests: `test_p1_pause.py` 5 stand-alone runs, 5 pass (0 poses in the window, TF 204-206/204-206)
- Open: full-suite re-run on this commit

## 2026-11-15 | P1 | AUTO tests re-run on the current code
- By: Claude Code (agent)
- Commit tested: `5e2ff00` on `mission_nav/p1-slam` (incremental build; `origin/main` still `99b3cb2`), `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77`
- Tests: `colcon test` for the five packages: 55 tests, 0 errors, 0 failures, 0 skipped (includes G1 bag replay, G6, G7, bridge robustness tests, G9 pause test with the refined window). G8 last checked on `2ff02b8`; launch and slam_toolbox unchanged since.
- Open: P1 gate still needs G3 (NUC compute, script ready) and G4; floor-height tape measurement; the final gate run will be repeated after any further change

## 2026-11-15 | P3 prep | Navigation simulation research (owner request)
- By: Claude Code (agent), on branch `mission_nav/navsim-research` (stacked on `mission_nav/p1-slam`)
- Changed: added `src/mission_nav/tools/navsim/` (ROS-free research simulator: arena generator, map revealed by line of sight, simulated perception events, room segmentation, mission controller, batch runner, plots) and `docs/mission_nav/research/NAVSIM_FINDINGS.md`
- Why: owner asked for research and testing of higher-level navigation using simulated map data and simulated perception events while P1 waits for the robot. Not part of any phase gate; findings feed the P3 and P4 plans.
- Results (30 random arenas per configuration, paired): wall-line room segmentation with map alignment 0.975 IoU on full maps, 0.89 on partial maps, versus 0.46-0.65 for published methods; alignment is essential on maps in the robot's start-heading frame. Room-first 578 s / 154 points / 100 % completion; dropping the turn on the spot saves 99 ± 14 s for 1.2 points; camera-coverage goals are needed for robustness; pushing the curtain for points is worth about 26 points; strategy choice (nearest / utility / room-first) is within noise. Arena-generator and controller bugs found and fixed along the way are listed in the findings.
- Tests: `ament_flake8` on the simulator: no problems; 300 simulated missions in 172 s
- Open: proposal to define SPEC 7.3 room coverage by camera coverage instead of a turn (contract wording is "e.g."; tell perception); task-driven objectives not simulated

## 2026-11-15 | P3 prep | Simulation rerun with rooms under 1 m x 1 m; review; day summary
- By: Claude Code (agent), on the owner's request
- Changed: navsim small-room layout, `rooms.pockets` booth detector, booth inspection goals, viewpoint clearance and recovery (commit `4af2736`); findings file updated; day summary written as a Claude doc (link given to the owner)
- Why: owner stated that each room in the actual course is under 1 m x 1 m (recorded as stated, not yet checked against organiser material). Results in `NAVSIM_FINDINGS.md`: all 330 small-room missions complete; booth detector 0.89 IoU on partial maps; lidar exploration views 99.6 % of booths with 3-4 m perception; camera-coverage goals matter at 1.5 m perception range. Codebase review findings (hard-coded `IMU_BUFFER_S`/`WARN_THROTTLE_S`, topic remaps in the launch file, stale UNVERIFIED comment on `/imu/data`, `tools/` missing from spec 3, duplicated test setup, history-file conflicts across three branches, no run-time TF freshness check) listed in the summary; not fixed on P1 to keep the tested commit unchanged.
- Tests: 330 simulated missions in 219 s; `ament_flake8` on navsim clean
- Open: SPEC 7.3 room-coverage wording for rooms under 1 m (with perception); review fixes after P1 merge

## 2026-11-15 | P3 prep | Simulation rerun for a grid course of cells under 1 m
- By: Claude Code (agent), on the owner's feedback
- Changed: navsim `cells` layout, face-based camera coverage, cell-coverage goals, `rooms.lattice`/`grid_cells`, recovery limited to robot-connected free space, wall-crossing check (commit `2c9e0e0`); findings file; summary doc updated
- Why: owner clarified that the robot walks a grid of cells under 1 m, rooms have at least one full side open, objects are printed wall images or toy furniture 0.1-0.5 m, and routes stay clear except curtains (cell size, open-side count and room count not yet known). The booth model was wrong on doorways, object footprints, viewing angle and room detection; it is kept but marked superseded.
- Results (30 arenas): lidar exploration sees 89 % of rooms in 593 s; coverage goals add nothing; visiting every cell gives 94 % at 1211 s; 1.2 m image range costs 116 s; detection 0.3 drops to 81 %; 0.1 m planner grid completes only 80 %. Simulator bugs fixed: recovery through walls, curtain at a furniture room.
- Tests: 270 simulated missions, 0 wall crossings; `ament_flake8` clean
- Open: owner questions (turning inside a cell, views between cells, known room count, image placement); measure image reading range and detection rate with perception

## 2026-11-15 | P3 prep | Grid-course answers applied; navigation explained step by step
- By: Claude Code (agent), on the owner's answers
- Changed: navsim: wall images and survivors never in a furnished cell; decision and event logging (`Mission.log.decisions`, richer `log.events`); first-sighting times in perception; `viz.save_clip` zoomed explanatory animations; summary doc gains "How the robot navigates, step by step" (decision-order diagram and seven animations: frontiers, detour, recovery, cell coverage, curtain, stairs, finish)
- Why: owner confirmed the robot can turn inside a cell, walls block camera views between cells, the room count is not given, and printed images may be in dead ends but are never blocked by objects; asked for a step-by-step explanation with animations.
- Results (30 arenas, rerun): lidar exploration 598 s, 88 % of rooms; coverage goals add nothing; visiting every cell 95 % at 1220 s; 1.2 m reading range +118 s; detection 0.3 drops to 82 % with one failure; curtain +8 points for 16 s; 0 wall crossings.
- Tests: 270 simulated missions; `ament_flake8` on navsim clean
- Open: measure image reading distance and detection rate with perception; cell size in the practice arena; SPEC 7.3 room-coverage wording

## 2026-11-15 | P3/P4 prep | Side cameras and front ToF added to the simulation
- By: Claude Code (agent), on the owner's sensor plan (two global-shutter side cameras facing left and right; VL53L7CX ToF at the front pitched down for terrain severity and stairs)
- Changed: navsim camera list with a shutter flag and rolling-shutter blur on the front RGB camera; ToF floor footprint; terrain severity and safe speeds; low debris below the lidar slice; stairs line-up heading error and abort (spec 2.7 threshold); summary doc sensors subsection and step 8 with three animations (commit `c2a94c7`)
- Why: quantify what the planned sensors buy before mounting them.
- Results (30 grid courses): without side cameras rooms seen drop from 88 % to 68 %, -23 points, +80 s, 2 runs fail; global vs rolling shutter on the side cameras about 16 s; without the ToF points barely change but 1.6 debris trips, 2.7 too-fast severe-terrain steps and 0.07 stairs aborts per run appear.
- Tests: 330 simulated missions; `ament_flake8` on navsim clean
- Open: ToF mount height and angle; front RGB shutter type; real terrain heights and safe speeds; side camera models and drivers (perception, SPEC 10)

## 2026-11-15 | Handover | Work prepared for continuation on another machine
- By: Claude Code (agent), on the owner's request
- Changed: added `docs/mission_nav/HANDOVER.md` (branch map, waiting items, setup, hand-copied items, local permission file content); copied final simulation results to `docs/mission_nav/research/results/`, P1 maps to `results/p1_maps/`, and the P1 analysis scripts to `src/mission_nav/tools/analysis/` (paths made configurable)
- Why: owner will work from a different device for the next few days. All branches were already pushed; the only items outside git are the 6.1 GB bag (copy by hand) and the gitignored `.claude/settings.local.json` (content in the handover file).
- Tests: none (documentation and file moves)
- Open: as listed in `HANDOVER.md`

## 2026-11-17 | P1 | Booklet v5.1 contract adopted; p1-slam rebased onto main
- By: Claude Code (agent), on Luke's instruction (Anton's handover list, forwarded by Luke, plus Luke's answers: commit the pending local edits after review; rebase all three branches; contract fixes on `p1-slam`)
- Changed:
  - Committed the pending local cleanup (handover item 6 review findings) after reading it: `odom_bridge` constants (`imu_buffer_s`, `warn_throttle_s`, `odom_queue_depth`) moved to `mission_nav.yaml`; `pointcloud_to_laserscan` remaps moved to `config/remappings.yaml`; shared P1 test setup moved to `test/helpers.py`; stale `/imu/data` UNVERIFIED comment removed; `tools/` and `remappings.yaml` added to spec section 3. The test diff only moves setup code: no assertion, threshold, window or skip message changed.
  - Rebased `mission_nav/p1-slam` onto `origin/main` `d70c814`, which includes the shared booklet v5.1 contract commit `df780c7` agreed by both owners on 2026-11-17 (Luke's agreement given through Anton). Clean rebase, no conflicts.
  - Contract code: `mission_control_node._on_report` logs `msg.task_id` and `msg.status` (`Report.id` no longer exists and would have raised `AttributeError` on the first report); `contract_qos.REPORTS` depth 100 -> 20 and `test_contract_qos.py` updated to match SPEC 7.1 (value follows the contract; not a loosening).
  - Spec: header now refers to the v5.1 contract; responsibilities (cell coverage, `map -> arena`, final cell); D1 and D5 revised (cells from the arena grid; room splitting superseded, section 9); 2.5 FINISHING; 2.6 rewritten (arena frame, cells, coverage including cells behind the curtain and beyond the stairs, final cell detection, no exit through the opening, arrival and launch); 2.7 stairs floor point and `hint_id`; 2.8 curtain boundary midpoint and push direction from near and far cells; 2.10 `AttentionRequest` cell and optional `point`; section 3 `arena_frame_node.py` and `cells.py` replace `rooms.py`; 5.x parameters `cell_turn_rad` (0), `cell_reach_m` (0.25), `expected_run_s` (360); config table `arena.yaml` replaces `mission.yaml`; waiting-on-others updated (`ROS_DOMAIN_ID` 9 agreed in SPEC; final cell owned by mission_nav).
  - Config and code: `room_turn_rad` (2 pi) replaced by `cell_turn_rad` (0) and `cell_reach_m` (0.25) in `mission_nav.yaml` and the exploration stub; `expected_run_s` 600 -> 360 (booklet p. 4).
- Gate changes (owner-requested; Anton's list forwarded by Luke asked for the P3 gate update): P3 HUMAN "enters and turns in every room" becomes "passes within about 0.25 m of every cell centre in the mock arena; does not leave through an opening in the outer wall" (SPEC 7.3 now sets no turn by default). Added P3 AUTO tests for cell indexing, cell coverage and the `map -> arena` transform. P6 HUMAN "reaches the finish area (method TODO(both))" becomes "finds and stops in the final cell without passing through its opening". P1 gate unchanged.
- Environment: this is a new machine set up from the 2026-11-15 handover. The `lab_walk` bag is not present (`~/bags/` empty) and git had no author identity (commits use the identity of earlier commits, not saved to config). Clean build (`build/`, `install/`, `log/` removed) because shared messages changed.
- Tests (on the rebased branch, `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77`): `colcon test` for the five mission_nav packages: 55 tests, 53 pass, 2 fail: `test_p1_bag_replay` and `test_p1_pause` stop with "Launch stopped before the active tests finished" because the bag is missing. The same two tests fail the same way on the pre-rebase `HEAD` without the local edits, so this is the missing bag, not the change. A missing bag is not a pass.
- Open: copy the `lab_walk` bag to `~/bags/lite3_20261111_113315/` and re-run all P1 AUTO gate tests on the rebased branch; the bag tests should report a skip rather than a launch failure when the bag is missing (small test fix, TODO(mission_nav)); P1 still needs G3 and G4; `livox_frame` and robot topic types now verified in SPEC 3 and 6 from perception's bag `lite3_20261111_113754`; front camera HFOV is 69.6 deg (SPEC 3), not 90.

## 2026-11-17 | P1 | AUTO tests re-run on the rebased branch with the bag
- By: Claude Code (agent)
- Commit tested: `08bfee2` on `mission_nav/p1-slam` (rebased onto `origin/main` `d70c814`, booklet v5.1 contract; clean build earlier today), `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77`
- Environment: `lab_walk` bag copied by Luke and extracted to `~/bags/lite3_20261111_113315/` (`ros2 bag info`: 250.1 s, 69 195 messages; `/livox/points`, `/leg_odom2`, `/imu/data`, `/tf_static` present)
- Tests: `colcon test` for the five mission_nav packages: 55 tests, 0 errors, 0 failures, 0 skipped. Includes G1 bag replay (`test_p1_bag_replay`, 256 s) and G9 pause (`test_p1_pause`, 126 s), G6, G7, the bridge robustness tests and the contract QoS test at `/reports` depth 20.
- Open: P1 gate still needs G3 (NUC compute) and G4 (odometry choice) on the robot; owner confirmation of the P3/P6 gate wording changed in the previous entry; bag tests should skip rather than fail when the bag is missing (TODO(mission_nav))

## 2026-11-17 | P3 prep | Simulator fixed and re-run for booklet v5.1 cells and a 360 s run
- By: Claude Code (agent), on Luke's request ("some points don't match the robot's behaviour, e.g. turning taking 100 s; discuss how it was derived, re-run with 1.02 m cells and 360 s")
- Changed: `tools/navsim/` (`arena.py` settable cell pitch, grid size and terrain count, cell grid recorded; `mission.py` executor follows the path at the set speed, `known_grid`, `pass_centres`, `cells_passed_frac` and `nav_points_v51` metrics, cell-attempt fix; `run.py` `cells51` study); `research/NAVSIM_FINDINGS.md` new top section; `research/results/cells51/`
- Why: two bugs made the 15 Nov times too slow: the executor moved at most one 0.05-0.1 m waypoint per 0.5 s step (speed capped at 0.1-0.2 m/s whatever `speed_mps` said), and periodic replans counted as cell attempts, dropping far cells. The "100 s of turning" was the total of 8 turns at an assumed 0.5 rad/s, not one turn. Real rates from `/leg_odom2` in the `lab_walk` bag: walking 90th percentile 0.32 m/s (max 1.08), turning in place median 0.49 rad/s (90th percentile 0.93).
- Results (30 arenas per row, 600 runs, 0 wall crossings): SPEC 7.3 cell coverage (pass within 0.25 m of every cell centre) takes 300-370 s on a small arena of about 32 open cells and 650-890 s on a large one of about 90; on the large arena, pursuing it within 360 s drops completion to 17-50 % against 67-97 % for lidar frontiers. Walking speed is the strongest lever; the centre turn no longer matters.
- Tests: `ament_flake8` on the three changed files: clean; 600 simulated missions in about 7 minutes
- Open: SPEC 7.3 cell-coverage wording and the P3 HUMAN gate depend on the real arena size (TBC); measure the walking speed Nav2 can hold in 1 m cells; simulator still assumes two-cell stairs and a perception-recognised Drone Launch Area (SPEC now: one-cell stairs, mission_nav detects the opening)

## 2026-11-17 | P3 prep | Simulation for an arena of under 20 cells
- By: Claude Code (agent), on Luke's statement that the real arena will be small, with under 20 cells in total (owner assumption; final dimensions TBC by the organisers, booklet K3)
- Changed: `tools/navsim/arena.py` (small grids: stairs column clamped so cells exist on both sides; start falls back to the farthest start-zone cell; failed layouts retried; curtain falls back to the far zone, then to any pair of unfurnished cells other than the start and the final cell; arenas of 10+ columns unchanged, checked on seed 100); `run.py` `tiny` arena (4-5 x 3-4 cells); `NAVSIM_FINDINGS.md` finding 0; `results/cells51/` now 900 runs
- Why: the earlier sizes (about 32 and 90 open cells) were larger than the expected arena. A first tiny run showed furniture hits in one arena because the curtain fallback put the push exit inside a furnished cell; fixed by excluding furnished cells.
- Results (30 arenas per row, 7-18 open cells, 0 wall crossings in all 900 runs): passing within 0.25 m of every reachable cell centre takes 148-175 s at 0.3 m/s with 100 % completion, against 101 s for lidar frontiers (97 % completion, 59 % of centres, 85 % of rooms seen). Full coverage raises rooms seen to 96-98 % and navigation points from 54 to 59-60. SPEC 7.3 cell coverage and the P3 HUMAN gate wording stand as agreed.
- Tests: `ament_flake8` on `arena.py`, `mission.py`, `run.py`: clean; 300 tiny-arena missions
- Open: confirm the arena size in the practice arena (23-26 Nov); simulator still assumes two-cell stairs and a perception-recognised Drone Launch Area

## 2026-11-17 | P3 prep | Owner assumption: arena of under 20 cells
- By: Luke (stated in session; recorded by Claude Code)
- Changed: spec 2.6 (arena-size assumption and its consequence for coverage)
- Why: on an arena of under 20 cells the simulator (`navsim-research` `cdc9ba8`) passes every reachable cell centre in about 150-175 s of the 360 s run, so SPEC 7.3 cell coverage and the P3 HUMAN gate wording changed earlier today stand. Planned P3 exploration: lidar frontiers plus explicit cell-centre goals, no centre turn.
- Tests: none (documentation)
- Open: confirm the arena size in the practice arena (23-26 Nov); revisit SPEC 7.3 with perception only if the arena has more than about 40 open cells

## 2026-11-17 | P1 | Rebased onto main 07b97f1; bag-test skip fix; coverage wording aligned
- By: Claude Code (agent), on Luke's instruction
- Changed:
  - Rebased `mission_nav/p1-slam` onto `origin/main` `07b97f1` (shared SPEC 7.3 cell-coverage change `8faf1a8`, perception commits, `.gitignore`/AGENTS model-weights rule). Clean rebase; no mission_nav file changed. No `lite3_interfaces`/`lite3_bringup` change, so incremental build.
  - `test_p1_bag_replay.py`, `test_p1_pause.py`: `pytest.mark.skipif(not BAG_PRESENT)` on the launch description, so a missing bag reports as skipped instead of failing at launch (`2244f4f`). Rejected: keeping the launch alive with a placeholder process; launch_testing then reported the in-test skip as a pass ("0 skipped"), which would hide a missing bag. Pass criteria unchanged; a skip is still not a pass.
  - Spec 2.6 coverage line and the P3 HUMAN gate aligned with the SPEC 7.3 wording agreed on 2026-11-17: every enterable cell, within about 0.25 m of a free centre or at the free point nearest a blocked centre, never a grid position outside the layout (`c84332e`). Owner-approved in session (AGENTS.md 4.4).
  - Owner confirmed in session the P3 and P6 gate wording changed for booklet v5.1 in the entry "Booklet v5.1 contract adopted" above.
- Tests (working tree of `c84332e` minus the spec-only commit, i.e. code of `2244f4f`; `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77`, bag at `~/bags/lite3_20261111_113315/`): build of the five packages without warnings; `colcon test` for the five packages: 55 tests, 0 errors, 0 failures, 0 skipped (G1, G5, G6, G7, G9 and the bridge robustness tests). G8: `ros2 service type /slam_toolbox/pause_new_measurements` with `mission_nav.launch.py` running returned `slam_toolbox/srv/Pause`. Without the bag (`LITE3_LAB_WALK_BAG=/nonexistent`) the two bag tests report 2 skipped.
- Open: slam_toolbox still does not exit promptly on SIGINT when the launch is stopped from outside (seen during G8; plan risk, not covered by a gate test)

## 2026-11-17 | P1 | AUTO gate passed; G3 and G4 deferred by owner override; merge approved
- By: Luke (decisions in session); recorded by Claude Code (agent)
- Changed: none (record of decisions)
- Why: G3 (NUC compute) and G4 (odometry choice) need the robot. P1 never commands motion and every AUTO gate test passes, so Luke approved merging P1 before G3/G4 (AGENTS.md 4.3/4.4 override). Luke also approved that G3, when run, passes on mission_nav's own numbers (mission_nav < 1.5 GB, total RAM under about 5 GB) because perception has no real model on the NUC yet; the combined check moves to perception's NUC benchmark and P6.
- Gate status: G1 PASS, G2 PASS (Luke, 2026-11-15), G5-G9 PASS (previous entry). G3 DEFERRED, G4 DEFERRED (candidate (a) stands from G2; G4 is logged with the G3 numbers).
- Tests: as in the previous entry
- Open: G3 must run before any P2 HUMAN test on the robot (it also checks live that nothing publishes `odom -> base_link`, topic rates and the slam_toolbox version on the NUC); tape-measure the lidar height; then log G4 and `GATE P1 PASSED`
