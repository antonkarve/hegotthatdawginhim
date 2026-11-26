# Plan P2: closed-loop alignment, rehearsed without the robot, then on the robot

Status: approved by WS 2026-11-26 ("yes approve p2 plan"); T1-T4 done, P2-A1..A5 pass (laptop); T5 and the HUMAN tests open.

## Goal and scope

From `SPEC_LAUNCH_SEQ.md` section 9, P2: "closed loop on the robot". Before that, the same loop is rehearsed on the laptop:

- launch_seq's `align_node`;
- mission_nav's turn-command gate and mux (`lite3_locomotion` on `main`, run unchanged);
- a simulated robot that turns by what reaches it and renders the front camera from the owner's arena footage.

This tests the whole chain, its limits and the controller tuning without risk. The robot tests (HUMAN) follow; WS runs them.

Context:
- **Owner, 2026-11-26:** entry to LAUNCH_ALIGN is only by the operator command (`/mission_nav/launch_align`).
- **Ball:** blue, 1.2 m, about 20 m from the launch box; the robot stops within 0.3 m of the box.
- **Default detector:** colour.
- **Out of scope:** the YOLO backend (plan P1-Y), mission_nav's and perception's code, shared files.

## Facts already established

- Mission_nav on `main`: in LAUNCH_ALIGN only, `locomotion_manager_node` republishes `/launch_seq/cmd_vel` as `angular.z` alone (clamped to 0.3 rad/s) on `/cmd_vel/launch`. twist_mux source `launch` has priority 20 and timeout 0.5 s. Its own test `test_launch_gate.py` redirects the robot output to a test topic.
- `twist_mux` is **not installed on this laptop** (`ros2 pkg prefix twist_mux`: not found, 2026-11-26).
- Robot camera: 640 x 480, HFOV 69.6 deg, fx about 460. A 1.2 m ball at 20 m should have radius about 14 px (computed; it measured 27-38 px in phone clips, UNVERIFIED on the robot).

## Tasks

| # | Task | Tests after it |
|---|---|---|
| T1 | Rebase `launch_seq/sphere-detector` onto `origin/main`; build `lite3_launch_seq` and mission_nav's `lite3_locomotion` (used, not changed); clean build if shared paths changed | all launch_seq AUTO tests |
| T2 | `test/sim_robot.py`, test-only (see below) | unit tests: yaw follows the command; the ball moves the right way in the image |
| T3 | `test/test_closed_loop.py`, launch test (P2-A1..A4 below) | P2-A1..A4 |
| T4 | Robustness sweep in the simulation: latency 0.1-0.4 s, smallest rate followed 0.05-0.15 rad/s, gyro bias +-0.5 deg/s, ball radius 14-30 px. If a case fails, tune `kp`, `min_w`, `tolerance_px`, `hold_s` in config, each change logged with the case that motivated it | P2-A1..A4 with the tuned values |
| T5 | HUMAN procedures for P1-H1 (robot-camera recording), P2-H1..H3 and the added P2-H4, written in this plan's appendix, with the commit to test | owner runs them |

`test/sim_robot.py` details:
- **Turning:** it reads the robot output topic and integrates `angular.z` into yaw, with a configurable delay, a smallest rate followed and a gyro bias.
- **IMU:** it publishes `/imu/data` with that yaw rate.
- **Camera:** it publishes `/camera/color/image_raw` (640 x 480, `bgr8`) at 15 Hz, a window into a panorama at the current yaw. The panorama is stitched from the owner's panning clip (`Arena B ball 2.MOV`). If stitching fails, the fallback is the synthetic clutter with the ball cut from a real frame. The ball is scaled to the radius set for the run.

Commit after each task.

## Files

- **Create:** `test/sim_robot.py`, `test/test_closed_loop.py`, `test/fixtures/panorama_*.jpg` (one small JPEG, under 300 KB).
- **Change:** `package.xml` (`test_depend` on `lite3_locomotion` and `twist_mux`); `config/launch_seq.yaml` if T4 tunes; this plan; `HISTORY_LAUNCH_SEQ.md`; spec sections 8 and 9.
- **Not changed:** any shared or other-section file.

## Gate tests

From the spec (HUMAN, ROBOT; WS runs them):

- **P2-H1** Robot at the launch box, started at about -30, 0 and +30 deg from facing the ball; STATE_LAUNCH_ALIGN entered by `rr launch-align` (or the dashboard). Pass: ALIGNED within 15 s each time (target), final abs(`error_px`) at most `tolerance_px`, no translation seen.
- **P2-H2** Ball hidden at entry. Pass: SEARCHING, robot still, FAILED at 30 s.
- **P2-H3** Teleop takeover during ALIGNING. Pass: launch_seq reports IDLE and stops publishing; the robot obeys teleop.

Added here:

- **P2-A1** (AUTO) Closed loop through mission_nav's gate and mux in the simulation, starting at -30, 0 and +30 deg. Pass: ALIGNED within 15 s each; final ball centre within `tolerance_px`; the robot output carries `angular.z` only, at most 0.3 rad/s; total yaw within 60 deg of entry.
- **P2-A2** (AUTO) Ball removed from the panorama. Pass: SEARCHING, zero robot output, FAILED at 30 s.
- **P2-A3** (AUTO) State leaves LAUNCH_ALIGN while ALIGNING. Pass: robot output zero within 0.5 s; launch_seq IDLE and silent.
- **P2-A4** (AUTO, redefined with WS 2026-11-26: a ball at -55 deg is outside the camera's view, about +-32 deg, so it only repeats P2-A2) Yaw limit set to 20 deg for this test, ball at 30 deg. Pass: the robot turns towards it and stops turning outward at the margin; the true yaw never passes 20 deg; it holds still; FAILED by the 30 s limit.
- **P2-A5** (AUTO, added with T4) Sweep without ROS (`test/test_sweep.py`): robot delay 0.1, 0.25, 0.4 s; smallest rate followed 0.05, 0.10, 0.15 rad/s; gyro bias +-0.5 deg/s; ball radius 14 and 30 px; starts at -30, +8, +30 deg (108 cases). Pass: every case ALIGNED within 15 s with the true error within `tolerance_px`.
- **P2-H4** (HUMAN, ROBOT) Gyro check. Turn the robot about 90 deg by teleop with launch_seq running and logging. Pass: integrated `/imu/data` yaw within 5 deg of the turn measured on the floor (tape marks). This settles the spec's UNVERIFIED "does `/imu/data` give the yaw rate while turning".

P1 robot gate, still open: **P1-H1** recording from the robot camera at the launch box, then **P1-A1** `bag_eval.py` on it and **P1-R1** overlay review.

## Facts to verify

- **twist_mux:** installed with apt on the robot and Luke's machine (UNVERIFIED here). It needs `sudo apt install ros-humble-twist-mux` on this laptop: **owner approval needed** (AGENTS.md 5).
- **Gyro:** `/imu/data` yaw rate while turning, and its bias (P2-H4).
- **Smallest rate the robot follows (`min_w`, 0.08, UNVERIFIED):** from P2-H1 logs.
- **Ball radius and colour in the robot camera at the launch box:** from P1-H1.
- **Starting launch_seq on the robot:** not in `lite3_bringup` (shared; open item in the note to perception and mission_nav).

## Risks and open questions

- **Robot access:** P2-H1..H4 need the robot, and the competition is 27 Nov. If the robot is not available, the simulation (P2-A1..A4) is the only evidence; it does not pass P2.
- **The simulation is only as good as its model.** The turning delay and smallest rate are guesses until P2-H1, so T4 sweeps them rather than trusting one value.
- **Dependency on mission_nav:** `test_closed_loop.py` depends on mission_nav's package. A mission_nav change that breaks it is caught by this test, not by theirs; report it to Luke rather than change his code.
- **Rebasing:** T1 rebases a branch that also holds the P0 work (not merged). If incoming changes conflict outside launch_seq, stop and ask (AGENTS.md 8.2).
