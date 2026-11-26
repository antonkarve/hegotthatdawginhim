# Plan P2: closed-loop alignment, rehearsed without the robot, then on the robot

Status: approved by WS 2026-11-26 ("yes approve p2 plan"); T1-T5 done, P2-A1..A5 pass (laptop); HUMAN tests (appendix) waiting for the robot.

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

## Appendix: HUMAN test procedures (T5)

For WS, on the robot. Each test says what to set up, what to do, what counts as a pass and what to send back. **Safety for every test:**
- Remote in hand, robot standing on the launch box, nobody within 1 m of it.
- `rr stop` (or the dashboard STOP) ends any test at once.
- launch_seq only ever turns the robot on the spot. If you see it walk, stop and tell me.

### A. Setup (once per session)

Code to test: `main`, commit `d136168` or later. Step-by-step commands with log files: `docs/launch_seq/ROBOT_SESSION_GUIDE.md` (it supersedes the setup commands below).

On the robot computer, in the workspace root:

```bash
git fetch origin && git checkout launch_seq/sphere-detector && git pull
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_launch_seq
source install/setup.bash
export ROS_DOMAIN_ID=9
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/mission_nav/tools/fastdds_robot.xml   # same as rr's stack
alias rr=$PWD/src/mission_nav/tools/run_robot.sh
rr up                                   # mission_nav's stack; robot stands up
```

In a second terminal (same `source`, `export` and `alias` lines), start launch_seq and leave it running:

```bash
ros2 launch lite3_launch_seq launch_seq.launch.py
```

Checks before any test:

| Check | Command | Expect |
|---|---|---|
| launch_seq up | `ros2 topic echo --once /launch_seq/status` | `status: 0` (IDLE) |
| Camera | `ros2 topic hz /camera/color/image_raw` | about 15-30 Hz |
| Compressed camera for bags | `ros2 topic list \| grep color/image_raw/compressed` | listed. If not, record `/camera/color/image_raw` instead (large: keep bags short) |
| Gyro reacts | `ros2 topic echo /imu/data --field angular_velocity.z` while turning the robot a little with the remote | clearly nonzero while turning, near 0 when still |

On the laptop (domain 9), show the status and what launch_seq sees:

```bash
ros2 topic echo /launch_seq/status
ros2 run rqt_image_view rqt_image_view /launch_seq/debug/image/compressed   # only during alignment
```

**Recording.** `rr rec` does not record the camera or launch_seq topics; use this, with `<name>` given in each test:

```bash
mkdir -p ~/launch_seq_bags
ros2 bag record -o ~/launch_seq_bags/<name> \
  /camera/color/image_raw/compressed /imu/data /mission/state \
  /launch_seq/status /launch_seq/cmd_vel /launch_seq/debug/image/compressed \
  /cmd_vel/launch /cmd_vel /tf /tf_static
```

Ctrl+C stops it. **Floor marks:** with tape, mark on the floor in front of the robot the line to the ball (0 deg) and lines at 30 deg left and right of it, from the centre of the launch box. They are used to set up the start angles.

### B. P1-H1: robot camera recording (no launch_seq motion), with P2-H4 gyro check

Purpose: the ball's real size and colour in the robot camera (tunes and gates the detector, P1-A1), and whether `/imu/data` measures turning (P2-H4).

Steps:
1. Ball blue and lit. Robot on the launch box facing the ball (0 deg mark). `rr manual-mode` so you can turn it with the remote.
2. Start recording, `<name>` = `sphere_A_<MMDD>`.
3. Hold still 5 s. Turn slowly (about 10 deg/s) to the 30 deg-left mark, hold 3 s, back past centre to the 30 deg-right mark, hold 3 s, back to centre.
4. **Gyro check:** from the 0 deg mark, turn to exactly 90 deg left (a tape mark or a wall line), hold 3 s, back to 0. Write down the angle you actually reached.
5. Turn away until the ball is out of view, hold 10 s, back to the ball.
6. If you can, switch the ball's light off for 10 s, then on.
7. Stop recording. Repeat steps 2-5 as `sphere_B_<MMDD>` from a spot 0.3 m to one side of the box centre.
8. `rr auto-mode` when done.

Pass:
- **P1-H1:** both bags hold the ball in view across +-30 deg and stretches without it.
- **P2-H4:** the gyro check passes if the integrated `/imu/data` yaw is within 5 deg of the angle you wrote down. I compute it from the bag.

Send me: bag names, the angle reached in step 4, the light state, anything odd.

### C. P2-H1: alignment from -30, 0 and +30 deg

Steps (one run per start angle; twice each if time allows):
1. Start recording, `<name>` = `p2_h1_<angle>_<n>`, e.g. `p2_h1_m30_1`.
2. With the remote (manual mode), turn the robot to the start mark:
   - **-30:** the ball is 30 deg to the robot's right;
   - **0:** facing the ball;
   - **+30:** the ball is 30 deg to its left.

   Let it stand still.
3. `rr auto-mode`, then `rr launch-align` (or the dashboard button). Note the time.
4. Watch the status:
   - SEARCHING, briefly;
   - ALIGNING: it turns, then near the ball makes short nudges with pauses;
   - ALIGNED.
5. `rr stop` once ALIGNED (or after 35 s if it is not). Stop recording.

Pass, each run:
- ALIGNED within 15 s of `launch-align`;
- `error_px` in the ALIGNED message within 12;
- the feet stay on the box, with no walking.

Send me: bag names; per run, the time to ALIGNED or the FAILED reason.

**Watch especially:** if the status says `nudging` but the robot does not move, the robot ignores 0.18 rad/s. Tell me: `pulse_w` and `min_w` go up in the config.

### D. P2-H2: no ball visible at entry

Steps:
1. Record `p2_h2_<MMDD>`.
2. Make the ball invisible to launch_seq: switch its light off (an unlit white ball is not blue), or turn the robot about 60 deg away from it.
3. `rr auto-mode`, `rr launch-align`, and wait 35 s without touching anything.
4. `rr stop`, stop recording.

Pass: status SEARCHING the whole time; the robot does not turn; FAILED with `not aligned within 30 s` at 30 s (+-1 s).

### E. P2-H3: teleop takeover during alignment

Steps:
1. Record `p2_h3_<MMDD>`.
2. Start as in C from the +30 mark.
3. While the status is ALIGNING and the robot is turning, run `rr manual` and drive a little with the remote.

Pass:
- launch_seq reports IDLE within 0.5 s of `rr manual`;
- `/launch_seq/cmd_vel` stops (in the bag);
- the robot follows the remote only.

Afterwards: `rr auto-mode`.

### F. After the session

Copy the bags to the laptop, e.g. `scp -r <robot>:~/launch_seq_bags ~/sphere_data/robot_bags`, and tell me. `python3 tools/session_report.py <bag> ...` (from the package folder) summarises each bag. I will:
- run `tools/bag_eval.py` on `sphere_B` (P1-A1), after labelling;
- check the gyro (P2-H4) and the alignment times and errors;
- make the overlay video for your review (P1-R1);
- log every result in the history with who ran each test and when.
