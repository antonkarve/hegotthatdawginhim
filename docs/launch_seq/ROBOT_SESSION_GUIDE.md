# launch_seq robot session guide

For WS, at the robot. Covers: pull `main` on the robot, build, run the AUTO tests, start the stack and launch_seq, run the HUMAN tests (plan P2, appendix B-E), and save everything to log files. Every command block can be pasted as it is. The only placeholder is `ROBOT=` in step 9.

All logs go to `~/launch_seq_logs/<date>/` on the robot, and bags to `~/launch_seq_bags/`. At the end, copy both to the laptop (step 9).

## Safety, for every step

- Remote in hand. The robot stands on the launch box. Nobody within 1 m.
- `rr stop`, or the dashboard STOP, ends any test at once. The remote always overrides.
- launch_seq only turns the robot on the spot. If it ever walks, stop the test and note it.

## 0. Terminals

You need four terminals on the robot (ssh is fine):

| Terminal | Runs |
|---|---|
| T1 | git, build, AUTO tests, then `rr` commands |
| T2 | launch_seq (stays running) |
| T3 | checks and recording |
| T4 | live status, saved to a log |

**Paste this into every terminal first**, and again in any new one:

```bash
cd ~/hegotthatdawginhim
source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export ROS_DOMAIN_ID=9
unset ROS_LOCALHOST_ONLY
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/mission_nav/tools/fastdds_robot.xml
alias rr=$PWD/src/mission_nav/tools/run_robot.sh
export LS_LOG=~/launch_seq_logs/$(date +%Y%m%d)
mkdir -p "$LS_LOG" ~/launch_seq_bags
lsrec() {
  ros2 bag record -o ~/launch_seq_bags/"$1" \
    /camera/color/image_raw/compressed /imu/data /mission/state \
    /launch_seq/status /launch_seq/cmd_vel /launch_seq/debug/image/compressed \
    /cmd_vel/launch /cmd_vel /tf /tf_static
}
echo "logs: $LS_LOG"
```

`lsrec <name>` records one test, and Ctrl+C stops it. `rr rec` does not record the camera or the launch_seq topics, so use `lsrec` instead.

## 1. Pull `main` (T1)

The robot workspace is shared. **Tell Luke and Anton before you pull**: it changes the code they run too.

```bash
git status --short
git branch --show-current
```

Stop here if `git status --short` lists any modified file (a line starting with ` M`, `M `, `A ` or `D `). Ask the person who changed it, or send me the output. Untracked files (`??`) are fine.

```bash
git fetch origin
git checkout main
git pull --ff-only origin main 2>&1 | tee "$LS_LOG/01_pull.log"
git log -3 --oneline | tee -a "$LS_LOG/01_pull.log"
```

The `git log` line must show `d136168` or a later commit. If `git pull --ff-only` refuses, stop and send me `01_pull.log`.

## 2. Build (T1)

Build the whole workspace, so `rr` runs the same `main` as launch_seq:

```bash
colcon build --symlink-install --parallel-workers 2 2>&1 | tee "$LS_LOG/02_build.log"
tail -5 "$LS_LOG/02_build.log"
source install/setup.bash
```

It must end with `Summary: N packages finished` and no `Failed`. If the build fails, stop and send me `02_build.log`. Don't delete `build/` or `install/` without asking Luke.

## 3. AUTO tests (T1, robot stack down)

Run these before `rr up`, while the robot is lying down or idle. They run in a private, localhost-only ROS domain (77), so they cannot reach the robot.

```bash
rr status 2>&1 | tail -3
```

If the stack is already running, either `rr down` (after agreeing with Luke) or skip to step 4 and run this step after the session.

```bash
(
  unset FASTRTPS_DEFAULT_PROFILES_FILE
  export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
  colcon test --packages-select lite3_launch_seq --event-handlers console_cohesion+
  colcon test-result --verbose --test-result-base build/lite3_launch_seq
) 2>&1 | tee "$LS_LOG/03_auto_tests.log"
grep -E "^Summary|failure|error:" "$LS_LOG/03_auto_tests.log" | tail -5
```

- **Takes:** about 2.5 minutes on the laptop; expect longer on the robot.
- **Expect:** `Summary: 223 tests, 0 errors, 0 failures, 0 skipped`. On the robot, 2026-11-26: exactly that, in 2 min 17 s.
- **Two known failures** (laptop run on 2026-11-26, being looked at). Note them and carry on:
  - `test_sphere.py::test_detector_time`: the sphere detector is slower than 50 ms on this CPU. That detector is not used; the colour detector is.
  - `test_closed_loop ... test_a1_aligns_from_each_side ... ball not centred`: the simulated ball ended 12.03 px from centre against a 12 px limit, after ALIGNED.
- **Any other failure:** note the test name and carry on with the session, unless it is in `test_aligner`, `test_balloon` or `test_align_node`: then send me the log before step 7. Send me `03_auto_tests.log` in any case.

## 4. Start the stack and launch_seq

T1:

```bash
rr up 2>&1 | tee "$LS_LOG/04_rr_up.log"
```

Wait until it reports the stack ready and the robot standing.

T2, which stays running for the whole session:

```bash
ros2 launch lite3_launch_seq launch_seq.launch.py 2>&1 | tee "$LS_LOG/05_launch_seq_node.log"
```

T4, live status saved for the whole session:

```bash
ros2 topic echo /launch_seq/status 2>&1 | tee "$LS_LOG/06_status_live.log"
```

## 5. Checks before any test (T3)

```bash
{
  echo "== $(date) git: $(git log -1 --oneline)"
  echo "== launch_seq status (expect status: 0)"
  timeout 5 ros2 topic echo --once /launch_seq/status
  echo "== mission state"
  timeout 5 ros2 topic echo --once /mission/state
  echo "== camera rate, compressed (expect about 25-30 Hz)"
  timeout 8 ros2 topic hz /camera/color/image_raw/compressed
  echo "== IMU rate (expect about 200 Hz)"
  timeout 6 ros2 topic hz /imu/data
  echo "== raw camera readers (expect 0)"
  ros2 topic info /camera/color/image_raw | grep Subscription
} 2>&1 | tee "$LS_LOG/07_checks.log"
```

| Check | Pass |
|---|---|
| launch_seq status | `status: 0` (IDLE) |
| camera rate | `average rate` about 25-30 |
| IMU rate | `average rate` about 200 |
| raw camera readers | `Subscription count: 0` |

**Never read or record the raw camera (`/camera/color/image_raw`) or the depth topics.** Their data crosses the link from the robot's motion board: on 2026-11-26 one raw-image reader dropped the IMU from 200 Hz to 2 Hz. If the IMU is far below 200 Hz, stop and tell me before any test.

**Gyro reacts.** Run `rr manual-mode` in T1 first. Then, in T3, run the following and turn the robot a little with the remote while it runs:

```bash
timeout 15 ros2 topic echo /imu/data --field angular_velocity.z 2>&1 | tee "$LS_LOG/08_gyro_reacts.log"
```

It passes if the value is clearly nonzero while turning and near 0 when still.

## 6. Notes file

Write down what you see during each test here: angles, times, anything odd.

```bash
cat >> "$LS_LOG/notes.txt" <<'EOF'
launch_seq robot session notes
operator: WS
ball colour and light state:
P1-H1 / P2-H4: angle actually reached in the gyro step (deg):
P2-H1 runs (bag, start angle, time to ALIGNED or FAILED reason, robot visibly nudged yes/no):
P2-H2 (bag, result, did the robot move):
P2-H3 (bag, IDLE quickly yes/no, robot followed remote only yes/no):
anything odd:
EOF
nano "$LS_LOG/notes.txt"
```

## 7. HUMAN tests

Floor marks first. Using tape, mark three lines from the centre of the launch box: the line to the ball (0 deg), and lines 30 deg left and 30 deg right of it.

### B. P1-H1 camera recording, with the P2-H4 gyro check (no launch_seq motion)

T1:

```bash
rr manual-mode
```

T3:

```bash
lsrec sphere_A_$(date +%m%d)
```

With the remote:
1. Face the ball (0 mark) and hold 5 s.
2. Turn slowly to the 30-left mark and hold 3 s; then to the 30-right mark and hold 3 s; then back to centre.
3. **Gyro check:** turn exactly 90 deg left (tape mark or a wall line), hold 3 s, return to 0. Write the angle reached in `notes.txt`.
4. Turn away until the ball is out of view, hold 10 s, then come back.
5. If you can, switch the ball's light off for 10 s, then on again.

Ctrl+C in T3. Then repeat from a spot 0.3 m to one side of the box centre:

```bash
lsrec sphere_B_$(date +%m%d)
```

Pass:
- **P1-H1:** the ball is in view across +-30 deg, and there are stretches without it.
- **P2-H4:** the gyro yaw is within 5 deg of the angle you wrote down. Step 8 computes it.

### C. P2-H1 alignment from -30, 0 and +30 deg

For each start, use the names `m30`, `0` and `p30`, and `_1` / `_2` if you repeat a start. Example for -30, where the ball is 30 deg to the robot's right.

T1:

```bash
rr manual-mode
```

With the remote, turn to the start mark and stand still. Then T3:

```bash
lsrec p2_h1_m30_1
```

T1:

```bash
rr auto-mode
rr launch-align; date +%T | tee -a "$LS_LOG/notes.txt"
```

Watch T4: SEARCHING, then ALIGNING (it turns, then makes short nudges with pauses), then ALIGNED. Once it shows ALIGNED, or after 35 s if it does not, run in T1:

```bash
rr stop
```

Ctrl+C in T3. Repeat with `p2_h1_0_1` and `p2_h1_p30_1`.

Pass, for each run:
- ALIGNED within 15 s of `launch-align`;
- `error_px` in the ALIGNED message within 12;
- the feet stay on the box.

**Watch:** if T4 says `nudging` but the robot doesn't move, write it in the notes. It means the robot ignores 0.18 rad/s, and I will raise `pulse_w` and `min_w`.

### D. P2-H2 no ball visible at entry

Hide the ball from launch_seq: switch its light off, or turn the robot about 60 deg away from it.

T3:

```bash
lsrec p2_h2_$(date +%m%d)
```

T1:

```bash
rr auto-mode
rr launch-align; date +%T | tee -a "$LS_LOG/notes.txt"
```

Wait 35 s without touching anything. Then in T1:

```bash
rr stop
```

Ctrl+C in T3.

Pass:
- SEARCHING the whole time;
- the robot never turns;
- FAILED with `not aligned within 30 s` at 30 s (+-1 s).

### E. P2-H3 teleop takeover during alignment

Start as in C, from the +30 mark, recording with:

```bash
lsrec p2_h3_$(date +%m%d)
```

Then:

```bash
rr auto-mode
rr launch-align
```

While T4 shows ALIGNING and the robot is turning, run in T1:

```bash
rr manual; date +%T | tee -a "$LS_LOG/notes.txt"
```

Drive a little with the remote. Ctrl+C in T3, then in T1:

```bash
rr auto-mode
```

Pass:
- T4 shows IDLE within 0.5 s of `rr manual`;
- the robot follows the remote only.

## 8. Session report on the robot (T3)

```bash
python3 src/launch_seq/lite3_launch_seq/tools/session_report.py ~/launch_seq_bags/*/ 2>&1 | tee "$LS_LOG/09_session_report.log"
```

For each bag, the report shows topic rates, gyro yaw and still holds (the P2-H4 angle), each alignment attempt (result, time, `error_px`, nudges), and how often the robot followed the turn commands.

If `robot turned in` is low, or `median delay` is long, write it in the notes.

## 9. Finish and copy to the laptop

On the robot:
- Ctrl+C in T2 (launch_seq) and in T4.
- Then, in T1, once nobody else needs the stack:

```bash
rr down
ls -la "$LS_LOG" ~/launch_seq_bags
```

On the laptop. Set `ROBOT` to the robot's ssh login (user@address) first:

```bash
ROBOT=user@robot-address
mkdir -p ~/sphere_data
scp -r "$ROBOT":launch_seq_bags ~/sphere_data/
scp -r "$ROBOT":launch_seq_logs ~/sphere_data/
```

Then tell me. I will check every log, run the bag evaluation, make the overlay video, log the results in the history, and make any config fixes on `launch_seq/robot-tuning`.

## If something goes wrong

| Problem | Do |
|---|---|
| Robot walks, or turns the wrong way | `rr stop` or the remote; note it; stop the test |
| `rr launch-align` and nothing happens | Check T2 is running and T4 shows the status changing; after teleop, run `rr auto-mode` first |
| T4 stays SEARCHING with the ball in view | Note the ball's colour and light; keep the bag, so the thresholds can be tuned from it |
| `nudging` with no motion | Note it, as in C |
| Build or pull fails | Stop; send me `01_pull.log` / `02_build.log` |
| Need to take launch_seq out | Just don't start T2; the rest of the stack is unaffected |
| `rr manual-mode` / `rr auto-mode` stops after `alias: lite3_...` and Ctrl+C does nothing | The mode was already sent. In another terminal on the robot: `pkill -KILL -f "bash -ic lite3_"; pkill -f "topic pub /simple_cmd"`. See `proposals/2026-11-26_rr_mode_hang/README.md` |
| Typed several commands in a row | Type each `rr` command alone and wait for the prompt: typed-ahead commands run later, unexpectedly |
