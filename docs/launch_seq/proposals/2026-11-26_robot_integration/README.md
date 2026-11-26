# launch_seq: robot integration requests for mission_nav and perception (2026-11-26, evening)

From: launch_seq (WS). To: mission_nav (Luke), perception (Anton), and the coding agents working for them.

Read after `docs/launch_seq/proposals/2026-11-26_launch_align_by_command/README.md`. That note is done: the contract change is applied on `main` (`5fa0bc9`).

This note lists what launch_seq needs from each section for tomorrow's run, with exact text where a file change is proposed. Nothing here changes a shared file. **Per AGENTS.md 3, each owner decides and edits their own files.**

## 1. Where launch_seq stands

- **Code:** branch `origin/launch_seq/sphere-detector`, package `src/launch_seq/lite3_launch_seq/`. Not on `main` yet. Merge after WS's robot session today (P2 HUMAN tests), or by WS's logged override before the freeze.
- **Target:** a glowing blue ball, 1.2 m across, about 20 m from the launch box.
- **Default detector:** colour (`detector_backend: colour`), about 1 ms per frame on the dev laptop. Held-out arena clips: ball found in 118/118 and 122/123 frames, 0 false alarms in 253 ball-free frames.
- **Backup detector:** a one-class YOLO11n (`detector_backend: yolo`, about 29 ms per frame). Compiled only on entering LAUNCH_ALIGN, released on leaving.
- **Controller** (launch_seq spec section 5, changed today):
  - far from the target (more than 60 px), a proportional turn, at most 0.3 rad/s;
  - near it, nudges: one pulse at 0.18 rad/s lasting at most 0.5 s, then zero for at least 0.6 s until a fresh frame is judged.
  - SPEC 7.3 limits are unchanged: `angular.z` only, at most 0.3 rad/s, at most 60 deg from the heading at entry, zero when the target is not seen, at most 30 s.
- **Rehearsed on a laptop through mission_nav's gate and mux, unchanged** (`locomotion_manager_node` and `twist_mux` from `main`, robot output redirected to a test topic, simulated robot):
  - aligned from -30, +8 and +30 deg;
  - hidden ball: still, FAILED at 30 s;
  - leaving LAUNCH_ALIGN: robot output zero within 0.5 s;
  - yaw limit held.
  - A 108-case sweep (robot delay 0.1-0.4 s, smallest rate followed 0.05-0.15 rad/s, gyro bias, ball size) all aligned.
- **Not yet run on the robot.**

## 2. For mission_nav (Luke)

### 2.1 Start launch_seq with the robot stack (needed for tomorrow)

**Problem.** Nothing starts launch_seq on the robot: not `lite3_bringup` (shared), not `run_robot.sh`. If it is not running, `rr launch-align` enters LAUNCH_ALIGN and nothing turns the robot. It also has to share `rr`'s environment: `ROS_DOMAIN_ID` 9 and the Fast DDS profile `src/mission_nav/tools/fastdds_robot.xml`.

**Proposed.** `run_robot.sh` (mission_nav's file; your choice) starts it in `up`, next to `mission_nav.launch.py`, and stops it in `down`. Sketch, in the style of the perception subcommand:

```bash
LSPID=$LOGS/launch_seq.pid
# in up(), after the stack is ready:
setsid nohup ros2 launch lite3_launch_seq launch_seq.launch.py \
  > "$LOGS/launch_seq_$stamp.log" 2>&1 < /dev/null &
echo $! > "$LSPID"
# in down(): stop $LSPID as the other pids are stopped
```

Alternatives are a separate `rr launch-seq up|down`, or the operator running `ros2 launch lite3_launch_seq launch_seq.launch.py` by hand with the same environment (WS's test procedure does this for now).

Notes:
- launch_seq idles at near zero CPU until LAUNCH_ALIGN.
- If the package is not built (`lite3_launch_seq` not found), `up` should warn, not fail.

### 2.2 Record launch_seq in `rr rec` (useful)

`rr rec` does not record launch_seq's topics or the front camera. **Proposed:** add
`/launch_seq/status /launch_seq/cmd_vel /cmd_vel/launch`. Optionally add `/camera/color/image_raw/compressed`, which is large, so perhaps only during LAUNCH_ALIGN, or let WS record it separately.

### 2.3 What launch_seq's tests rely on in mission_nav's code (please tell WS before changing)

`test/test_closed_loop.py` and `test/test_closed_loop_yaw_limit.py` in launch_seq run your nodes with their shipped config. They rely on:

- **`lite3_locomotion` `config/locomotion.yaml`:** `launch_cmd_topic` `/launch_seq/cmd_vel`, `launch_mux_topic` `/cmd_vel/launch`, `launch_max_angular_rps` 0.3. The test overrides `robot_output_enabled` (true), `robot_cmd_topic` and `gait_cmd_topic`, as your `test_launch_gate.py` does.
- **`config/twist_mux.yaml`:** source `launch` (priority 20, timeout 0.5 s) and the lock `pause` on `/mission_nav/pause` (`std_msgs/Bool`, timeout 3 s). The test publishes `false` every 0.5 s.
- **The gate's behaviour:** `angular.z` only, passed only in LAUNCH_ALIGN; one zero on leaving.

A rename or a change in these breaks launch_seq's tests, not yours. Please mention it to WS.

### 2.4 What the mux will see from launch_seq

- `/launch_seq/cmd_vel` at 20 Hz throughout LAUNCH_ALIGN while SEARCHING or ALIGNING. Zeros are published, not silence, so the mux timeout is not what stops the robot.
- After ALIGNED or FAILED: 0.5 s of zeros, then silence, which is where the 0.5 s mux timeout applies.
- Nudges near the target alternate 0.18 rad/s (at most 0.5 s) with zeros (at least 0.6 s).

**Question:** do you know the smallest yaw rate the Lite 3 actually follows, or its delay from `/cmd_vel` to turning? launch_seq assumes 0.18 rad/s is followed. If the robot ignores it, `pulse_w` and `min_w` in `config/launch_seq.yaml` go up. WS measures it today with `tools/session_report.py`.

## 3. For perception (Anton)

### 3.1 Dashboard

- **LAUNCH ALIGN button:** `rr launch-align` (`/mission_nav/launch_align`), as in your proposal section 7. After teleop the robot needs `rr auto-mode` first, or it ignores the mux.
- **Next to it, `/launch_seq/status`** (`lite3_interfaces/LaunchStatus`; reliable, transient local, depth 1):

  | status | name | meaning |
  |---|---|---|
  | 0 | IDLE | not in LAUNCH_ALIGN |
  | 1 | SEARCHING | ball not seen, robot still |
  | 2 | ALIGNING | ball seen, turning |
  | 3 | ALIGNED | latched; the cue to launch |
  | 4 | FAILED | latched; see `reason` |

  `reason` text you may see: `target not detected`, `turning`, `nudging`, `settling`, `centred, holding`, `centred within 12 px for 1.0 s`, `at yaw limit margin`, `not aligned within 30 s`, `yaw limit 60 deg reached`, `camera or IMU input stale`, `heading unknown (no IMU yet)`, `not in STATE_LAUNCH_ALIGN`.

  `error_px` is NaN when the ball is not seen.
- **Also, the debug image `/launch_seq/debug/image/compressed`:** JPEG, 320 px wide, 2 Hz, only in LAUNCH_ALIGN. **Sensor-data QoS (best effort):** subscribe with `qos_profile_sensor_data`, or nothing arrives.
- **Marking the button:** your proposal marks it when nothing has arrived on `/launch_seq/status`. That correctly shows launch_seq not running (see 2.1).

### 3.2 Perception's detector in LAUNCH_ALIGN

Not needed with launch_seq's colour detector (about 1 ms per frame). Only if WS switches to the YOLO backup (about 29 ms per frame) might it help for perception's detector to idle in LAUNCH_ALIGN. No request now.

## 4. Checklist for tomorrow

| Item | Owner | State |
|---|---|---|
| launch_seq merged to `main` | WS | after today's robot session |
| launch_seq started on the robot (2.1) | Luke, or the operator by hand | open |
| Dashboard LAUNCH ALIGN button with status and debug image (3.1) | Anton | open |
| Contract: LAUNCH_ALIGN only by command | all | done (`5fa0bc9`) |
| Robot follows 0.18 rad/s; gyro reports turning | WS (robot session) | today |
