# launch_seq handover for the competition run (2026-11-27)

From: launch_seq (WS). To: mission_nav (Luke), perception (Anton), and the coding agents working for them.

This updates `2026-11-27_launch_seq_update/README.md` with today's robot results. Per AGENTS.md 3, each owner decides and edits their own files; nothing here changes theirs.

## 1. State

- **`main` `87b5273`** has all launch_seq fixes. The robot runs it, built. **launch_seq's 234 AUTO tests pass on the robot.**
- **On the robot, launch_seq aligned twice:**
  - ball 9 deg off: ALIGNED in 8.5 s, final error 6 px;
  - ball 37 deg off: ALIGNED in 19.3 s, final error 0.2 px.

  Both turned yaw only, at most 0.3 rad/s, and launch_seq went quiet on leaving.
- **Heading:** now from the IMU **orientation** (`heading_source: orientation`). `angular_velocity.z` integrated to 0.7 deg over an 8.5 deg turn in one run, so the gyro rate is not used.
- **Detector:** launch_seq's own colour-blind YOLO model, loaded only in LAUNCH_ALIGN, 21-25 ms per frame on the NUC. It does not see the ball if a person stands in front of it. Then launch_seq stays still and reports FAILED at 30 s.

## 2. For mission_nav (Luke): urgent

0. **New owner decision (WS, 2026-11-27): launch alignment starts automatically on arrival.** Your code already has it:
   - `launch_align_on_arrival` in `src/mission_nav/lite3_mission/config/mission_nav.yaml` (read at start-up only), currently `false`.
   - **Request:** set it to `true` once all three owners agree. The contract rows "Launch handover" and "Manual entry to launch alignment" in `docs/SPEC.md` 7.3 change with it; that is a shared file and needs the usual agreement and `ALLOW_SHARED`.
   - With it on, **launch_seq must already be running when the robot arrives**, so item 1 is needed. The operator command `rr launch-align` stays as the manual path.
1. **Starting launch_seq at `rr up` (request).** `rr up` does not start it.
   - Please start it in `up()` once the stack is READY, and stop it in `down()`. The command needs only the plain launch file now: since `main` after `87b5273`, launch_seq reads the camera's real focal length from `/camera/color/camera_info`, so no config copy is needed:

     ```bash
     ros2 launch lite3_launch_seq launch_seq.launch.py
     ```

     Use `rr`'s environment (`ROS_DOMAIN_ID` 9, `fastdds_robot.xml`). A sketch is in `2026-11-26_robot_integration/README.md` section 2.1.
   - **Never start it while the mission is in LAUNCH_ALIGN:** it would start aligning at once. Starting at READY is safe.
   - Until `rr up` does it, the operator runs that command by hand in a robot terminal after `rr up`.
2. **`rr manual-mode` / `rr auto-mode` hang in a terminal.** This happened every time today.
   - **Cause, confirmed:** the alias's `bash -ic` is stopped by job control (`ps` state `T`), so `timeout`'s SIGTERM never acts.
   - **Fix:** run the alias with `< /dev/null`. Run from a script with stdin `/dev/null`, `rr manual-mode` and `rr auto-mode` completed normally on the robot, 4 times out of 4. The diff is in `docs/launch_seq/proposals/2026-11-26_rr_mode_hang/README.md`.
   - **Operator workaround:** in a second robot terminal, `pkill -KILL -f "bash -ic lite3_"`. The mode was already sent by the pub line.
3. **The mission state** stays LAUNCH_ALIGN after launch_seq reports ALIGNED or FAILED, until `rr stop` (or the next state). That is expected; it is just good to know.

## 3. For perception (Anton): urgent

1. **The IMU drops while perception runs.** Measured on the robot, stack up:
   - perception up: `/imu/data` **11 Hz** (gaps up to 0.46 s), load 13 on 10 cores; 3 readers of the front compressed camera; reporter, qr_reader, image_relay and lidar_fusion each at 40-52 % CPU;
   - perception down: `/imu/data` **182 Hz**, joint states 177 Hz, front camera 27.5 Hz.

   This hurts mission_nav's odometry, and it hurts launch_seq: input marked stale, heading samples missing. **Please check, and if you can, idle or slow perception while `/mission/state` is STATE_LAUNCH_ALIGN.**
2. **The front camera is 1280x720** (`camera_info` fx 690, about 86 deg wide). `docs/SPEC.md` section 3 still says 640x480 and 69.6 deg. If you changed it, please propose the SPEC update; it is shared. launch_seq now adapts by itself from `camera_info`, but please keep publishing `/camera/color/camera_info`.
3. **Dashboard LAUNCH ALIGN button.** Before using it, check that `/launch_seq/status` publishes (`status: 0`, IDLE). If not, launch_seq is not running: see section 2.1.

## 4. Operator sequence at the launch box

1. The robot stands on the launch box. The ball is **switched on and in clear view**: nobody between the robot and the ball.
2. launch_seq is running (section 2.1) and IDLE before the run starts.
3. **Automatic (section 2.0, once enabled):** on arrival the robot turns to the opening, then enters LAUNCH_ALIGN by itself and launch_seq aligns.
4. **Manual path:** robot in **auto mode** (`rr auto-mode`; workaround in section 2.2 if it hangs), then `rr launch-align` or the dashboard button.
5. Wait for **ALIGNED**: 8-20 s from the tests. FAILED at 30 s means the ball was not seen; the robot stays still. Then `rr stop`.
6. Remote in hand throughout. `rr stop` or the remote ends it at once.
