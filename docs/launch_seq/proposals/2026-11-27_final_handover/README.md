# launch_seq final handover: automatic launch alignment (2026-11-27)

From: launch_seq (WS). To: mission_nav (Luke), perception (Anton), and the coding agents working for them.

This replaces the earlier launch_seq notes for the run. Per AGENTS.md 3, each owner decides and edits their own files; nothing here changes theirs.

**Owner decisions (WS, 2026-11-27):**
- Launch alignment starts **automatically** when the robot has stopped in the final cell.
- The dashboard's **LAUNCH ALIGN** button stays as the manual fallback.

## 1. launch_seq on `main` (`b059a81`): done, nothing needed from you

- Runs with the plain command `ros2 launch lite3_launch_seq launch_seq.launch.py`. No arguments, no config copy.
- Waits IDLE and reads no camera until `/mission/state` is STATE_LAUNCH_ALIGN. It reacts the same whether the state was entered automatically or by `/mission_nav/launch_align`.
- **In LAUNCH_ALIGN:**
  - reads `/camera/color/image_raw/compressed` and `/camera/color/camera_info` (it rescales by the real focal length, so the 1280x720 camera is fine);
  - finds the ball with its own colour-blind YOLO model (21-25 ms per frame on the NUC);
  - takes its heading from the IMU **orientation**;
  - turns yaw only, at most 0.3 rad/s and 60 deg;
  - reports ALIGNED after 1 s centred, or FAILED after 30 s.
- **Robot results:** ALIGNED from 9 deg (8.5 s) and 37 deg (19.3 s) off. All 237 AUTO tests pass on the robot.
- **Status** on `/launch_seq/status` and the debug image on `/launch_seq/debug/image/compressed`: unchanged.
- **No launch_seq is running on the robot now.** WS stopped the hand-started copy, so nothing will clash with one started by `rr up`.

## 2. mission_nav (Luke): to do

1. **`launch_align_on_arrival: true`** in `src/mission_nav/lite3_mission/config/mission_nav.yaml`. It is read at start-up, so it takes effect from the next `rr up`. LAUNCH_ALIGN then follows the stop and the turn to the opening in the final cell.
2. **Start launch_seq in `rr up` and stop it in `rr down`.** Without this, the automatic LAUNCH_ALIGN turns nothing. Sketch for `run_robot.sh`, in the style of the perception subcommand:

   ```bash
   LSPID=$LOGS/launch_seq.pid
   # in up(), after READY (mission PAUSED, never in LAUNCH_ALIGN):
   if ros2 pkg prefix lite3_launch_seq >/dev/null 2>&1; then
     setsid nohup ros2 launch lite3_launch_seq launch_seq.launch.py \
       > "$LOGS/launch_seq_$stamp.log" 2>&1 < /dev/null &
     echo $! > "$LSPID"
   else
     echo "WARNING: lite3_launch_seq not built: no launch alignment"
   fi
   # in down(): stop $LSPID like the other pids
   ```

   Use `rr`'s environment (`ROS_DOMAIN_ID` 9, `fastdds_robot.xml`). Start **one** copy only: two would both command `/launch_seq/cmd_vel`. `restart` should stop and start it with the stack.
3. **Contract:** `docs/SPEC.md` 7.3, rows "Launch handover" and "Manual entry to launch alignment", say operator command only. Update them to "automatic on arrival, and the operator command (also from FINISHING, MANUAL or PAUSED) as fallback". Shared file: all three owners agree, edit with `ALLOW_SHARED=1`.
4. **The `rr manual-mode` / `rr auto-mode` hang** is still open. The alias's `bash -ic` is stopped by job control.
   - **Fix:** `< /dev/null` on the alias, plus `timeout -k`. Details in `2026-11-26_rr_mode_hang/README.md`.
   - **Workaround:** `pkill -KILL -f "bash -ic lite3_"` from a second robot terminal.
5. **After the change,** check on the robot that after `rr up`, `ros2 topic echo --once /launch_seq/status` shows `status: 0` and `ps` shows exactly one `align_node`.

## 3. perception (Anton): to do

1. **IMU load.** With perception running, `/imu/data` fell to **11 Hz** (gaps up to 0.46 s), load 13 on 10 cores. Stopped, it is 182 Hz.
   - This affects launch_seq (input stale, heading samples missing) and mission_nav's odometry.
   - Please reduce the load, and if you can, idle perception's heavy nodes while `/mission/state` is STATE_LAUNCH_ALIGN.
2. **Camera facts.** The front camera is 1280x720, `camera_info` fx 690. `docs/SPEC.md` 3 still says 640x480 and 69.6 deg; please propose the SPEC update. Keep publishing `/camera/color/camera_info`: launch_seq needs it.
3. **Dashboard: no change needed.** The LAUNCH ALIGN button (`rr launch-align`) is the manual fallback. Its precondition "launch_seq seen" is right. After an automatic FAILED, the operator presses STOP (PAUSED), then LAUNCH ALIGN. `bringup.sh`'s "launch_seq running" check can stay.

## 4. The alignment workflow once sections 2.1-2.2 are done

1. `rr up` starts the stack and launch_seq (IDLE). The dashboard launch status shows IDLE.
2. `rr go`: the robot explores and drives to the final cell, stops, and turns to the opening.
3. **The mission enters LAUNCH_ALIGN by itself.** launch_seq turns to the ball and reports **ALIGNED** after about 8-20 s. Launch the drone.
4. **Fallbacks:**

   | Situation | Do |
   |---|---|
   | FAILED at 30 s (ball not seen: off, or blocked by a person) | STOP, clear the view, LAUNCH ALIGN |
   | Final cell reached by remote | Auto mode, then LAUNCH ALIGN |
   | Launch status shows nothing | launch_seq is not running: start it in a robot terminal (`ros2 launch lite3_launch_seq launch_seq.launch.py`), then LAUNCH ALIGN |
   | Robot turns wrongly | STOP or the remote |

## 5. Known limits (launch_seq)

- **Speed:** a 37 deg turn took 19.3 s, against the 15 s target. The model briefly lost the ball 21 times. Not tuned (owner's decision).
- **Not run on the robot:** the no-ball test (P2-H2) and the takeover test (P2-H3); both pass in simulation. Also not run: one alignment with the camera_info scaling. The run before used the same focal length set by hand.
- **Ball colours:** the model was trained on blue footage, recoloured digitally to red, green, pink, yellow and white. It has only been checked on the real ball while it was blue or cyan.
