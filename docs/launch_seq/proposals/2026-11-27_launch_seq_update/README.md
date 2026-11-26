# launch_seq update for mission_nav and perception (2026-11-27)

From: launch_seq (WS). To: mission_nav (Luke), perception (Anton), and the coding agents working for them.

Read after `docs/launch_seq/proposals/2026-11-26_robot_integration/README.md`. This note covers what launch_seq merged to `main` overnight (`213a771`), what the robot sessions on 26 Nov showed, and what launch_seq asks of each section. Nothing here changes a shared file or another section's file. **Per AGENTS.md 3, each owner decides and edits their own files.**

## 1. What changed on `main` (launch_seq files only)

| Change | Effect on other sections |
|---|---|
| **Camera:** launch_seq reads `/camera/color/image_raw/compressed`, and subscribes **only while in STATE_LAUNCH_ALIGN**. It used to read the raw image all the time. | Outside LAUNCH_ALIGN launch_seq reads no camera at all. Entering LAUNCH_ALIGN adds one compressed-image reader. |
| **Launch file:** `launch_seq.launch.py` no longer overrides the config. A default `image_transport: raw` in it had silently forced the raw camera. | Start launch_seq with `ros2 launch lite3_launch_seq launch_seq.launch.py` and no arguments. |
| **Crash fix:** align_node could die when leaving LAUNCH_ALIGN (`InvalidHandle` in rclpy's executor). | None. Covered by a new stress test. |
| **Detector:** the default is now `detector_backend: yolo`, launch_seq's own one-class model `ball_mc_y11n_416_openvino`. It is trained to find the ball in blue, red, green, pink, yellow and white. | It is compiled on entering LAUNCH_ALIGN (0.3-0.9 s) and released on leaving. While in the state: about 40 ms per frame on the dev laptop, 10 frames/s, 2 OpenVINO threads, so roughly half a core. **Its time on the NUC is not measured yet.** |
| **Fallback:** `detector_backend: colour` in `src/launch_seq/lite3_launch_seq/config/launch_seq.yaml` (blue ball only, about 1 ms per frame), then restart launch_seq. | WS's decision. Mentioned here so you know it exists. |

The status contract (`/launch_seq/status`, `lite3_interfaces/LaunchStatus`) is unchanged. One visible difference: just after entry, the status is **SEARCHING, `camera or IMU input stale`** for up to about 0.5 s, until the first compressed frame arrives. This is normal, and the robot is held still meanwhile.

## 2. What the robot showed (26 Nov): the motion-board link is easy to overload

The camera, IMU, joint states and lidar reach the robot computer from the motion board through `lite3_domain_bridge_9` (`192.168.10.x`, eth1). Measured on the robot:

| Situation | `/imu/data` | `/joint_states` | front camera (compressed) | ping to the board |
|---|---|---|---|---|
| launch_seq reading the **raw** camera, plus a bag recording | 2-14 Hz | 1-10 Hz | 0.7 Hz | 27-97 ms |
| launch_seq stopped, no bag | **200 Hz** | **198 Hz** | **25-30 Hz** | 3 ms |
| launch_seq fixed (idle), stack up | 179-189 Hz | 175 Hz | 17-30 Hz | 2-19 ms |
| stack up, bag recording the compressed camera, `/imu`, `/tf` and others | **22-65 Hz** | | | |
| stack up, bag without the camera | 113-145 Hz | | | |

While the rates were down, mission_nav's `odom_bridge` logged "no IMU sample near leg odometry stamp" 22 times.

**For everyone:**
- Never subscribe to `/camera/color/image_raw` (0.9 MB per frame) or to the depth topics on the robot. The depth point cloud is 3.4 MB per message and nothing uses it.
- An extra reader of the compressed camera, a bag that records it included, visibly lowers the IMU rate.
- `rr rec` does not record the camera today. Please keep it that way.
- If the IMU is far below 200 Hz, look for a new image reader first: `ros2 topic info /camera/color/image_raw` should show 0 subscriptions.

## 3. For mission_nav (Luke)

### 3.1 `rr manual-mode` / `rr auto-mode` hang (blocks the operator)

Full note: `docs/launch_seq/proposals/2026-11-26_rr_mode_hang/README.md` (on `main`).

- **What happens:** on the robot, every `rr manual-mode` and `rr auto-mode` hung after printing `alias: lite3_...`. Ctrl+C did not help.
- **What still works:** the mode itself arrives, from the pub line before the alias.
- **Cause:** the alias is `ros2 topic pub --once`, which in Humble waits for a subscriber with no limit. `timeout 20 bash -ic` cannot end an interactive bash. The robot's `~/.bashrc` is ruled out (it sets only `ROS_DOMAIN_ID=9`).
- **Likely trigger (UNVERIFIED):** the domain bridge stops subscribing to `/simple_cmd` after the pub line ends.
- **Proposed fix, in `mode()` of `run_robot.sh`:**

  ```bash
  timeout -k 3 15 bash -ic "$alias" < /dev/null 2>&1 \
    | grep -v "no job control\|cannot set terminal process group" | tail -5
  pkill -f "topic pub /simple_cmd.*--once" 2>/dev/null || true
  ```

  The alternative is to drop the alias step, if the pub line alone is enough.
- **Operator workaround meanwhile,** in a second robot terminal:

  ```bash
  pkill -KILL -f "bash -ic lite3_"; pkill -f "topic pub /simple_cmd"
  ```

### 3.2 launch_seq is still not started by `rr up` (from the 26 Nov note, section 2.1)

Still open on `main`. Until it is done, the operator starts launch_seq by hand, with `rr`'s environment, **while the mission is not in LAUNCH_ALIGN**:

```bash
cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=9 FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/mission_nav/tools/fastdds_robot.xml
ros2 launch lite3_launch_seq launch_seq.launch.py
```

**Do not (re)start launch_seq while the mission is in LAUNCH_ALIGN:** it would start aligning at once. If you add it to `rr up`, start it after the stack is ready (mission PAUSED). It idles at near zero CPU and reads no camera until LAUNCH_ALIGN.

### 3.3 Your code in launch_seq's tests

`test_closed_loop.py` and `test_closed_loop_yaw_limit.py` still run `locomotion_manager_node` and `twist_mux` with your shipped config. Your commits up to `8c3ff94` did not change the launch gate or its settings.

Two timing checks (P2-A2, P2-A4: FAILED within 31.5 s of entry) now miss by about 0.25 s on WS's laptop. They do the same on launch_seq code from before your commits, so your commits are not the cause; the laptop's speed is. Logged as an owner override. Nothing for you to do. Please still tell WS before renaming `launch_cmd_topic`, `launch_mux_topic`, `launch_max_angular_rps`, the mux source `launch` or the `pause` lock.

## 4. For perception (Anton)

1. **Your detector during LAUNCH_ALIGN (new request).**
   - On 26 Nov launch_seq said this was not needed, because its colour detector took about 1 ms per frame.
   - With the YOLO default, launch_seq now runs a model too (about 40 ms per frame on the laptop, roughly half a core) while in LAUNCH_ALIGN.
   - If perception's detector also keeps running there, the NUC runs two models at once.
   - **Request:** could perception's detector idle, or drop to a low rate, while `/mission/state` is STATE_LAUNCH_ALIGN? It would come back on leaving.
   - If not, launch_seq can fall back to the colour detector (blue only), as in section 1.
2. **Dashboard.** The status values and reasons are unchanged, apart from the short SEARCHING `camera or IMU input stale` just after entry (section 1). Please do not treat it as an error. The debug image `/launch_seq/debug/image/compressed` is unchanged: 320 px, 2 Hz, only in LAUNCH_ALIGN, best-effort QoS.
3. **Camera readers.** Perception already reads the front camera compressed, which is right. In LAUNCH_ALIGN both perception and launch_seq read it, so two copies cross the board link. If you see the IMU drop while both run, tell WS.

## 5. Checklist for today

| Item | Owner | State |
|---|---|---|
| launch_seq fixes and colour-blind model on `main` | WS | done (`213a771`) |
| Pull `main` on the robot, build `lite3_launch_seq`, run its AUTO tests there | WS | when the robot is connected |
| First real alignment on the robot (`rr launch-align`, facing the ball) | WS | open: earlier tries were blocked by the raw-camera bug and the `rr` hang |
| `rr` mode hang fixed (section 3.1) | Luke | open |
| launch_seq started by `rr up` (section 3.2) | Luke, or the operator by hand | open |
| Perception's detector idle in LAUNCH_ALIGN (section 4.1) | Anton | requested |
| Dashboard LAUNCH ALIGN button and status | Anton | as agreed on 26 Nov |
