# launch_seq note for perception and mission_nav: launch alignment by command (2026-11-26)

From: launch_seq (WS). To: perception (Anton), mission_nav (Luke), and the coding agents working for them. Read with `AGENTS.md` and `docs/SPEC.md` section 7.

This note does three things:

1. It records that all three owners agree STATE_LAUNCH_ALIGN is entered only by the operator command.
2. It gives the exact wording for `docs/SPEC.md`.
3. It lists the launch_seq facts the dashboard and mission control rely on.

It changes nothing in perception or mission_nav. The SPEC edit is a shared-path change: per perception's proposal (section 5), Anton applies it with `ALLOW_SHARED=1`.

## 1. Agreement

**Agreed (Anton, Luke, WS, 2026-11-26):** mission_nav enters STATE_LAUNCH_ALIGN only on the operator command `/mission_nav/launch_align`, never by itself on arrival. The reason is that the team has setup to do between finishing and alignment.

| Owner | Record |
|---|---|
| Luke (mission_nav) | `docs/mission_nav/HISTORY_MISSION_NAV.md`, 2026-11-26, "Owner decision: LAUNCH_ALIGN only on the launch_align command" (`launch_align_on_arrival: false`, on `main`) |
| WS (launch_seq) | `docs/launch_seq/HISTORY_LAUNCH_SEQ.md`, 2026-11-26, "Owner agrees: LAUNCH_ALIGN only on the launch_align command" |
| Anton (perception) | Relayed by WS, 2026-11-26. **Anton's agent: please log it in `HISTORY_PERCEPTION.md`** |

Perception's proposal (`docs/perception/proposals/2026-11-26_operator_finish_launch_align/`, section 5) adds two more SPEC 7.3 items: "Operator finish", and entry from FINISHING. They do not affect launch_seq. **WS agrees to both (2026-11-26, "ok yes")**, logged in `HISTORY_LAUNCH_SEQ.md`.

## 2. SPEC wording (apply together with perception's section 5)

**`docs/SPEC.md` 7.3, row "Launch handover".** Replace the first sentence:

> Mission_nav enters STATE_LAUNCH_ALIGN once the robot has stopped in the final cell and its turn to face the opening is done or skipped.

with:

> Mission_nav enters STATE_LAUNCH_ALIGN only on the operator command (row "Manual entry to launch alignment"), never by itself on arrival: the team has setup to do between finishing and alignment (agreed Anton, Luke, WS, 2026-11-26). After an autonomous arrival the robot stops in the final cell, turns to face the opening (or skips the turn) and waits in STATE_FINISHING with the lock set. Mission_nav keeps running in STATE_LAUNCH_ALIGN: its mux is the only path for launch_seq's commands.

The rest of the row is unchanged.

**`docs/SPEC.md` section 10, the question "May the robot turn for the launch as soon as it stops in the final cell...".** Replace:

> Until answered, mission_nav enters STATE_LAUNCH_ALIGN on arrival; if the message must come first, entry is by the operator command (section 7.3)

with:

> Entry is by the operator command only (section 7.3, 2026-11-26), so the team presses it after the organisers' message if one is required

The question itself stays open for the coordinators.

**`docs/SPEC.md` change log table.** Add a row:

> | 2026-11-26 | STATE_LAUNCH_ALIGN only by the operator command `/mission_nav/launch_align`, not on arrival; section 10 launch-timing question updated | Anton; Luke; WS |

## 3. For perception: the dashboard's Launch-align button

**How the button works:**
- The button calls `/mission_nav/launch_align` (`std_srvs/Trigger`, as `rr launch-align`). Mission control accepts it from a finished FINISHING, from MANUAL or from PAUSED, and refuses it otherwise; `message` says why.
- **After teleop the robot is in manual mode and ignores the mux.** Run `rr auto-mode` before `rr launch-align` (mission_nav spec 2.6).

**What launch_seq publishes:**

| Topic | Type | QoS | When |
|---|---|---|---|
| `/launch_seq/status` | `lite3_interfaces/LaunchStatus` | reliable, transient local, depth 1 (contract) | IDLE latched at node start; then on every change, and at 2 Hz (`status_rate_hz`) while not IDLE |
| `/launch_seq/debug/image/compressed` | `sensor_msgs/CompressedImage` (JPEG, 320 px wide) | **sensor-data (best effort)**: subscribe with `qos_profile_sensor_data` | Only in LAUNCH_ALIGN, 2 Hz. Overlay: detected ball circled, status, `error_px`, commanded yaw rate |

**`LaunchStatus` fields as filled by launch_seq:**
- `status`: one of the following.
  - IDLE (0): not in LAUNCH_ALIGN.
  - SEARCHING (1): no ball detected; the robot is held still.
  - ALIGNING (2): ball detected, turning.
  - ALIGNED (3): centred within 12 px for 1 s. Latched; this is the cue to launch the drone.
  - FAILED (4): 30 s without aligning, the 60 deg yaw limit reached, or an input fault. Latched.
  - ALIGNED and FAILED stay latched until the state leaves LAUNCH_ALIGN. Re-entering (press the button again after leaving) starts a new attempt.
- `error_px`: the ball's centre x minus the image centre x, in the 640 x 480 front image. Positive means the ball is to the right. NaN when there is no fresh detection.
- `confidence`: 0.5 to 1 for a detection, 0 when there is none.
- `reason`: short text, e.g. `target not detected`, `turning`, `centred within 12 px for 1.0 s`, `not aligned within 30 s`, `yaw limit 60 deg reached`, `camera or IMU input stale`.
- `header.stamp`: the camera time of the latest detection, or now.

**What the dashboard should do:**
- The button is "marked when nothing has arrived on `/launch_seq/status`" (perception proposal section 7). That is right: no status means launch_seq is not running (section 5 below).
- **Show the status and the debug image next to the button.** The operator then sees SEARCHING, ALIGNING, ALIGNED or FAILED and what the camera sees.

## 4. For mission_nav: what launch_seq relies on

All of these are on `main` (mission_nav history, 2026-11-26). Listed so a later change does not break them:

- **State messages.** `/mission/state` reaches STATE_LAUNCH_ALIGN (9) and later leaves it. launch_seq starts an attempt on entry and stops publishing on exit. It does not care how the state was entered.
- **The mux gate.** `/launch_seq/cmd_vel` is passed only in LAUNCH_ALIGN, `angular.z` only, clamped to 0.3 rad/s. Mux priority 20, below teleop and behaviour; timeout 0.5 s. One zero is sent on leaving the state.
- **Mission_nav keeps running in LAUNCH_ALIGN.** No Nav2 goal or behaviour runs, and the lock is off.
- **The 60 deg yaw limit is measured from the heading at entry.** launch_seq resets its gyro heading when the state is entered, so the robot should face the opening at the moment the button is pressed. It does after an autonomous arrival. After teleop it is the operator's job.
- **What launch_seq sends:**
  - `angular.z` only, at most 0.3 rad/s, at 20 Hz while in LAUNCH_ALIGN.
  - Zero while searching.
  - A 0.5 s burst of zeros after ALIGNED or FAILED, then silence.
- **Inputs.** launch_seq reads `/camera/color/image_raw` (raw `bgr8`/`rgb8`; colour only) and `/imu/data` (yaw rate).

## 5. Open: starting launch_seq on the robot

`lite3_bringup` (shared) does not start launch_seq (checked `main`, 2026-11-26). The node has to be running before the button is pressed; it idles at no cost until LAUNCH_ALIGN. Start it with:

```bash
ros2 launch lite3_launch_seq launch_seq.launch.py   # args: config, image_transport (raw), use_sim_time
```

**Proposal:** add it to the robot bringup next to perception's nodes, or to `run_robot.sh`. This is a shared-path or mission_nav change: owners to decide who adds it. launch_seq has no preference.

## 6. launch_seq status (for context)

**Code location.** Package `src/launch_seq/lite3_launch_seq/`. It is not yet on `main`. Branches: `launch_seq/spec-p0` (P0, gate passed) and `launch_seq/sphere-detector` (stacked on it). Merge is WS's call.

**Detector.** The target is a glowing blue ball, 1.2 m across, about 20 m from the launch box. Default `detector_backend: colour` (HSV threshold).
- **Held-out arena clips (the owner's phone, from the launch box):** ball found in 118/118 and 122/123 frames; 0 false alarms in 253 ball-free frames.
- **Training clips:** 1 false alarm in 236 ball-free frames.
- **Cost:** about 2 ms per frame on the dev laptop.

**Optional YOLO backend.** A one-class YOLO11n (`detector_backend: yolo`) is being trained and compared. It is launch_seq's own model, compiled only on entering LAUNCH_ALIGN and released on leaving.

**Not yet tested on the robot.** Closed-loop tests (P2) need the robot and are run by WS.

## 7. Optional request to perception (low priority)

WS asked whether perception's detector could idle in STATE_LAUNCH_ALIGN, to leave CPU for launch_seq. With the colour detector (about 2 ms per frame) this is not needed. It matters only if launch_seq switches to its YOLO backend (about 50 ms per frame). SPEC 7.3 currently says perception keeps running in LAUNCH_ALIGN, since it may still be flushing submissions. Not proposed as a contract change unless the YOLO backend is adopted.

## 8. How to check end to end (no motion)

Use a test domain with `ROS_LOCALHOST_ONLY=1`, or on the robot with the robot lying down / motors off:

```bash
ros2 launch lite3_launch_seq launch_seq.launch.py &
ros2 topic echo /launch_seq/status            # IDLE at once (transient local)
rr finish; rr launch-align                    # or the dashboard buttons
# expect SEARCHING or ALIGNING within 1 s; /launch_seq/cmd_vel at 20 Hz;
# /cmd_vel/launch carries angular.z only while in LAUNCH_ALIGN
rr stop                                       # IDLE within 0.5 s, launch_seq silent
```
