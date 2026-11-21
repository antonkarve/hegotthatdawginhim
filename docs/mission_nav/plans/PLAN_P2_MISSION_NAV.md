# Plan P2: Locomotion manager, twist_mux and safety

> **Superseded in part (2026-11-21).** The G3 run on 2026-11-20 found that the robot obeys `/cmd_vel` only while the 2 Hz heartbeat runs, and that the odometry twist freezes when the robot stops. Run G3 with `p2_g3_session.py --floor --heartbeat`, as in `ROBOT_SESSION_AUTONOMOUS.md` section 3.2, not with the procedure below as written. Current state, fixes and outstanding items: `HISTORY_MISSION_NAV.md`, entry "STATUS and handover" (2026-11-21).

Branch: `mission_nav/p2-locomotion`, rebased onto `main` at `cabc6ed` (P1 merged 2026-11-17 with G3/G4 deferred; G3 must run before the P2 HUMAN tests).

Status: approved as written by Luke on 2026-11-17 (decisions P2-D1 to P2-D12). Revised 2026-11-17: Luke chose option B for P2-D7 (P2 sends the REG and RUG gait codes; the AI state stays in P4).

## Goal and scope

From `SPEC_MISSION_NAV.md` section 7, P2:

> Locomotion manager, twist_mux and safety.

Also spec 2.3 (control rules C1-C6), 2.4 (software stop), 2.9 (terrain gait), 5.7 (twist_mux), 5.8 (locomotion manager: command path, command codes, allow-list).

In scope: `twist_mux` configuration and launch, the locomotion manager's limits, watchdog and gait rule, its robot output paths (`/cmd_vel` and `/simple_cmd`, both switched off by default), the REG and RUG gait commands (`GAIT_NORMAL`, `GAIT_TERRAIN`) and the C6 allow-list, AUTO tests, HUMAN test procedures.

Out of scope: Nav2 and the velocity smoother (P3), the ToF hardware (P4; the stop check is written and tested now but switched off), the AI state and `GAIT_STAIRS` (P4: AI enter/exit codes, the cell rule, and the stairs behaviour; refused in P2), the choice among the RUG gaits for terrain (P5; P2 uses a configured default), MANUAL detection (needs the App topic names from the first HUMAN test).

Before HUMAN tests: P1 is merged (2026-11-17), but P1 G3 (NUC compute and live checks) must run first, per the owner override that deferred it.

## What we know about the robot interface

From DEEP Robotics' `Lite3_ROS` README (spec 5.8): the `transfer` package subscribes to `/cmd_vel` (`geometry_msgs/Twist`; `linear.x`, `linear.y`, `angular.z` used) and forwards it over UDP; commands act only in App auto mode; App manual mode stops autonomous motion. Not documented: whether the robot holds the last command or needs a stream, App status topic names. Added 2026-11-17 (spec 2.7 and 5.8): `/simple_cmd` forwards motion-host command codes unchanged to UDP port 43893 (read in the `transfer` source); the motion host manual gives the gait, mode, AI enter/exit and stop codes and a 2 Hz heartbeat for UDP clients (the bridge sends none; whether `/simple_cmd` needs it is UNVERIFIED); organiser rule: AI gait only from the cell before to the cell after the stairs, no stunts (spec C6). Installed `twist_mux` 4.3.0 uses `geometry_msgs/Twist` and supports Bool locks with a timeout (lock engages when its publisher goes silent).

## Decisions for approval

| # | Decision | Reason | Alternative |
|---|---|---|---|
| P2-D1 | **Robot output is off unless switched on.** Parameter `robot_output_enabled` (config: `false`) and launch argument `robot_output` (default `false`). When off, the locomotion manager creates no publisher on the robot topic at all. Only the owner switches it on, for HUMAN tests | An agent or a stray launch can never move the robot; testable (no publisher exists) | Always publish (relies on nobody running it on the robot) |
| P2-D2 | **Continuous output stream** at `output_rate_hz` (20) while enabled: the clamped command if fresh, otherwise zero | The robot's behaviour on a missing stream is unknown; a steady stream of zeros is the safe default, and the watchdog is then in our code | Publish only on input (depends on the robot stopping by itself) |
| P2-D3 | **Pause lock fails safe:** `twist_mux` lock on `/mission_nav/pause`, priority 255, `timeout` 3.0 s. Mission control already re-publishes the lock at 1 Hz, so if it dies the lock engages | Research item; costs nothing | Timeout 0 (lock stays released if mission control crashes) |
| P2-D4 | **`twist_mux` inputs** as spec 5.7: `/cmd_vel/teleop` 100, `/cmd_vel/behaviour` 50, `/cmd_vel/nav` 10, timeout 0.5 s each; output `/cmd_vel/mux`. In `lite3_locomotion/config/twist_mux.yaml`, launched from `mission_nav.launch.py` (P0 node list grows to 11) | Spec values; YAML only | Own mux node |
| P2-D5 | **Limits in `core/limits.py`:** clamp `linear.x` to `max_linear_mps`, `linear.y` to new `max_lateral_mps` (0.15), `angular.z` to `max_angular_rps`; in ON_TERRAIN the planar speed is scaled to `terrain_max_speed_mps`; non-finite values give zero; unused fields zeroed | C5; the Lite 3 accepts lateral velocity (README), so it needs its own limit | Ignore `linear.y` (loses the lateral motion MPPI Omni could use in P3) |
| P2-D6 | **Watchdog:** zero output when the last `/cmd_vel/mux` message is older than `watchdog_timeout_s` (0.3). Ages use the node clock | Spec 5.8 | none |
| P2-D7 | **C4 gait rule and REG/RUG gait commands (option B, Luke 2026-11-17):** `set_gait` is accepted only if the commanded velocity is zero and the measured planar speed from `/mission_nav/odom` is below `stopped_speed_mps` (0.03) for `stopped_hold_s` (0.5); otherwise `not_stopped`. When accepted: `GAIT_NORMAL` publishes `normal_gait_code` (REG; config `0x21010300`, flat-ground low speed) and `GAIT_TERRAIN` publishes `terrain_gait_code` (RUG; config `0x21010401`, general obstacle; final choice P5) on `/simple_cmd` (size 0, type 0), then answers `success`. `GAIT_STAIRS` answers `not_supported` (P4). With robot output off, an accepted request answers `output_disabled` and publishes nothing | C4 and the gait path are tested now; P5 terrain needs the RUG gait; the lifted test checks the codes before anything walks | Keep the stub until P4 (option A, rejected) |
| P2-D10 | **C6 allow-list in `core/gait.py`:** every code published on `/simple_cmd` passes `allowed(code)`; the allow-list (`allowed_codes` in `locomotion.yaml`) holds only the six REG/RUG gait codes, moving mode `0x21010D06` and the soft emergency stop code(s). AI codes are not on it in P2 (P4 adds enter AI, exit AI and AI basic gait). Stunt, action, AI jump/stand/extreme-speed, AI action, stand/sit, reset-to-zero and save-data codes are never allowed, also checked by a fixed deny-list in code that config cannot override | Organiser stunt ban and spec C6; a config typo cannot allow a stunt | Allow-list only (a config edit could add a stunt code) |
| P2-D11 | **Message type `transfer_interfaces/MotionSimpleCMD`:** add a section package `src/mission_nav/transfer_interfaces/` that is a verbatim copy of DEEP Robotics' `Lite3_ROS` `transfer_interfaces` (`MotionSimpleCMD.msg`, `MotionComplexCMD.msg`; MIT licence, notice kept), so the locomotion manager builds and is tested on the dev machine. Same package name and fields as the robot's, so the DDS type matches. On the robot, if the vendor's package is in an underlay, ours shadows it with identical definitions | The type is not installed on the dev machine; a ROS message type must be importable to publish it; identical definitions keep wire compatibility | Import the type only when output is enabled (no AUTO test of the gait path); build the vendor package from its repository (outside the workspace, needs install approval) |
| P2-D12 | **Heartbeat and moving mode are switchable, off by default:** `heartbeat_enabled` (false) publishes `0x21040001` on `/simple_cmd` at `heartbeat_rate_hz` (2) while output is enabled; `send_moving_mode` (false) publishes moving mode `0x21010D06` before a gait code (gait switches are valid only in moving mode, manual 1.2.5). The lifted test decides both | The manual asks UDP clients for a 2 Hz heartbeat and gait switches need moving mode, but `transfer` sends neither and the App may already set them; sending unneeded commands is avoided until tested | Always send them (untested effect on the robot) |
| P2-D8 | **ToF stop check written but off:** `tof_stop_enabled` (config `false` until P4). Logic in `core/limits.py`: stop if any valid ToF range in the configured rows is below `tof_stop_distance_m`, or if the ToF data is older than `tof_max_age_s` while enabled | Hardware arrives in P4; requiring it now would block all motion | Require ToF now |
| P2-D9 | **P2 gate HUMAN tests also record** how the vendor remote / App takes over (O1), the App status topic names (MANUAL detection), whether the robot needs a command stream, and command-to-motion latency | These unblock spec 2.4 and later phases | Separate hardware session |

## Tasks

Commit after each task; run its AUTO tests first; push after each commit.

0. **`transfer_interfaces` copy** (P2-D11): package with the two `.msg` files, `package.xml`, `CMakeLists.txt`, licence notice; `lite3_locomotion` depends on it. Check: `ros2 interface show transfer_interfaces/msg/MotionSimpleCMD` matches the vendor file.
1. **`core/gait.py`** with pytest `test_gait.py` (P2-D7, P2-D10): `gait_code(request, params)` (NORMAL and TERRAIN give the configured codes, STAIRS gives `not_supported`), `allowed(code, allow_list)` with the fixed deny-list. Cases: each request; every deny-listed code refused even when placed in the allow-list; AI codes refused in P2; unknown codes refused.
2. **`core/limits.py`** with pytest `test_limits.py`: `clamp(cmd, limits, on_terrain)`, `Watchdog(timeout_s)` (`feed(t)`, `expired(t)`), `StoppedDetector(speed_threshold, hold_s)`, `tof_blocked(ranges, rows, threshold, age_s, max_age_s)`. Cases: limits per axis, terrain scaling keeps direction, NaN/inf give zero, watchdog boundary, stopped detector hold and reset, ToF near range, stale ToF, invalid ToF pixels ignored.
3. **`config/twist_mux.yaml`** (P2-D3, P2-D4); twist_mux node in `mission_nav.launch.py`; `twist_mux` exec dependency; `NODE_NAMES` in `test_launch.py` grows to 11. Check P0 tests still pass (G7: no message on `/cmd_vel/mux` with no sources).
4. **Locomotion manager node** (P2-D1, D2, D6, D7, D8, D10, D12): parameters in `locomotion.yaml` (`robot_cmd_topic` `/cmd_vel`, `gait_cmd_topic` `/simple_cmd`, `normal_gait_code`, `terrain_gait_code`, `allowed_codes`, `heartbeat_enabled` false, `heartbeat_rate_hz` 2, `send_moving_mode` false, `robot_output_enabled` false, `output_rate_hz` 20, `max_lateral_mps`, `stopped_speed_mps`, `stopped_hold_s`, `odom_topic` `/mission_nav/odom`, `tof_stop_enabled` false, `tof_max_age_s`, `tof_rows`); launch argument `robot_output`.
5. **`test_p2_mux.py`** (launch_testing, `twist_mux` + locomotion manager with output enabled on an isolated topic name, fake sources and lock): priority order; lock blocks all; lock timeout engages after the lock publisher stops; zero within `watchdog_timeout_s` of input loss; clamping applied end to end; `set_gait` refused while moving (`not_stopped`); once stopped, `GAIT_NORMAL` and `GAIT_TERRAIN` publish exactly one allow-listed code each on an isolated `/simple_cmd` name and answer `success`; `GAIT_STAIRS` answers `not_supported` and publishes nothing.
6. **Output-off test** (`test_p2_output_off.py`): the full `mission_nav.launch.py` with defaults: no publisher exists on `/cmd_vel` or `/simple_cmd` and no message on either in 10 s, even with a fake `/cmd_vel/nav` source, the lock released and a `set_gait` request (answer `output_disabled`).
7. **Spec and history:** 2.4, 5.7, 5.8 updated; new parameters; `transfer_interfaces` in spec 3; P2 gate table extended with added tests; P4 AUTO row narrowed to the AI codes and the cell rule (the allow-list part moves to P2).
8. **Gate:** AUTO tests on the branch rebased on `main` after P1 merges; HUMAN procedures below handed to the owner.

## Files

- `src/mission_nav/transfer_interfaces/` (new; `msg/MotionSimpleCMD.msg`, `msg/MotionComplexCMD.msg`, `package.xml`, `CMakeLists.txt`, `LICENSE`)
- `src/mission_nav/lite3_locomotion/lite3_locomotion/core/{limits,gait}.py`, `nodes/locomotion_manager_node.py`
- `src/mission_nav/lite3_locomotion/config/{locomotion,twist_mux}.yaml`, `package.xml`, `setup.py`
- `src/mission_nav/lite3_locomotion/test/{test_limits,test_gait,test_p2_mux,test_p2_output_off}.py`
- `src/mission_nav/lite3_mission/launch/mission_nav.launch.py`, `test/test_launch.py`
- `docs/mission_nav/SPEC_MISSION_NAV.md`, `docs/mission_nav/HISTORY_MISSION_NAV.md`

## Gate tests

Spec P2 tests (G1-G4) plus added tests (G5-G9).

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `pytest` for clamping, watchdog and C4 gait rule in `core/` (`test_limits.py`) | All pass |
| G2 | AUTO | `launch_testing` with fake velocity sources (`test_p2_mux.py`) | Priority order respected; lock blocks all sources; zero command within `watchdog_timeout_s` of input loss |
| G3 | HUMAN | Robot lifted (legs off the ground) | Commands reach the robot; pause lock stops it; watchdog stops it when the source is killed; vendor remote takes over (records how, for O1); each REG and RUG gait code switches the gait from a stop (state report or App shows it); records which soft emergency stop code acts, and whether the heartbeat and moving mode are needed |
| G4 | HUMAN | Robot on the floor, owner present | Slow forward, turn, stop on lock; record latency |
| G5 | AUTO (added) | `colcon build` and `colcon test`, all six packages (incl. `transfer_interfaces`) incl. P0 and P1 tests | Exit 0, no warnings, all pass, 0 skipped |
| G6 | AUTO (added) | `test_p2_mux.py`: lock timeout | Output zero within lock timeout + watchdog after the lock publisher stops |
| G7 | AUTO (added) | `test_p2_output_off.py` | No `/cmd_vel` or `/simple_cmd` publisher and no message on either with defaults |
| G8 | AUTO (added; criterion changed 2026-11-17 with option B, owner-approved) | `test_p2_mux.py`: C4 and gait output | `not_stopped` while moving; once stopped for `stopped_hold_s`, `GAIT_NORMAL` and `GAIT_TERRAIN` each publish exactly their configured code and answer `success`; `GAIT_STAIRS` answers `not_supported` and publishes nothing |
| G9 | AUTO (added 2026-11-17) | `test_gait.py` (C6 allow-list) | No deny-listed code is ever allowed, even if put in `allowed_codes`; AI codes refused in P2; unknown codes refused |

### Before G3 and G4 (prerequisites)

- P1 G3 has been run on the NUC (owner override, 2026-11-17).
- Machines (lab handout, Group 9 on Robot 5): our code runs on the Group 9 computer, an LXC container on the robot NUC (`user@192.168.10.79`, `ROS_DOMAIN_ID` 9). The drivers and the vendor `transfer` bridge run on the System Computer LXC (`192.168.10.65`, domain 65, bridged to 9), which we never change. Workstation VC 9A (`192.168.10.109`) stores files. Step-by-step session guide: `ROBOT_SESSION_P1G3_P2G3.md`.
- On the Group 9 computer, `echo $ROS_DISTRO` must print `humble` (the lab handout described the robot side as Jazzy in Lab 3; UNVERIFIED for this container). If it is not `humble`, stop: the build and the P1 gate results do not carry over.
- Branch `mission_nav/p2-locomotion` at the commit named in the gate report, copied from VC 9A and built on the Group 9 computer: `colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion transfer_interfaces`, then `source install/setup.bash`.
- `ROS_DOMAIN_ID=9` and `ROS_LOCALHOST_ONLY` unset in every terminal (live robot traffic, not the test domain).
- Group 10 shares the robot: tell them before the session and confirm they are not controlling it.
- On the NUC, compare the robot's message type with our copy: `ros2 interface show transfer_interfaces/msg/MotionSimpleCMD` must print exactly `int32 cmd_code`, `int32 size`, `int32 type`. If it differs, stop.
- `ros2 topic info /cmd_vel` and `ros2 topic info /simple_cmd`: record the subscriber (expected: the vendor `transfer` node). If there is no subscriber, stop and record what runs instead.
- Never send AI, stunt or action codes; never use the controller's AI sub-modes (organiser rule). The allow-list blocks them in our code; `ros2 topic pub` by hand is not checked, so only type the codes given below.

### G3 procedure (HUMAN): robot lifted

> Run it with `--heartbeat` (see the note at the top); without it the robot ignores our velocity commands.

Run guided and recorded by `src/mission_nav/tools/p2_g3_session.py` (added 2026-11-18): it performs the steps below with the same commands, logs every command and the owner's answers with timestamps in `events.csv`, records a bag of every light topic, and `p2_g3_analyse.py` computes the delays from `/joint_states` into `results.md`. The manual commands below remain the reference and the fallback.

- **Setup:** robot on its stand, legs free of the ground and of obstacles; owner holds the vendor remote and is ready to E-stop; Group 10 told and not controlling; phone recording video of the legs with the terminal in view.
- **Floor variant (owner-approved 2026-11-19, no stand available):** `p2_g3_session.py --floor`: robot standing on open flat floor with at least 1.5 m clear in front (owner confirms before every motion and repositions with the remote if needed), nobody within 1 m; each motion lasts 2 s (0.2 m at 0.1 m/s); watch windows with the command still streaming are 3 s; the robot is stopped before every question (also in the lifted mode). Worst cases if a stop fails: step 7 0.8 m, steps 5 and 10 0.5 m; step 13 depends on the robot's behaviour when our stream ends (the owner stops it with the remote). Steps and pass criteria unchanged.
- **Steps:**
  1. Terminal 1: `ros2 launch lite3_mission mission_nav.launch.py robot_output:=true slam:=false`. Check the log line `robot output ENABLED on /cmd_vel and /simple_cmd`.
  2. Terminal 2: record the robot's state at start (App screen: gait, AI state on or off). Then switch the robot to autonomous mode with the lab alias `lite3_auto` (publishes `0x21010C03` on `/simple_cmd`).
  3. Terminal 3, release the lock (mission control publishes it as true at 1 Hz, so publish faster): `ros2 topic pub -r 10 /mission_nav/pause std_msgs/msg/Bool "{data: false}"`.
  4. Terminal 4: `ros2 topic pub -r 10 /cmd_vel/teleop geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`. Expected: legs step. Record the delay from Enter to leg motion (video).
  5. Stop terminal 3 and publish the lock once: `ros2 topic pub --once /mission_nav/pause std_msgs/msg/Bool "{data: true}"`. Expected: legs stop within about 0.5 s. Record the delay. Restart terminal 3.
  6. Stop terminal 4 (Ctrl-C). Expected: legs stop within about 0.8 s (mux timeout 0.5 s + watchdog 0.3 s). Record the delay.
  7. Stop terminal 3 entirely and keep terminal 4 running. Expected: the legs stop within about 1-2 s, because mission control re-publishes the lock as true at 1 Hz (corrected 2026-11-18; the 3 s lock timeout alone is covered by AUTO G6). Restart terminal 3, stop terminal 4.
  8. Legs still for at least 1 s. `ros2 service call /mission_nav/set_gait lite3_mission_nav_interfaces/srv/SetGait "{gait: 2}"` (RUG general obstacle). Expected: `success: true`; the App shows the gait change. Then `"{gait: 0}"` (REG low speed), same check.
     If the gait does not change: stop terminal 1, set `send_moving_mode: true` in `src/mission_nav/lite3_locomotion/config/locomotion.yaml` on the NUC (the `--symlink-install` build picks it up without rebuilding), relaunch and repeat step 8. If it still does not change, also set `heartbeat_enabled: true`, relaunch and repeat. Record which setting was needed; leave the file changed only if the setting was needed, and tell the agent so it can be committed.
  9. `"{gait: 1}"` (stairs). Expected: `success: false`, `error: not_supported`, no gait change.
  10. Soft emergency stop codes, with legs stepping (repeat step 4): `ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553782286, size: 0, type: 0}"` (`0x21020C0E`). Record whether the robot stops and how it recovers (App). Then the same with `cmd_code: 553716750` (`0x21010C0E`).
  11. Stop terminal 4; switch to manual mode with `lite3_manual` (or from the App) and record what happens; restart terminal 4 and record whether our commands are ignored in manual mode; move the remote sticks and record what happens. Stop terminal 4.
  12. `ros2 topic list` and `ros2 topic echo` on App-related topics while pressing remote buttons (record topic names for MANUAL detection).
  13. `lite3_auto` again; with the lock released, start terminal 4, then stop terminal 1 (Ctrl-C) while terminal 4 runs and record whether the robot keeps its last motion or stops (our stream ends). Stop terminal 4.
  14. Finish with `lite3_manual` (lab rule: always return to manual mode).
- **Pass:** steps 4-7 behave as expected; step 8 changes the gait both ways (with whichever P2-D12 setting was needed); step 9 refused; vendor remote takeover recorded.
- **Record (automatic with the guided script, except what the App shows):** the four delays (steps 4-7), gait results and the P2-D12 settings needed, which stop code acts and the recovery, App topic names, the robot's behaviour when our stream ends, the robot's state at start (AI on or off), the commit hash tested.

### G4 procedure (HUMAN): robot on the floor

- **Setup:** open flat floor, at least 2 m clear in front; owner beside the robot with the remote, ready to E-stop; G3 passed; launch as in G3 step 1, lock released as in step 3.
- **Steps:**
  1. `ros2 topic pub -r 10 /cmd_vel/teleop geometry_msgs/msg/Twist "{linear: {x: 0.1}}"` for about 2 s, then Ctrl-C. Then `"{angular: {z: 0.3}}"` for about 2 s, then Ctrl-C. Then forward again and set the lock (G3 step 5). Repeat three times.
  2. From a stop (at least 1 s): `set_gait` `{gait: 2}`, forward at 0.1 m/s for 2 s, stop, `set_gait` `{gait: 0}`.
- **Pass:** the robot moves slowly as commanded, stops on Ctrl-C and on the lock every time; both gait switches act.
- **Record:** delay from command to motion and from lock to stop, stopping distance (tape), both gait switches, the commit hash tested.

## Facts to verify

- `transfer` is what runs on our robot and subscribes to `/cmd_vel`: UNVERIFIED (G3).
- Robot behaviour when the command stream stops: UNVERIFIED (G3).
- App status topic names: UNVERIFIED (G3).
- REG/RUG gait codes and the soft emergency stop code: documented in the motion host manual (spec 2.7, 5.8); UNVERIFIED on our robot until G3.
- Heartbeat and moving mode needed for `/simple_cmd` gait codes: UNVERIFIED (G3, P2-D12).
- `transfer_interfaces` on the robot matches the vendor's `ros2-foxy` files: UNVERIFIED (`ros2 interface show` on the robot before G3).
- `twist_mux` lock with timeout engages when its publisher stops: from the installed package's example config; confirmed by G6.

## Risks and open questions

- If the robot needs a heartbeat or moving mode, P2-D12 switches them on; if a gait code does nothing even then, record it and fall back to the App for gait selection until DEEP Robotics or the organisers confirm the code.
- A gait switch from the lifted (unloaded) state may behave differently on the floor; G4 repeats one REG to RUG switch on the floor.
- The robot may already be in the AI state when our software starts (the organisers unlock it per robot); normal gait codes are ignored in AI (manual 1.2.5). P2 does not send exit AI; G3 records the robot's state at start.
- Continuous zero output while the App is in auto mode might fight the vendor remote; G3 records how the takeover behaves.
- P1 G3/G4 and the floor-height check are still open; P2 HUMAN tests wait for the P1 merge.
