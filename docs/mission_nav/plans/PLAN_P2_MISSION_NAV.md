# Plan P2: Locomotion manager, twist_mux and safety

Branch: `mission_nav/p2-locomotion`, rebased onto `main` at `cabc6ed` (P1 merged 2026-11-17 with G3/G4 deferred; G3 must run before the P2 HUMAN tests).

Status: draft, awaiting owner approval (decisions P2-D1 to P2-D9).

## Goal and scope

From `SPEC_MISSION_NAV.md` section 7, P2:

> Locomotion manager, twist_mux and safety.

Also spec 2.3 (control rules C1-C5), 2.4 (software stop), 5.7 (twist_mux), 5.8 (locomotion manager).

In scope: `twist_mux` configuration and launch, the locomotion manager's limits, watchdog and gait rule, its robot output path (switched off by default), AUTO tests, HUMAN test procedures.

Out of scope: Nav2 and the velocity smoother (P3), the ToF hardware (P4; the stop check is written and tested now but switched off), sending the robot's gait commands (codes now documented, see below; whether P2 sends them is open under P2-D7), MANUAL detection (needs the App topic names from the first HUMAN test).

Before HUMAN tests: P1 must be merged (override covers AUTO work only).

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
| P2-D7 | **C4 gait rule now, gait command later:** `set_gait` is accepted only if the commanded velocity is zero and the measured planar speed from `/mission_nav/odom` is below `stopped_speed_mps` (0.03) for `stopped_hold_s` (0.5); otherwise `not_stopped`. When allowed, it still answers `not_supported` until the robot's gait command is known. Open since 2026-11-17 (owner decision): the codes are now documented (spec 5.8), so P2 could send `GAIT_NORMAL`/`GAIT_TERRAIN` codes through `/simple_cmd` with the C6 allow-list, leaving `GAIT_STAIRS` (AI state, cell rule) to P4 | C4 is testable now; no undocumented UDP codes are sent | Leave the stub (C4 untested until P4) |
| P2-D8 | **ToF stop check written but off:** `tof_stop_enabled` (config `false` until P4). Logic in `core/limits.py`: stop if any valid ToF range in the configured rows is below `tof_stop_distance_m`, or if the ToF data is older than `tof_max_age_s` while enabled | Hardware arrives in P4; requiring it now would block all motion | Require ToF now |
| P2-D9 | **P2 gate HUMAN tests also record** how the vendor remote / App takes over (O1), the App status topic names (MANUAL detection), whether the robot needs a command stream, and command-to-motion latency | These unblock spec 2.4 and later phases | Separate hardware session |

## Tasks

Commit after each task; run its AUTO tests first; push after each commit.

1. **`core/limits.py`** with pytest `test_limits.py`: `clamp(cmd, limits, on_terrain)`, `Watchdog(timeout_s)` (`feed(t)`, `expired(t)`), `StoppedDetector(speed_threshold, hold_s)`, `tof_blocked(ranges, rows, threshold, age_s, max_age_s)`. Cases: limits per axis, terrain scaling keeps direction, NaN/inf give zero, watchdog boundary, stopped detector hold and reset, ToF near range, stale ToF, invalid ToF pixels ignored.
2. **`config/twist_mux.yaml`** (P2-D3, P2-D4); twist_mux node in `mission_nav.launch.py`; `twist_mux` exec dependency; `NODE_NAMES` in `test_launch.py` grows to 11. Check P0 tests still pass (G7: no message on `/cmd_vel/mux` with no sources).
3. **Locomotion manager node** (P2-D1, D2, D6, D7, D8): parameters in `locomotion.yaml` (`robot_cmd_topic` `/cmd_vel`, `robot_output_enabled` false, `output_rate_hz` 20, `max_lateral_mps`, `stopped_speed_mps`, `stopped_hold_s`, `odom_topic` `/mission_nav/odom`, `tof_stop_enabled` false, `tof_max_age_s`, `tof_rows`); launch argument `robot_output`.
4. **`test_p2_mux.py`** (launch_testing, `twist_mux` + locomotion manager with output enabled on an isolated topic name, fake sources and lock): priority order; lock blocks all; lock timeout engages after the lock publisher stops; zero within `watchdog_timeout_s` of input loss; clamping applied end to end; `set_gait` refused while moving (`not_stopped`), `not_supported` when stopped.
5. **Output-off test** (`test_p2_output_off.py`): the full `mission_nav.launch.py` with defaults: no publisher exists on `/cmd_vel` and no message in 10 s, even with a fake `/cmd_vel/nav` source and the lock released.
6. **Spec and history:** 2.4, 5.7, 5.8 updated; new parameters; P2 gate table extended with added tests.
7. **Gate:** AUTO tests on the branch rebased on `main` after P1 merges; HUMAN procedures below handed to the owner.

## Files

- `src/mission_nav/lite3_locomotion/lite3_locomotion/core/limits.py`, `nodes/locomotion_manager_node.py`
- `src/mission_nav/lite3_locomotion/config/{locomotion,twist_mux}.yaml`, `package.xml`, `setup.py`
- `src/mission_nav/lite3_locomotion/test/{test_limits,test_p2_mux,test_p2_output_off}.py`
- `src/mission_nav/lite3_mission/launch/mission_nav.launch.py`, `test/test_launch.py`
- `docs/mission_nav/SPEC_MISSION_NAV.md`, `docs/mission_nav/HISTORY_MISSION_NAV.md`

## Gate tests

Spec P2 tests (G1-G4) plus added tests (G5-G8).

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `pytest` for clamping, watchdog and C4 gait rule in `core/` (`test_limits.py`) | All pass |
| G2 | AUTO | `launch_testing` with fake velocity sources (`test_p2_mux.py`) | Priority order respected; lock blocks all sources; zero command within `watchdog_timeout_s` of input loss |
| G3 | HUMAN | Robot lifted (legs off the ground) | Commands reach the robot; pause lock stops it; watchdog stops it when the source is killed; vendor remote takes over (records how, for O1) |
| G4 | HUMAN | Robot on the floor, owner present | Slow forward, turn, stop on lock; record latency |
| G5 | AUTO (added) | `colcon build` and `colcon test`, all five packages incl. P0 and P1 tests | Exit 0, no warnings, all pass, 0 skipped |
| G6 | AUTO (added) | `test_p2_mux.py`: lock timeout | Output zero within lock timeout + watchdog after the lock publisher stops |
| G7 | AUTO (added) | `test_p2_output_off.py` | No `/cmd_vel` publisher and no message with defaults |
| G8 | AUTO (added) | `test_p2_mux.py`: C4 | `not_stopped` while moving; `not_supported` once stopped for `stopped_hold_s` |

### G3 procedure (HUMAN): robot lifted

Written in full at gate time with the commit hash. Outline: robot on its stand, legs free; App in auto mode; owner holds the vendor remote and E-stop. Launch with `robot_output:=true`; release the lock (`ros2 topic pub` on `/mission_nav/pause` false, while mission control is not running, or a test switch); publish a slow `/cmd_vel/teleop` command; observe legs; set the lock; kill the source and observe the stop; switch the App to manual mode and record what happens; `ros2 topic list` and `ros2 topic echo` on App-related topics while pressing remote buttons (record names). Record: latency from command to leg motion and from lock to stop (phone video), App topic names, whether the robot stops by itself if our stream stops.

### G4 procedure (HUMAN): robot on the floor

Outline: open floor, owner beside the robot with remote and E-stop. 0.1 m/s forward for 2 s, turn 0.3 rad/s for 2 s, stop on lock; repeat three times. Record latency and stopping distance.

## Facts to verify

- `transfer` is what runs on our robot and subscribes to `/cmd_vel`: UNVERIFIED (G3).
- Robot behaviour when the command stream stops: UNVERIFIED (G3).
- App status topic names: UNVERIFIED (G3).
- Gait / stair commands: documented in the motion host manual (spec 2.7, 5.8); UNVERIFIED on our robot until the lifted test (spec 8).
- `twist_mux` lock with timeout engages when its publisher stops: from the installed package's example config; confirmed by G6.

## Risks and open questions

- If the robot needs a heartbeat or a specific UDP command besides `/cmd_vel`, G3 fails and the robot interface needs more work (documentation gap).
- Continuous zero output while the App is in auto mode might fight the vendor remote; G3 records how the takeover behaves.
- P1 G3/G4 and the floor-height check are still open; P2 HUMAN tests wait for the P1 merge.
