# Overnight summary: laptop (L1, L2, L3), 25 to 26 Nov

For Luke, morning of 26 Nov. Written by the laptop agent, working unattended on `PLAN_OVERNIGHT_20261126.md` with the plan's defaults. Nothing was merged to main and nothing touched the robot, the workstation or the System Computer.

## Luke's answers (26 Nov, morning) and what was done

1. `non_blocking_send`: **kept** instead of asynchronous publishing ("Keep non_blocking_send, H1 will confirm it"). H1 confirms it on the robot.
2. Retry after finishing in the final cell: **no**. `rr go` stays refused in `FINISHING`. No code change.
3. Exploration retry: **this patch**. Applied on `mission_nav/contingencies`; the proposal file is removed. The desktop's D2 (`mission_nav/explore-retry`) has its own `Explorer.retry_written_off()`, with the same name and return value, which also clears D2's back-off state. If D2 is merged after this, keep D2's method and delete this one: the `OUTCOME_RETRY` call in `exploration_node` works with either.
4. Anton: **send**. The change is `plans/PATCH_L1_BRINGUP_PROFILE.patch` (against `origin/main` `23f9d2e`, with two tests), for Luke to pass on. Perception's file is not changed here.

The dashboard proposal (L2's mode buttons) is covered by the desktop's D3 patch (group "Robot mode"), so it is dropped from this summary's list.

## At a glance

| Task | Branch, last commit | State |
|---|---|---|
| L1 robot DDS profile | `mission_nav/async-dds` `60cbd7f` (L1 itself: `45269d6`) | Done. **Deviates from the plan:** non-blocking UDP sends instead of asynchronous publishing (see below). Stall reproduced and fixed locally; H1 on the robot still needed |
| L2 manual mode | `mission_nav/async-dds` `60cbd7f` | Done. H3 on the robot still needed |
| L3 contingencies | `mission_nav/contingencies` `cae8bc4` (code; this summary is the next commit) | Done, with one part as a proposal for the desktop (exploration retry) |

`mission_nav/contingencies` contains `mission_nav/async-dds`. Merging `contingencies` brings in L1 to L3. It is based on `origin/main` `4189df9` plus `mission_nav/wifi-peers` (the plan's base for L1).

Times (local, about): L1 until 03:32, L2 03:32-03:35, L3 03:35-04:10, then regression (to 04:15) and this summary. All within the time boxes.

---

## L1. A slow subscriber can no longer stall our stack

**Finding first:** the plan's fix, asynchronous publishing, does **not** help. I reproduced the stall on the laptop and measured it.

**Reproduction** (`test_tf_slow_subscriber.py`):

- Runs in an unprivileged network namespace (`unshare -rn`: no root, loopback only, no route to anything).
- `tc` throttles only a slow reliable `/tf` subscriber's UDP port (16 kbit/s, deep queue), so the sender's socket buffer fills and `sendto()` blocks, as on a congested Wi-Fi link.
- `odom_bridge` is fed at 20 Hz. A fast local listener samples at 10 Hz the age of the newest `odom -> base_footprint`, which is what Nav2's lookups see.

| Writer side | Median age | p95 | Max | Rate |
|---|---|---|---|---|
| No throttle (baseline) | 0.002 s | | | 20 Hz |
| Defaults (synchronous) | 6.6-8.8 s | 17 s | 19 s | 4-7 Hz |
| `publishMode ASYNCHRONOUS` in XML only | 8.8 s | 17.5 s | 18.8 s | 4.3 Hz |
| same + `RMW_FASTRTPS_PUBLICATION_MODE=AUTO` | 9.1 s | 17.8 s | 19.6 s | 9.6 Hz |
| `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS` | 8.5 s | 17.2 s | 18.5 s | 10.2 Hz |
| **UDP `non_blocking_send` (committed)** | **0.003 s** | 0.05 s | 1.0 s | 18.4 Hz |
| `non_blocking_send` + async | 0.042 s | 0.043 s | 1.1 s | 18.4 Hz |

The stall looks like run6/run7 (7-14 s, about 3 Hz): blackouts of about 18 s, then a burst.

Why async fails: a participant has one asynchronous send thread, and it blocks on the slow socket the same way. Also, in Humble, rmw_fastrtps forces SYNCHRONOUS unless `RMW_FASTRTPS_PUBLICATION_MODE` is `AUTO` (checked in `librmw_fastrtps_shared_cpp`), so the plan's XML element alone is ignored.

**What was committed:**

- `tools/fastdds_robot.xml`: the two built-in transports (shared memory and UDPv4) listed explicitly, with `non_blocking_send` on UDP. A transport option needs a user transport, hence `useBuiltinTransports false`, against the plan's wording but keeping its intent: local traffic on the NUC still goes over shared memory. Checked with the parser (no `XMLPARSER Error`; a misspelt element does produce one). Publishing stays synchronous.
- `tools/run_robot.sh` exports it for `up`, `perception up` and `rec`, unless `FASTRTPS_DEFAULT_PROFILES_FILE` is already set. It prints `Fast DDS profile: ...`. `ROBOT_DDS_PROFILE=none` turns it off; use that for the "without" half of H1.
- `tools/tf_age.py`: live age and rate of `odom -> base_footprint` and `map -> odom`, with a summary at the end.
- Guide Parts 6 and 7: the profile; the `tf_age.py` check before `rr go`; until H1 passes, close the dashboard or run it with `--no-ros` during runs over Wi-Fi.

**Risk:** a UDP send that would block is dropped instead. Reliable readers get it again through the normal repair. Best-effort topics to the laptop lose samples while the link is saturated (they would have arrived late anyway).

**Tests:** `test_tf_slow_subscriber.py`, run without and with the profile. Without, the stall must show (median > 1 s): 6.6 s. With, median < 0.1 s: 0.027 s, 18.3 Hz. Passed. It skips where `unshare -rn` with `tc` is not available; a skip is not a pass. `test_run_robot_sh.py`: the profile export (3 tests). flake8, pep257 clean.

**Not shown:** that this is what happened on the robot. The reproduction shows the mechanism; H1 tests it on the robot.

**For Anton** (perception's file; not changed here): `bringup.sh up --no-side-cameras` starts perception itself in `perception_front_only()`, so it does not get the profile. The change, with the same rules as `run_robot.sh` and two tests, is `plans/PATCH_L1_BRINGUP_PROFILE.patch` (approved by Luke on 26 Nov for sending).

## L2. `rr manual-mode` and `rr auto-mode`

- `rr manual-mode`, in order:
  1. `rr manual` (our output off, state `MANUAL`).
  2. `ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716738, size: 0, type: 0}"`.
  3. `bash -ic lite3_manual`.
- `rr auto-mode`: the same pub line with 553716739, then `bash -ic lite3_auto`.
- Both refuse until our stack has started since boot, so the domain bridge QoS trap can't happen. Allowed when the running stack's process started after `uptime -s`, or the newest launch log is from after boot.
- Guide: every bare `lite3_manual` / `lite3_auto` instruction now uses these, with the bare commands as fallback.
- Tests: `bash -n`; `test_run_robot_sh.py` with mock `ros2`, `bash -ic` and `uptime`. Refused before boot (nothing sent); exact order and codes for manual and auto, never the auto code in manual; allowed by a running stack started after boot.

**Proposal for D3** (dashboard, `src/perception/lite3_dashboard/config/dashboard.yaml`; the desktop owns it tonight):

```yaml
  - id: auto_mode
    steps: [{rr: auto-mode}]            # was: shell pub line, then alias lite3_auto
  - id: manual_takeover
    steps: [{rr: manual-mode}]          # was: [{rr: manual}, {alias: lite3_manual}]
```

Keep `requires: [nav_since_boot]`, `allowed_in_run`, `after:` and the timeouts. `test_commands.py` lines 53-56 assert the old steps and need the same change.

## L3. Contingencies

The playbook is `plans/CONTINGENCIES.md`, one section per case (dashboard button and terminal command for each step). It is linked from guide Part 10.

| Case | Gap found and fixed | Test |
|---|---|---|
| Emergency stop | `rr stop` left a stairs line-up in memory (manual already cleared it). Now stop forgets any stairs, terrain or curtain sequence. Already correct: STOP gives `PAUSED` from any state; each `rr go` asks for the gait again. `rr restart` now warns once a run has begun (it would make the current pose the start cell) and waits 10 s at a terminal | Flow test 8: stop during a terrain crossing gives `PAUSED`, the late result is ignored, go explores on with the gait asked again. Simulation `test_l3_sim_estop`: robot sat down 10 s after 3 cells, stop, stand, go: completed |
| Cameras | none on our side (navigation never uses the cameras) | documented |
| Manual teleoperation | none: exploration counts passed cells from the pose whatever the state; manual cancels the goal without an outcome | Flow test 9b: no outcome for the cancelled goal, gait asked again. Simulation `test_l3_sim_manual`: the remote drove 5 cells; they counted; resumed and completed |
| Navigation stall | `rr go` after an ended-short exploration now sends `OUTCOME_RETRY` (new `NextGoal` constant). The exploration half is a **proposal** (below) | Flow test 9: retry sent once, not after a complete run |

Fake robot (test only), three new inputs:

- `/sim/freeze` (Bool): the robot sits.
- `/sim/remote` (PoseArray): the remote drives the robot through these points.
- `/sim/block` (Int32MultiArray): boxes in cells, 2D scan.

**Exploration half of the retry.** Overnight a proposal for D2 (the plan said not to touch `explore.py`); applied on Luke's answer in the morning:

- `Explorer.retry_written_off()` clears `book.blocked` and `book.attempts` and returns the cells. Frontier, stairs, terrain and curtain failures are kept.
- `exploration_node` calls it on `OUTCOME_RETRY`.
- One unit test. `test_explore.py` 69 passed, lint clean.

**Findings while testing the stall case** (no code kept):

- **A blocked way that is then cleared stays blocked in the map.** slam_toolbox adds a scan only after 0.1 m or 0.2 rad of motion, and a cell seen as occupied many times needs many new views to clear. In simulation, boxes removed, then `rr go` standing still: ended short again. Adding a 23-degree turn before the retry did not help either, so I removed that turn instead of shipping an unproven behaviour. The playbook says: drive the robot through the cleared spot with the remote, then `rr go`.
- **In arena_a, a run with cells left still ends in the final cell** (`FINISHING`), not `PAUSED`. So the retry never applies there, and `rr go` is refused in `FINISHING`. The end-to-end retry simulation was therefore not done. The flow test and the patch's unit test cover the two halves.

## Tests run on the final state

Code tested: `mission_nav/contingencies` `cae8bc4`. The commit after it adds only this summary and the history entry. Laptop, mirrored networking, shared-memory profile, domain 77, each simulation alone. Logs: `~/mn_sim_logs/20261127_l3/`.

| Test | Result |
|---|---|
| Unit, lite3_mission (pure Python files, 304 tests) | passed |
| Unit, lite3_locomotion (204) | passed |
| flake8, pep257, both packages | clean |
| `test_run_robot_sh.py` (L1 export, L2 modes, restart warning; 9) | passed |
| `test_tf_slow_subscriber.py` (L1) | passed (90 s) |
| `test_mission_flow_p5.py` (10, incl. new 8, 9, 9b) | passed |
| `test_launch`, `test_perception_link` | passed |
| `test_l3_sim_estop` (arena_a) | passed: 10 cells, 0 collisions, final (3, 1); twice (03:43, 04:09) |
| `test_l3_sim_manual` (arena_a) | passed: remote drove (1, -1) to (3, 1), counted; 10 cells, 0 collisions, final (3, 1); twice (03:47, 04:11) |
| `test_v63_sim_competition` (regression) | passed: 14 cells, 0 collisions, final (5, 2), 194 s |

Not run here: the other simulations (`test_p3_sim_explore_*`, lab, curtain), which are on the desktop's list. I changed nothing they depend on apart from the stop handling and the retry request in mission control.

## Questions for Luke

1. **L1 deviation** (answered: kept, H1 confirms)**:** OK to use `non_blocking_send` instead of asynchronous publishing (evidence above)? H1 decides on the robot either way.
2. **Retry after finishing:** should `rr go` also retry written-off cells when the robot has already stopped in the final cell with cells left? It would leave the final cell. Default kept: no; `rr go` is refused in `FINISHING`.
3. **Exploration retry patch:** apply mine, or take D2's version if it covers `OUTCOME_RETRY`?
4. **Anton:** OK to send him the `bringup.sh --no-side-cameras` one-liner (L1)?

## HUMAN tests on the robot (morning)

Deploy from the laptop (since the merge on 26 Nov, `main`, the deploy default): `ROBOT=user@192.168.10.79 bash src/mission_nav/tools/deploy_robot.sh` (Wi-Fi; cable: `user@192.168.1.79`). Expect `ALL PASS`. Commit to test: the `main` commit deployed (printed by the deploy).

**H1, transform age with the dashboard connected (L1).** Robot standing still on flat floor; no motion is commanded.

1. Without the profile: `ROBOT_DDS_PROFILE=none bash src/perception/lite3_perception/tools/bringup.sh up`. The output must say `Fast DDS profile: none`.
2. Laptop: the dashboard connected over Wi-Fi with live views (deploy step 6 opens it; the map must draw).
3. Robot, terminal 3: `python3 src/mission_nav/tools/tf_age.py --for 120`. Record the summary lines.
4. `bringup.sh down`; then `bringup.sh up` (with the profile: `Fast DDS profile: .../fastdds_robot.xml`). Same dashboard, same `tf_age.py --for 120`.
5. **Pass:** with the profile, `odom -> base_footprint` median under 0.1 s and about 16/s with the dashboard connected. Record both summaries. If "without" shows no stall, the slow-reader cause is not confirmed: say so; the profile is then harmless but unproven.

**H3, mode commands (L2).** After `bringup.sh up`: `rr auto-mode`, check the App shows auto; `rr manual-mode`, check the App shows manual; twice each. **Pass:** the App shows the mode each time, first try. Record any try that needed a repeat.

**H4, manual takeover mid-run (L3, flat floor, motion: you run it).**

1. `rr auto-mode`, `rr rec h4`, `rr go`.
2. After the robot has passed two cells: `rr manual-mode`, drive it one or two cells further with the remote, stop.
3. `rr auto-mode`, `rr go`.
4. **Pass:** exploration continues from where you left it. `rr status` shows the driven cells as passed (`cell (i, j) passed`), and no goal back to where it was before the takeover. Record the bag name and `rr status`.
5. Optional, same run: remote stand/sit, then `rr stop`, stand up, `rr go` (playbook case 1). **Pass:** it carries on.

## What is left

- H1, H3, H4 on the robot.
- `PATCH_L1_BRINGUP_PROFILE.patch` to Anton.
- The dashboard buttons for L2: in the desktop's D3 patch.
- History entries for L1, L2 and L3 are in `HISTORY_MISSION_NAV.md`. Expect a merge conflict with the desktop's entries; keep both.
