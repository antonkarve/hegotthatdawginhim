# Overnight work plan, 26 to 27 Nov (laptop and desktop agents)

Luke is asleep. Two machines work in parallel, each on its own branches. **Nothing is merged to main and nothing runs on the robot**: the agents leave branches, test results and a morning summary; Luke reviews, merges and runs the HUMAN tests on the robot. The competition is on 27 Nov, so every task is time-boxed and ordered by value: stop a task at its time box and report what is done.

Decisions taken with Luke (26 Nov, before he slept):

- Dashboard: Anton approved changes by our agents (log it in both histories).
- Start cell: prior walls plus a frame snapped to the start pose (option "Prior walls + frame snap").
- Costmap: retry logic only; the 0.57 x 0.39 m footprint and the keepout margin stay as they are.
- Merging: branches only.

## 0. Rules for both agents

- Read `AGENTS.md`, `CLAUDE.md`, `src/mission_nav/CLAUDE.md`, this plan, and the last ten entries of `HISTORY_MISSION_NAV.md` first.
- Start each branch from the latest `origin/main` (`4189df9` or later). Pull `mission_nav/wifi-peers` in first if you need it (task L1 does).
- One branch per task group, named below. Commit after each working step; push after each commit (`git push -u origin <branch>`). Never force-push; if a push is refused, push under a new name and say so.
- Commit message format `mission_nav: <imperative>` (`perception: ...` for the dashboard), ending with the attribution trailer the session gives you.
- Every change gets AUTO tests; run them before pushing. Simulations each alone, isolated domain (`ROS_LOCALHOST_ONLY=1`, a domain other than 9); on the laptop, mirrored networking is now on, so use the shared-memory profile from `src/mission_nav/CLAUDE.md`.
- Log every task in `HISTORY_MISSION_NAV.md` (format of `AGENTS.md` section 7). Both machines append to it, so expect a conflict at merge time; that is fine.
- Do not touch the robot (`192.168.10.79` / `192.168.1.79`), the workstation or the System Computer. No `sudo`, no installs.
- If something in this plan is ambiguous, choose the safer reading, write the question in the morning summary, and carry on with the next task.
- At the end (or at 07:00 local, whichever is first): write `docs/mission_nav/plans/OVERNIGHT_SUMMARY_<machine>.md` on your last branch: per task, branch and commit, what changed, tests and results, what is left, questions for Luke, and the HUMAN tests needed on the robot.

## 1. Who does what

| Machine | Strengths | Tasks | Branches |
|---|---|---|---|
| **Laptop** (`~/hegotthatdawginhim`, no Gazebo) | 2D simulations, launch tests | L1 robot DDS profile, L2 manual mode, L3 contingencies (software and playbook) | `mission_nav/async-dds`, `mission_nav/contingencies` |
| **Desktop** (`~/lite3_ws`, 16 cores, Gazebo) | 3D and Gazebo simulations, full suite | D1 start cell, D2 exploration retries, then D3 dashboard in a separate clone | `mission_nav/start-cell`, `mission_nav/explore-retry`, `perception/dashboard-ops` |

Files are split so the branches do not collide: the laptop owns `tools/`, `lite3_locomotion/` and the guide; the desktop owns `lite3_mission/core/explore.py`, `cells.py`, `arena_frame*`, `exploration_node.py`, `stairs_registry_node.py` and the dashboard. `mission_control_node.py` belongs to L3; D1/D2 only read it. If a task really needs a file of the other machine, write the change into the summary instead.

## 2. Laptop tasks

### L1. Our robot stack cannot be stalled by a slow subscriber (time box 2 h)

Why: in run6 and run7 (26 Nov) `odom_bridge` published `odom -> base_footprint` stamped 7 to 14 s late at about 3 Hz (run4: 0.01 s, 16 Hz) while `/leg_odom2` arrived on time; Nav2 then failed every goal (`extrapolation into the future`, `Controller patience exceeded`). Both runs had the dashboard on the laptop subscribing to `/tf` and `/map` reliably over Wi-Fi; run4 had no remote subscriber. Likely cause: Fast DDS synchronous publishing blocks `publish()` on a slow reliable reader (inference, not yet a controlled test).

- Base the branch on `origin/main` merged with `mission_nav/wifi-peers` (the peers profile and step 6 changes are needed and still unmerged).
- New `src/mission_nav/tools/fastdds_robot.xml`: default participant profile with **asynchronous publish mode** for data writers (Fast DDS 2.6: `<data_writer>` profile with `<publishMode><kind>ASYNCHRONOUS</kind></publishMode>`; check every element with the parser as done for `fastdds_wifi_peers.xml`: run a ROS command with the profile and require no `XMLPARSER Error`). Keep the shared-memory and UDP transports as default (do not set `useBuiltinTransports` false), so local traffic on the NUC is unchanged.
- `tools/run_robot.sh`: export `FASTRTPS_DEFAULT_PROFILES_FILE` to that file for the stacks it starts (`up`, `perception up`, `rec`), unless the operator has set one. Note that `bringup.sh` calls `run_robot.sh`, so it inherits it.
- Test (AUTO, new): a launch test with `odom_bridge` publishing `/tf` and a deliberately slow reliable subscriber (a node that sleeps in its `/tf` callback, or one reached through a throttled UDP path if that is simpler) on an isolated domain; measure the age of `odom -> base_footprint` as seen by a third, fast listener, with and without the profile. Pass: with the profile the median age stays under 0.1 s. If the stall cannot be reproduced locally, say so plainly; do not claim the fix works.
- Also: a short tool `tools/tf_age.py` that prints the age and rate of `odom -> base_footprint` and `map -> odom` live (for the morning test, H1).
- Guide: Part 6/7 note: until H1 passes, close the dashboard or run it with `--no-ros` during runs over Wi-Fi.

### L2. Manual mode registers reliably (time box 45 min)

Why (Luke): `lite3_manual` sometimes needs the `ros2 topic pub` line before it registers, as `lite3_auto` does in the guide.

- Confirmed with Luke: the pub line is the same form as the auto-mode line but with the **manual** code: `ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716738, size: 0, type: 0}"` (553716738 = `0x21010C02`, the code in the robot's `lite3_manual` alias, `~/.bashrc` line 138 on 25 Nov), then the alias. The auto line uses 553716739 = `0x21010C03`, the code in `lite3_auto`; never send the auto line before manual.
- `run_robot.sh`: new `rr manual-mode` (and `rr auto-mode`): sends the pub line, then the alias (`bash -ic lite3_manual`), with our output off first for manual (`rr manual`). It must refuse, as the dashboard does, if our stack has not started since boot (the first-publisher QoS trap: stack pid start time vs `uptime -s`).
- Guide and the dashboard command table (via D3) use these instead of the bare aliases.
- Tests: `bash -n`; a unit-style test that the commands are formed as expected (mock `ros2`/`bash` on PATH).

### L3. Contingencies (time box 3 h)

For each case: how the operator sees it, what to press, what the software does, how the run continues; then fix gaps and test them in simulation. Write the operator side as `docs/mission_nav/plans/CONTINGENCIES.md` (one page per case, dashboard buttons and terminal fallback), linked from the guide.

| Case | Check and implement | Simulation test |
|---|---|---|
| Emergency stop (remote stand/sit or soft e-stop) during a run | After the robot sits and is stood up again, `rr go` resumes exploration from the current pose with the map kept; the gait is re-requested; mission state is not left in ON_STAIRS / ON_TERRAIN / PUSHING_CURTAIN (abort to PAUSED, then EXPLORING on go). What `rr restart` would do (it takes the current pose as the new start cell: warn against it after a stop away from the start) | fake robot frozen for 10 s mid-run (new env option, e.g. `/sim/freeze`), then `rr go`-equivalent start: exploration completes, no collisions |
| One or more cameras not working | Before the run: `bringup.sh up --no-side-cameras`. Mid-run loss of a side camera: perception degrades (already); front camera loss: no detections, exploration continues; dashboard alert. Nothing to implement on our side unless a gap is found | none (perception's); document |
| Manual teleoperation | Entering manual uses L2's `rr manual-mode` (our output off, manual pub line, alias). `MANUAL` then back to auto: exploration resumes from where the remote left the robot, cells passed meanwhile are counted (the robot may be driven through cells), the map is kept (SLAM runs throughout). Check the dead-end and line-up logic does not use a stale goal | MANUAL state for 20 s while the fake robot is moved (`/sim/nudge`, several cells), then resume: completes |
| Navigation stalls | The escape step (automatic); then the operator: `rr stop`, drive out with the remote (manual case), `rr go`. If exploration has ended short with cells left (run4, run7): `rr go` retries the written-off cells once (Luke, 26 Nov): their failure counts are cleared and exploration resumes | exploration ended short in sim (block a corridor, then unblock), then retry: the cells are reached |

Branch `mission_nav/contingencies`. Owns `mission_control_node.py`; if a change is needed in `explore.py` (failure counts), coordinate through D2 (desktop): put the exact proposal in the summary unless D2 has finished and pushed.

## 3. Desktop tasks

First: `cd ~/lite3_ws && git fetch origin && git checkout main && git pull --ff-only` (the clone is on the old pre-rebase `mission_nav/integration-run`; do not use that branch), clean build.

### D1. The start cell: centre, facing the opening, a dead end (time box 2 h)

Decision (Luke): prior walls plus frame snap.

- Arena frame: exactly the start pose (centre of cell (0, 0), x towards the opening), with refinement off (current default, confirm), and reset on every bring-up: no state carried over from an earlier bring-up or a dashboard test elsewhere (run6, 26 Nov: "residual pose data" at the start after the dashboard was tested at another spot). Find where residual state can come from (the arena frame node's latched transform, SLAM's map if not restarted, `/tmp` files such as the AI state file, the dashboard's map cache) and make bring-up start clean or warn.
- Exploration (Luke: the operator guarantees the robot is placed facing an opening, but not all three other walls may be present): the side ahead of (0, 0) is always treated as open. Its back, left and right sides are **prior walls**: assumed from the start, before the lidar has seen them, so no goal or frontier goes through them and the start cell counts as a dead end (the existing set-back rule applies when returning to it); **but a side the map clearly shows open (free cells through the side, as the wall classifier judges it) overrides its prior wall**, so a missing wall never hides a real way out.
- Parameters in `mission_nav.yaml`: on by default (`start_cell_prior_walls: true`, sides back/left/right); lab layouts may switch it off.
- Tests: unit tests in `test_explore.py` (prior walls block frontiers behind the start; opening ahead is the only way out); simulations `test_v63_sim_competition`, `test_p3_sim_explore_a`, `_c`, `test_sim_start_off_map` pass.

### D2. Exploration does not write off reachable cells (time box 3 h)

Decision (Luke): retry logic, margins unchanged.

- Evidence: run4 and run7 ended short with cells "seen but not reached" (`goals failed`, `no safe path`); in run7 the goals failed because Nav2 had no current pose (transform 9 s old), not because the cells were blocked.
- Classify goal failures from Nav2's result and the logs available to exploration: stale transforms / controller patience with the robot not moving, planner "no path", collision refusals. Only planner "no path" with a fresh map counts towards blocking a cell; the others retry later (with a back-off and a cap), after a costmap clear and, if the robot is stuck, after the escape step has had a chance.
- Before ending exploration short, re-check every written-off cell once against the current map (a plan request) and retry those that now have a path.
- Keep the footprint and margins. Do not change `nav2.yaml` geometry.
- Tests: unit tests for the classification and retry; simulation with injected stale transforms (fake robot option delaying `/leg_odom2` stamps by several seconds for a while, or delaying odom_bridge output) showing cells are retried and reached afterwards; the competition arena and lab arenas as regression (`test_v63_sim_competition` x3, `lab`, `lab_real`, `lab_3d`, `curtain`). Report pass counts, not single runs.

### D3. Dashboard (time box 3 h, after D1 and D2 or when they are blocked)

Anton approved (Luke, 26 Nov). Our hook rejects commits to another section from a `mission_nav` clone, so: a **separate clone** `~/lite3_dash` with `git config lite3.owner perception`, branch `perception/dashboard-ops` from `origin/main`, history entries in `docs/perception/HISTORY_PERCEPTION.md` stating "by Luke's agent, approved by Anton". Do not use `--no-verify`; if the hook still refuses, stop and write the change as a patch file in our plans folder.

1. **Map during the run**: subscribe to `/tf`, `/tf_static` and `/map` **best effort** (TransformListener with a best-effort QoS; `/map` best effort keep-last 1 with transient local if supported, else volatile plus a re-request), so the robot never waits for the laptop (L1's cause). Check the map and robot pose still draw on the run4 replay (`ros2 bag play` on an isolated domain, as on 26 Nov).
2. **Human labels and tidier buttons**: group as Start (Deploy, Start robot software, with or without side cameras / workstation detector), Run (Start run, Pause, Continue, Stop), Robot mode (Auto, Manual, using L2's commands), Recording (Start, Stop), Checks (Status, CPU, Check everything), After the run (Shut down robot software, Copy logs). Plain words, the command shown in a tooltip.
3. **Status tab** beside Cell / Tasks / Alerts: the status bar's fields in full (link, stacks, mission state, commit, servers, CPU, recording, scoring mode, launch status), plus the latest `rr status` output.
4. **At most one confirmation click**: every button runs on one click or one click plus one confirmation dialog (no typed words such as GO or LIVE). Stop stays one click without confirmation. Live scoring keeps a confirmation dialog with the word LIVE in red in it.
5. Tests: `test_commands.py` and the existing dashboard tests pass; the run4 replay shows the map (screenshot via WSLg if possible, else describe).

## 4. Morning: Luke's checks on the robot (HUMAN)

| | Test | Pass |
|---|---|---|
| H1 | Our stack up (robot standing still), dashboard connected over Wi-Fi with live views, `tools/tf_age.py` running on the robot: without L1's profile, then with it | With the profile the transform age stays under 0.1 s with the dashboard connected |
| H2 | Start cell (D1): bring up on the start cell; exploration's first goal is through the opening; no goal behind | First goal ahead |
| H3 | `rr manual-mode` / `rr auto-mode` (L2) after the stack has started | App shows the mode each time, first try |
| H4 | One contingency from L3 on flat floor: manual takeover mid-run, then continue | Exploration continues from where the robot was left |
| H5 | Dashboard (D3): map visible during a run, buttons labelled, Status tab | As described |

## 5. Questions left for Luke (agents: assume the default in brackets)

Answered before Luke slept (26 Nov): L2 manual code, as in L2; D1 parameter, default on, prior walls overridable by an open side, front always open; L3 `rr go` after an ended-short exploration retries the written-off cells once; D3 the separate clone with `lite3.owner=perception` is approved. New questions: write them in the morning summary.
