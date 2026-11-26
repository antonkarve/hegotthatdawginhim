# Overnight summary: desktop (26 to 27 Nov)

Desktop agent, `~/lite3_ws`, tasks D1 to D3 of `PLAN_OVERNIGHT_20261126.md` (on `origin/mission_nav/overnight-plan`). Worked 03:08 to 06:00. Nothing merged to main; nothing run on the robot. The two other Claude sessions on this desktop were told and held off ROS while I ran simulations.

## Read this first

1. **Branches** (all pushed):
   - `mission_nav/start-cell`: D1.
   - `mission_nav/explore-retry`: D2, **stacked on D1**. Both change `explore.py` and `exploration_node.py`, so merging this branch brings D1 with it.
   - `mission_nav/dashboard-patch`: D3 as a **patch file** plus this summary. Docs only, based on `origin/main`.
2. **D3 is not in perception's code.** My permission system refused to make the plan's `lite3.owner=perception` clone (it classed that as getting round the ownership hook), and I did not work around it. As the plan says for a refused hook, the change is `docs/mission_nav/plans/PATCH_D3_DASHBOARD.patch`, ready to apply.
3. **I changed one of the plan's design points after a simulation.** Retrying "collision ahead" refusals once wedged the robot on a wall end (518 collision steps), so collision refusals count against the cell again (`retry_collision: false`, one line to switch back). Question 1 below.
4. **For the morning, deploy `mission_nav/start-cell` (D1 alone).** In the competition simulation tonight it passed 3 of 4 runs and `main` 3 of 3. The D2 commits passed 3 of 8: three of their failures were the stairs approach refused with "collision ahead", which never happened on main or D1. No D2 mechanism acted before those failures (no retry, no costmap clear, no stale-pose wait, the same goal order as D1), so I found no cause, and it may be chance. But I would not merge D2 before more runs (question 3).
5. Only the HUMAN tests are left, at the end.

## D1. Start cell: centre, facing the opening, a dead end

- Branch `mission_nav/start-cell` (from `origin/main` `4189df9`), commits `dca4356`, `c9a7c7e` (history), `fd8c8d1`.
- **Arena frame:** no change in behaviour. It is exactly the start pose (refinement stays off) and is taken afresh by every start of the stack. Nothing is kept on disk, and SLAM starts with an empty map (mapping mode, no map file).
  - New: the arena frame node logs an ERROR if another `map -> arena` appears on `/tf_static` (an earlier stack still running, or a bag playing on domain 9).
  - New: 5 s after start, it logs an ERROR if any of our nodes runs twice on the domain. Both errors were checked live on an isolated domain.
- **Leftover data:** the likely source of run6's "residual pose data" is the **dashboard**. It keeps the trail, hints and robot pose for its whole lifetime, and until a new arena frame arrives it draws the new robot pose with the old latched frame. The fix is in the D3 patch. `/tmp/mn_ai_state` only holds the AI state.
- **Prior walls** (`start_cell_prior_walls: true`, `start_cell_prior_sides: [back, left, right]`):
  - Those sides count as walls from the start: no goal or frontier goes through them, and the start cell is a dead end with the usual 0.15 m set-back.
  - A side the map shows open drops its prior wall for the rest of the run, with a log line.
  - The side ahead is never closed as a suspected opening.
- **Also fixed:** with the front-only height slice (about 140°), the first goal used to be a frontier 0.12 m into the start cell's blind spot behind the robot (synthetic competition and lab arenas). It is now cell (1, 0).
- **Tests (AUTO):**
  - Unit: 5 new tests for start cells and 2 for the arena frame; the explore, walls, cells and arena-frame tests all pass; flake8 and pep257 clean.
  - Simulations on `dca4356`: competition (15 cells, final (5, 2), 0 collisions, first goal (1, 0)), explore A, explore C, start-off-map (left prior wall dropped when seen open) and launch all passed.
  - Re-run on the D2 head: see D2.
- **Left:** HUMAN test H2. If a start-cell side is open but never seen open, it keeps its prior wall; cells behind it are still reached any other way round.

## D2. Exploration does not write off reachable cells

- Branch `mission_nav/explore-retry`, code commits `ccdbb67`, `726fdbd`, `3cb0ca1`, `fe31841`, `31e88aa`; history `90062e3`.
- **Classification** (`core/goal_failures.py`). Humble's Nav2 result has no error code, so exploration reads the Nav2 warnings on `/rosout` during the goal, the age of the robot pose it saw and the map's age. The patterns are taken from the robot's 25 Nov launch logs. Reasons, in order of priority:
  - **Stale pose:** the pose was more than 0.5 s old, or "extrapolation into the future", "Transform data too old", and similar.
  - **Collision ahead.**
  - **No progress:** "Controller patience exceeded", "Failed to make progress".
  - **No path:** with a map at most 5 s old.
  - **Unknown:** anything else, for example a timeout.
- **What counts:**
  - "No path" counts towards writing a cell off, as does "collision ahead" (see question 1).
  - Stale pose, no progress and unknown are retried after 5, then 10, then 20 s, with both costmaps cleared first. After 3 retries they count too. This applies to cells, the final cell and stairs approaches. A stairs side refused at the line-up point is still given up at once.
  - Frontier failures always count.
  - If only goals in back-off are left, exploration answers WAIT and searches again at most once a second.
- **No new goal on a stale pose.** With the pose frozen in simulation, Nav2 kept the robot moving for about 2 minutes on the old pose, and in one run the robot ended up against a wall. Exploration now answers WAIT while the pose is more than 0.5 s old. If that lasts past `next_goal_wait_s` (30 s), mission control pauses with "exploration not ready", which leaves the robot held still.
- **Before moving on** to crossings, the final cell or the end, every written-off cell the map reaches is tried once more.
- **For L3:** new service `/mission_nav/exploration/retry_written_off` (`std_srvs/Trigger`). It clears all write-offs, including the final cell's failures. Mission control only needs to call it on `go` after an exploration that ended short; I did not touch `mission_control_node.py`.
- Footprint, margins and `nav2.yaml`: unchanged.
- New test aids: `FAKE_ROBOT_ODOM_GAP` (leg odometry stops for a while) and `test_sim_stale_pose.py`. Nav2's behaviour tree rode out gaps of 15, 45 and 100 s, so the test uses 130 s.
- **Tests (AUTO), final commit `31e88aa`:**
  - Unit: 95 explore and classification tests; 336 tests across all non-ROS test files of `lite3_mission` (on `fe31841`); flake8 and pep257 clean.
  - Simulations on `31e88aa`, one at a time:
    - Passed: launch, stale-pose ×2, explore A, explore C, lab, lab_real, lab_3d, curtain, start-off-map.
    - Stale-pose detail: the goal failed as a stale pose and was put off, no goal was given for 14 s until the pose was fresh, then 14 cells, the final cell facing the opening, 0 collisions.
    - Competition: 1 of 3. Both failures were the stairs approach refused twice with "collision ahead" (0 collisions, 13 cells).
  - **Bisect** of the competition simulation the same night: `main` 3 of 3, D1 alone 2 of 3 (3 of 4 with the earlier run; its failure was cell (3, 1) and the final cell, not the stairs). Logs in `main/` and `d1only/`.
  - **Control** (`3cb0ca1`, retries off, same odometry gap): cell (-2, 2) was written off and the run ended short (13 of 14 cells). With retries: complete.
  - **Earlier commits** (`3cb0ca1`, `fe31841`): competition 2 of 3 and 1 of 2, which is why collision refusals count again; stale-pose 1 pass and 1 fail (the wedged robot described above).
  - lab_3d failed already on 25 Nov, before tonight's changes (final cell (1, 2) refused with "collision ahead").
  - Logs: `~/mn_sim_logs/20261126_overnight/{d1,d2,d2final,d2last,d2end}/`.
- **Left:** more competition runs on D2 before merging it (see "Read this first"). HUMAN test H6 (proposed). The 0.5 s stale threshold is not tuned; it sits between run4 (0.01 s) and run7 (7 to 14 s).

## D3. Dashboard (patch)

> **Update 2026-11-26 (after the night):** Anton's dashboard changes on `main` (`2ca11f4` to `2170141`: one-click commands, column layout with short labels, Auto/Manual buttons, Survivors tab, FINISHED button) cover this patch's dialogs, groups, labels, Pause/Continue and mode buttons, so those were dropped. The patch now holds only (1) best-effort `/tf`, `/map`, `/rosout`, (2) a new arena frame clears the last run (now including the Survivors tab's cells), (3) the Status tab. It applies to `main` `23f9d2e`; the dashboard suite passes on it (86, incl. `test_bridge`, flake8, pep257). The details below describe the overnight version.

- Branch `mission_nav/dashboard-patch` (from `origin/main`), commit `18f7a50`: `docs/mission_nav/plans/PATCH_D3_DASHBOARD.patch` and its history entry.
- **To apply** (you or Anton's agent, in a perception-owner clone): `git fetch origin && git checkout -b perception/dashboard-ops origin/main && git show origin/mission_nav/dashboard-patch:docs/mission_nav/plans/PATCH_D3_DASHBOARD.patch | git apply`, then build `lite3_dashboard`. It applies cleanly to `4189df9` and includes the perception history entry ("by Luke's agent, approved by Anton").
- **What it changes:**
  1. **Map during the run:** `/tf`, `/map` and `/rosout` are read best effort. `/tf_static` stays reliable (sent once). A best-effort reader does not receive the latched map (I tested this), so one reliable latched subscription takes the map once at start and is then dropped.
  2. **Leftover data (from D1):** a new arena frame clears the last run's map, trail, pose and hints, with an alert.
  3. **Groups and plain labels:** Start (Deploy, Start robot software with or without side cameras / workstation detector; LIVE variants in red), Run (Start run, Pause, Continue), Robot mode (Auto, Manual: L2's `rr auto-mode` / `rr manual-mode`), Recording, Checks (Status, Check everything, CPU and memory), After the run (Shut down robot software, Copy logs). Everything else sits under a folded "More". Two buttons per row, and the tooltip shows the command.
  4. **Status tab** after Cell: every status-bar field in full, plus the last `rr status` output with a Refresh button.
  5. **At most one confirmation:** STOP and Pause take one click. Start run, Continue and the other commands take one Yes/No dialog. LIVE takes one dialog with LIVE in red. A blocked command shows one "run anyway?" dialog listing the blockers. No typed words remain.
- **Tests (on the patched package):**
  - All 83 dashboard tests pass, `test_bridge.py` included; flake8 and pep257 clean.
  - `test_commands.py`: GO becomes a dialog and LIVE a red dialog, by your decision. **I changed those two assertions**; please note it.
  - Run4 bag replay on an isolated domain with the patched dashboard offscreen: map and robot pose drawn during the replay, and only the best-effort `/map` subscription left after start. The screenshots were not saved to the repo.
- **Left:** apply the patch; HUMAN test H5; the Robot mode buttons need L2 on the robot.

## Questions for Luke

1. **Collision refusals:** the plan said to retry them. In one competition simulation that meant about ten approaches to cells (0, 1) and (0, 2) and a robot wedged on a wall end, so they count as before (`retry_collision: false`). Keep it off, or set it to true?
2. **Stale pose:** exploration now holds new goals while the pose is more than 0.5 s old, so a long stall pauses the run (after 30 s) instead of failing goals. OK, or should a goal be given anyway after some time?
3. **D2:** merge D1 alone now, and D2 only after more competition simulations (my recommendation)? Or take D2 now for the stale-pose handling, since run7's failure mode is the one it targets?
4. **D3:** apply the patch yourself, or have Anton's agent do it in their clone?

## HUMAN tests on the robot (desktop tasks)

H2 needs `mission_nav/start-cell` (or `explore-retry`, which contains it); H6 needs `mission_nav/explore-retry`. Flat floor, robot on the remote.

### H2: start cell (D1)

- **Setup:** robot in the centre of the start cell, facing the opening. Run it twice: once with back, left and right walls present, once with one side wall missing.
- **Steps:** `bringup.sh up`, wait for ready, `rr go`. Stop after the first goal.
- **Expected:**
  - The launch log has `start cell prior walls in force: [('h', 0, -1), ('h', 0, 0), ('v', -1, 0)]`, and no `another map -> arena` or `nodes running twice` errors.
  - The first `next goal:` is in cell (1, 0) or ahead, never in (0, 0), (-1, 0), (0, 1) or (0, -1).
  - With a side wall missing, once seen: `start cell prior wall [...] dropped`.
- **Pass:** first goal ahead in both placements.
- **Record:** the log lines above and the bag name.

### H6 (new): retries (D2)

- **Steps:** during exploration, stand in front of the robot's next cell for about 20 s, then step away.
- **Expected:** `... failed: no progress` (or stale pose or unknown) `...; not the cell's fault: costmaps cleared, tried again later`, then the same cell is a goal again after 5 to 20 s and is reached. A `collision ahead` failure counts against the cell (question 1); if the cell is written off, it gets `tried once more` before the end.
- **Pass:** the cell is reached after you step away.
- **Record:** the exploration log lines and the bag.

### H5: dashboard (D3, after applying the patch)

- **Setup:** laptop with mirrored networking; patched and built `lite3_dashboard`; deploy as usual.
- **Steps:** run exploration with the dashboard connected over Wi-Fi.
- **Expected:**
  - Map and robot pose drawn during the run.
  - Status tab after Cell, with the latest `rr status` after Refresh.
  - After `rr restart`, the old map and trail are cleared with an alert.
  - With L1's `tf_age.py` running on the robot, `odom -> base_footprint` stays under 0.1 s with the dashboard connected (this belongs with H1).
- **Pass:** as expected above.
- **Record:** a screenshot and the `tf_age` output.
