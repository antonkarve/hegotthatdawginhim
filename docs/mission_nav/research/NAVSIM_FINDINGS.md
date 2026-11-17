# Navigation simulation findings (2026-11-15, updated 2026-11-17)

## 2026-11-17: booklet v5.1 re-run (`--layout cells51`) and executor fixes

**Read this first: time figures from 15 Nov are too slow.** Two simulator bugs, found while checking the results against the robot, were fixed today:

1. **Speed cap.** The executor advanced at most one planner waypoint per 0.5 s step. Waypoints are one planner cell apart, so the robot moved at most 0.1 m/s on the 0.05 m grid of the cell layouts (0.2 m/s on the 0.1 m grid of the first study) whatever `speed_mps` said, and paid turning time at every 45 degree grid kink. Every 15 Nov run time, including "about 600 s per run" and "visit every cell 1220 s", is inflated by roughly 2-3x. The executor now follows the path at the set speed with a 0.3 m lookahead, turns gradually at `turn_rps`, and drops waypoints already passed (0 wall crossings in 600 runs).
2. **Cell attempts.** A periodic replan (every 3 s) that re-chose the cell already being driven to counted as a new attempt, so far cells were dropped after about 6 s. Attempts now count only for a new target.

Relative findings from 15 Nov (side cameras matter most, ToF is a safety sensor, the curtain is worth its points) are not affected by bug 1 in direction, but their time costs are. Re-run before quoting any 15 Nov time.

**How motion is modelled (unchanged):** no physics. The robot follows the planner path at `speed_mps` (0.3 m/s; 0.5 m/s in sensitivity runs), turns at `turn_rps` (0.5 rad/s old assumption; 0.9 rad/s here), half the turn time is charged when the heading changes while walking, stairs are a 25 s portal, the curtain push is 0.15 m/s. Real data for comparison, from `/leg_odom2` in the `lab_walk` bag (operator-driven, so not the robot's limits): walking speed 90th percentile 0.32 m/s, maximum 1.08 m/s; turning in place median 0.49 rad/s, 90th percentile 0.93 rad/s, maximum 2.7 rad/s. The "about 100 s for turning" in the first study was the total of one full turn (12.6 s at 0.5 rad/s) in each of about 8 rooms plus travel to a clear spot, not one turn.

**v5.1 model changes:** 1.02 m cells (booklet p. 13); 4 terrain cells (p. 16); front colour camera 69.6 deg (SPEC 3); the cell grid comes from the `arena` frame (`known_grid`) instead of being estimated from walls; a `pass_centres` mode implements SPEC 7.3 (a cell counts once the robot passes within 0.25 m of its centre); new metric `cells_passed_frac` checks that rule on the true grid; `nav_points_v51` scores terrain 5 each, stairs 20, curtain 15, stop in the final cell 10. Time limit 360 s (p. 4), detour budget 90 s. Arena sizes: **tiny** 4-5 x 3-4 cells (12-20 cells in total, 7-18 open, mean 11; the owner's assumption of 2026-11-17 that the real arena has under 20 cells), plus **small** 6-8 x 5-6 (about 32 open) and **large** 10-14 x 7-10 (about 90 open) for comparison. On tiny grids the generator falls back to placing the curtain between any two unfurnished cells other than the start and the final cell, and holds about 3 terrain cells instead of 4 (few cells have two open sides). Still assumed: stairs span two cells (SPEC 1 says one), the Drone Launch Area is recognised within 4 m (SPEC now has mission_nav detect the final cell's opening), perception ranges and rates as before.

30 arenas per row, paired. "Done" = reached the final cell within the limit. Full table: `results/cells51/summary.md`.

| Arena | Configuration | Done | Time (s) | Cell centres passed | Rooms seen | Nav points (of 65) |
|---|---|---|---|---|---|---|
| **tiny** | lidar frontiers only | 97 % | 101 | 59 % | 85 % | 54 |
| **tiny** | frontiers + camera-coverage goals | 100 % | 114 | 62 % | 91 % | 57 |
| **tiny** | every cell centre (SPEC 7.3), 0.5 rad/s, centre turn | 100 % | 175 | 99 % | 98 % | 60 |
| **tiny** | every cell centre, 0.9 rad/s, no turn (no time limit gives the same) | 100 % | 148 | 98 % | 96 % | 59 |
| **tiny** | every cell centre, 0.5 m/s | 93 % | 129 | 94 % | 94 % | 57 |
| small | lidar frontiers only | 97 % | 214 | 40 % | 80 % | 59 |
| small | frontiers + camera-coverage goals | 100 % | 254 | 45 % | 87 % | 62 |
| small | every cell centre (SPEC 7.3), 0.5 rad/s, centre turn | 87 % | 321 | 70 % | 82 % | 58 |
| small | every cell centre, 0.9 rad/s, no turn | 100 % | 304 | 80 % | 90 % | 63 |
| small | every cell centre, no time limit | 100 % | 370 | 100 % | 98 % | 64 |
| small | every cell centre, 0.5 m/s | 100 % | 285 | 94 % | 93 % | 64 |
| small | every cell centre, 0.5 m/s, no time limit | 100 % | 303 | 100 % | 97 % | 64 |
| large | lidar frontiers only | 67 % | 327 | 24 % | 63 % | 50 |
| large | frontiers + camera-coverage goals, 0.9 rad/s | 73 % | 328 | 27 % | 58 % | 48 |
| large | every cell centre, 0.9 rad/s, no turn | 17 % | 354 | 43 % | 48 % | 23 |
| large | every cell centre, no time limit | 100 % | 885 | 99 % | 98 % | 65 |
| large | lidar frontiers only, 0.5 m/s | 97 % | 290 | 35 % | 75 % | 60 |
| large | every cell centre, 0.5 m/s | 50 % | 339 | 51 % | 57 % | 40 |
| large | every cell centre, 0.5 m/s, no time limit | 100 % | 651 | 100 % | 97 % | 65 |

Findings:

0. **For the expected arena (under 20 cells), SPEC 7.3 cell coverage fits easily**: every reachable cell centre in 148-175 s at 0.3 m/s, about half the run, with 100 % completion. It costs 35-75 s more than lidar frontiers and raises rooms seen from 85 % to 96-98 % and navigation points from 54 to 59-60, because frontiers alone skip the curtain and terrain cells more often. Recommended P3 exploration: frontiers plus explicit cell-centre goals (`pass_centres`), no centre turn. The 0.5 m/s row completes slightly less often (93 %, one run short of the final cell); walking speed is not the constraint here.
1. **SPEC 7.3 cell coverage fits in 360 s only on a small arena.** About 32 open cells: every centre in 300-370 s at 0.3 m/s, 285-303 s at 0.5 m/s. About 90 open cells: 650-890 s, two to three times the run.
2. **On a large arena, chasing every cell costs the run.** Within 360 s it reaches the final cell in 17-50 % of runs against 67-97 % for lidar frontiers, and scores fewer navigation points (23-40 against 50-60), because stairs, curtain and terrain are reached late or not at all. The booklet's completion (time bonus, 10 for stopping in the final cell) and the drone launch also have to fit in the same 6 minutes.
3. **Walking speed is the strongest lever.** 0.3 to 0.5 m/s cuts small-arena full coverage from 370 to 303 s and lifts large-arena completion with frontiers from 67 to 97 %. Recoveries rise at 0.5 m/s (0.4-0.9 per run), so the speed Nav2 can hold safely in 1 m cells must be measured.
4. **The turn on the spot is no longer a factor**: with camera-coverage goals the centre turn almost never triggers (identical rows with and without it). Turn rate still matters through heading changes on the 1 m grid (0.5 to 0.9 rad/s: 254 to 235 s small, 47 to 73 % completion large).
5. **Lidar exploration alone passes only 24-42 % of cell centres** but sees 63-83 % of rooms: cameras cover cells from neighbouring cells, so "pass within 0.25 m" is a much stricter rule than "the cameras saw it".

Implication for SPEC 7.3 (agreed 2026-11-17): with the expected arena of under 20 cells the rule stands as agreed (finding 0). Only if the real arena turns out to have more than about 40 open cells "every cell centre" cannot be met with time left to finish. Options to take to perception: make it a time-boxed goal (cover cells in order, stop at a budget and finish), or count a cell as covered once the cameras have seen it from close (the 15 Nov proposal). Decide once the practice-arena size is known; re-run with `python3 run.py --out <dir> --layout cells51 --seeds 30 --jobs 14` (about 7 minutes on 14 cores).

---

## 2026-11-15 studies (time figures affected by the speed cap above)

**Sensors (owner plan, same day): two global-shutter side cameras and a front ToF.** Modelled: front RGB 90 deg / 4 m (rolling shutter assumed: detection halves above 0.3 rad/s yaw rate), side cameras 110 deg / 3 m (global shutter), VL53L7CX ToF pitched down (floor footprint 0.15-1.2 m, 60 deg; mount assumed). Terrain severity mild/moderate/severe (3/7/12 cm, safe 0.25/0.15/0.08 m/s, assumed) and 2-4 low debris items (4-9 cm) per course. 30 grid courses, paired against the full set:

| Configuration | Time | Points | Rooms seen | Hazards per run |
|---|---|---|---|---|
| full set | 603 s | 152 | 88 % | none |
| front camera only | +80 s | -23 | 68 % (2 runs failed) | none |
| side cameras rolling shutter | +16 s | +1 | 88 % | none |
| no ToF | +0 s | -1 | 86 % | 1.6 trips, 2.7 too-fast terrain steps, 0.07 stairs aborts |

Side cameras are the largest single contributor to perception scoring; the ToF is a safety sensor (terrain speed, low debris, stairs squaring). Clips: `viz.save_clip` draws the ToF footprint and terrain severity.

**Latest model: grid course of cells under 1 m (owner feedback, same day).** The robot walks a grid of cells; rooms have at least one full side open and hold printed images on walls or toy furniture 0.1-0.5 m tall; routes stay clear except for curtains (`arena.generate(seed, 'cells')`). Confirmed by the owner: the robot can turn inside a cell, walls block the cameras' view between cells, the room count is not known in advance, printed images may be in dead ends but are never blocked by objects. Still assumed: cells 0.75-0.95 m, arena 8-13 x 5-9.5 m, images readable within 2 m and 70 deg of square-on. 30 arenas, 8.2 rooms each, no path through a wall:

| Configuration | Time (s) | Points | Rooms seen | Completed |
|---|---|---|---|---|
| lidar frontiers only | 598 | 149 | 88 % | 100 % |
| + cell-coverage goals after frontiers | 599 | 149 | 87 % | 100 % |
| + cell-coverage goals interleaved | 620 | 150 | 87 % | 100 % |
| visit every cell | 1220 | 157 | 95 % | 100 % |
| curtain pushed only when needed | 582 | 141 | 88 % | 100 % |
| images readable only to 1.2 m | 715 | 148 | 86 % | 100 % |
| detection probability 0.3 | 603 | 143 | 82 % | 97 % |

- Lidar exploration alone sees about 88 % of rooms; coverage goals add nothing under these assumptions; exhaustive cell visits buy 8 points for about 10 minutes, and with no room count there is no signal that the last room was found.
- Perception reading range and detection rate dominate: measure them on the real camera.
- `rooms.lattice` recovers the cell pitch to 6 mm in 26/30 arenas; `grid_cells` finds room cells at 0.91 IoU (`pockets` 0.47).
- Nav2 costmap at 0.05 m: on a 0.1 m planner grid only 80 % of missions complete.
- Curtain for points: about +8 points for 16 s.
- Step-by-step explanation with animations: `viz.save_clip` on a run with `snapshot_every_s=1`; decisions and events are logged in `Mission.log`.

**Update, same day: rooms in the course are under 1 m x 1 m (owner).** The robot (0.61 x 0.39 m) cannot enter such rooms, so the second study models booths opening onto halls, inspected by camera from the doorway (`arena.generate(seed, 'small')`). Results, 30 arenas per configuration, all missions completed:

| Configuration | Time (s) | Points | Rooms viewed (of 7.9) |
|---|---|---|---|
| lidar frontiers only | 531 | 153 | 7.83 |
| nearest + camera coverage + booth inspection | 542 | 154 | 7.83 |
| room-first + camera coverage + booth inspection | 559 | 153 | 7.83 |
| utility | 584 | 152 | 7.63 |
| curtain pushed only when needed | 482 | 137 | 7.37 |
| lidar only, perception range 1.5 m | 526 | 143 | 7.47 |
| room-first, perception range 1.5 m | 616 | 149 | 7.50 |

- Room detection: the new `rooms.pockets` (share of 16 rays hitting a wall within 1 m, threshold 0.75) scores 0.89 IoU on partial maps; wall-line closing 0.74 (gap 0.65 m, wall stubs 0.15 m); published methods under 0.14. Booth openings and hall passages have similar widths, so gap closing alone is ambiguous.
- With perception working from 3-4 m, lidar exploration alone views 99.6 % of booths; inspection goals cost 10-27 s for no gain. At 1.5 m range, camera-coverage goals recover about 6 points (survivors) for about 90 s: keep them.
- Pushing the curtain for points: +16 points for 49 s.
- Viewpoints near booths can trap the robot inside inflated walls once fully mapped; viewpoints now require clearance and a recovery backs out (0.1 per run).
- SPEC 7.3 ("entered it and turned") cannot apply to rooms under 1 m; propose camera coverage of the room (e.g. 60 % of its cells seen within 3 m) and agree it with perception.

The first study below (rooms of several metres) is kept for larger rooms and halls; its map-alignment finding applies to any room size.

Input for the P3 plan (exploration, rooms, objectives) and the P4 plan (stairs, curtain). Produced with `src/mission_nav/tools/navsim/` (see its README for the model and its limits). Simulated map data and simulated perception events; no IMU or lidar simulation. All numbers are from the simulator and must be re-checked in the practice arena.

## Setup

- 30 random arenas per configuration (seeds 100-129; each validated so the stairs and the Drone Launch Area are reachable at the planner's robot width), 13-17 x 9-12 m, 5-11 rooms, one curtain, one terrain cell, stairs between a start zone and a far zone.
- Controller follows spec 2.5-2.10 and SPEC 7.3; 900 s limit unless stated; points from the booklet table without the completion bonus and drone.
- Paired comparisons: every configuration runs on the same 30 arenas.

## Results

### Room segmentation

| Method | Full maps, 20 arenas | Partial maps during runs | Rotated maps (±40 deg) |
|---|---|---|---|
| morphological (Bormann et al.) | 0.46 | 0.49 | not tested |
| distance transform (Bormann et al.) | 0.52 | 0.53 | not tested |
| door-width cut (doors <= 1.1 m) | 0.65 | 0.58 | not tested |
| wall-line closing (spec D5) | 0.975 | 0.89 | 0.11-0.27 |
| wall-line closing after alignment | 0.975 | 0.89 | 0.99 |

Mean IoU of rooms matched to the true rooms (Hungarian). The published methods over-segment (rubble and narrow spots split rooms). Wall-line closing works because the arena is a grid of straight walls with doorways, but only on maps whose walls are aligned with the grid axes: slam_toolbox's map frame follows the robot's start heading, so the dominant wall angle must be estimated and the map rotated before segmenting (gradient-orientation histogram folded to 90 deg; 10 ms on a full map). A first version missed doorways at wall corners (gap closed only if both sides were long walls); fixed by closing a gap when at least one side is a long wall.

### Strategies and features (room-first baseline: 578 s, 154 points, 100 % completed)

| Change vs baseline | Time (s) | Points | Faster in |
|---|---|---|---|
| nearest frontier | +8 ± 9 | -0.2 ± 0.5 | 13/30 |
| utility (frontier length vs travel) | +15 ± 12 | -1.7 ± 0.9 | 12/30 |
| no turn on the spot in each room | **-99 ± 14** | -1.2 ± 0.7 | 29/30 |
| no camera-coverage goals | -37 ± 19 | -5.3 ± 4.7 | 26/30 (1 failure) |
| do not push the curtain unless needed | -91 ± 12 | **-25.7 ± 2.6** | 25/30 |
| no attention detours | -14 ± 8 | -3.0 ± 1.6 | 20/30 |
| VLM latency 8 s instead of 3.5 s | -6 | -1 | |
| detection probability 0.3 instead of 0.6 | -9 | -3 | |
| 600 s limit | -53 | -6 | |

## Findings

1. **Rooms: use wall-line closing with map alignment** (spec D5 confirmed, with the alignment step added).
2. **Lidar frontiers are not enough.** The lidar maps a room from up to 8 m, the cameras need about 3 m. Without camera-coverage goals the robot can finish "exploring" without seeing the stairs or the curtain (it happened in early runs) and scores less. Keep camera-coverage goals after lidar frontiers: go near each 1.5 m tile of known cells the cameras have not seen within 3 m.
3. **The turn on the spot costs about 100 s for about 1 point** when side cameras exist (front 90 deg plus two 110 deg side cameras already cover about 310 deg). SPEC 7.3 gives the turn only as an example ("e.g. a turn on the spot inside"); camera coverage of the room satisfies the agreement's intent. Proposal for P3: define room coverage as camera coverage of the room's cells, turn only where coverage stays low. Worth telling perception, since their room typing depends on the views.
4. **Frontier choice barely matters** at this arena size: nearest, utility and room-first are within noise on time; room-first has the shortest paths and slightly more points. Choose room-first or nearest for simplicity.
5. **Push the curtain for its points** even when another route exists: about +26 points for 90 s. The curtain must be usable in both directions; in some layouts the room behind it is a dead end and the robot must come back through it.
6. **Detours are worth little but cost little**; keep them, with the 20 s cap.
7. **Fallback when stuck:** if the robot runs out of goals before finding the stairs or the DLA, look again at every wall from closer. One arena needed this because the only exit was the curtain and the first glance missed its hint.
8. **Consistent reachability tests:** the same function must decide "can I reach the stairs line-up" for every decision that depends on it; one arena failed because two checks used different search radii.
9. **Planner inflation versus narrow approaches:** the arena check had to use the planner's effective robot width (0.4 m, not 0.3 m), otherwise layouts the planner cannot traverse passed as valid. On the robot, Nav2's inflation radius must be checked against the real stairs approach and doorway widths.

## Open questions for later phases

- Drone Launch Area: the simulation assumes perception recognises it within 4 m (SPEC 10 option a).
- Task-driven objectives (`mission.yaml`, e.g. "find a first-aid location"): not yet simulated; would bias room order once rooms are typed.
- SLAM drift, Nav2 recovery behaviour, stairs and curtain failures are not modelled.
