# Plan P5: terrain (rotating pipe), curtain, covered lidar

Branch: `mission_nav/mission-start` (P3 and P4 are not merged; P5 work continues on this branch under the owner's instruction of 2026-11-23 to continue on all unblocked items).

Status: **approved by Luke, 2026-11-25**, with changes to P5-D3, P5-D5 and P5-D6 ("P5 D3: There are instances where the robot will have to enter a terrain cell and turn left or right into the next cell. D5: The stairs should only be crossed once. D6: Proceed without ToF data for now, but plan to integrate it in future. Proceed with the others. Also, plan for a higher default exploration speed of 0.3m/s, so future runs can be more realistic."). The table below is as approved. Done so far, as test equipment only (no behaviour code): the pipe obstacle in the simulated world, the geometry test `test_pipe_geometry.py`, and the fake robot's covered-lidar option.

**Blocked behind the turning question** (history 2026-11-24, full suite): with the 0.72 m footprint Nav2 cannot turn the robot in a cell, so no closed-loop simulation reaches a terrain cell or a curtain at present. Every crossing below also begins with a turn at the centre of the cell before, which has the same lack of room. The decisions here can be taken now; tasks 7 and 8 wait for that question.

## Goal and scope

From `SPEC_MISSION_NAV.md` section 7, P5 ("Curtains and terrain"), with sections 2.8 and 2.9 and `plans/FINDINGS_20261124.md` sections 5 and 6 (steps 4 and 5):

- 2.9: "the rotating-pipe obstacle must be stepped over in the high-step gait `0x21010407`"; findings 5.1: "square to the pipe, centred between the end blocks, steady low speed, no turning while over it".
- 2.8: "passing through, the curtain may drape over the lidar and cover it. The robot must then turn on the spot for a while until the lidar sees clearly again; SLAM must not map from a covered lidar."
- 2.8: "line up facing the curtain, push straight through at `push_speed_mps`, stop once past, hand back to Nav2."

Out of scope: anything on the robot (HUMAN tests are written as procedures); changes to the shared contract (proposals only).

## What the simulated geometry shows (`test_pipe_geometry.py`)

Obstacle as modelled (dimensions UNVERIFIED): base 0.10 m, pipe top 0.28 m, end blocks 0.30 m.

| Sensor | From the centre of the cell before | Consequence |
|---|---|---|
| Lidar slice 0.35-0.50 m | Nothing, while the body is at the height leg odometry reports | Nav2 would plan straight over the pipe in any heading |
| Lidar slice, body 0.12 m lower than reported (as measured in the obstacle gait on 24 Nov) | The pipe and blocks, as a wall across the cell | Nav2 would not enter the cell at all |
| ToF (planned mount) | The edge of the base as a 0.10 m rise at 0.51 m; not the pipe (its view ends about 0.9 m ahead) | The ToF cannot tell this cell from any raised tile until the robot is on the base |
| Front depth camera | The pipe (hundreds of rays) | Only perception can recognise it from the cell before |

So the map cannot be trusted either way inside a terrain cell, and the pipe is recognised only by perception.

## Decisions (approved 2026-11-25; D3, D5 and D6 as changed by the owner, D11 added on the owner's instruction)

| # | Decision | Reason | Alternative |
|---|---|---|---|
| P5-D1 | **Terrain cells come from perception's `KIND_UNEVEN_TERRAIN` hints** (confidence 0.5 or more), kept for the run and published on `/mission_nav/terrain_cells`, as stairs cells are. No contract change | The hint exists in the contract; the pipe is visible only to the depth camera | A new hint kind for the pipe (contract change, needs Anton) |
| P5-D2 | **One gait for every terrain cell: RUG high step** (`terrain_gait_code` `0x21010407`) | Owner: the pipe needs high step; a terrain hint does not say which terrain it is | General obstacle for other terrain, high step only for the pipe: needs a contract change |
| P5-D3 | **A terrain cell is crossed by a scripted crossing, not by Nav2: straight in, a turn at the centre if the way out is to the side, straight out** (owner, 2026-11-25: the robot will sometimes have to enter a terrain cell and turn left or right into the next cell). The cell is closed to Nav2 (keepout and exploration), as a stairs cell is. The robot lines up at the centre of the cell before, turns to the entry direction and centres on the line, stands still, switches to the terrain gait and walks straight to the centre of the terrain cell at 0.10 m/s with the heading held (no sideways command, turn rate capped at 0.1 rad/s). If the exit is straight ahead it walks on without stopping; if it is to the left or right it stops at the centre, turns on the spot to the exit direction and walks straight out. At the centre of the cell after it stands still and switches back. State `ON_TERRAIN`. **A cell crossed straight is never turned in** (the pipe lies across such a cell: P5-D4) | "Square, centred, steady, no turning" cannot be promised with Nav2's path follower; and the map inside the cell is unreliable (table above) | Nav2 drives through and mission control only switches the gait |
| P5-D4 | **Entry and exit sides from the map:** any side of the terrain cell with no wall and a reachable line-up point is an entry; the exit is the open side that leads to what is left to do. Straight through is preferred when the opposite side is open; a turn at the centre is used only when it is not. The pipe's own direction is not sensed, so a pipe cell is assumed to be open only along its crossing axis | The ToF does not reach the pipe from the line-up point | Pipe direction from perception (contract change) |
| P5-D5 | **Terrain is crossed in both directions, as often as needed:** offered when nothing else can be reached on the robot's side and a cell, frontier, stairs or the final cell is left beyond it. Crossing marks the terrain cell passed. **Stairs are crossed once only** (owner, 2026-11-25; as built on 2026-11-23) | A terrain cell may lie on the way to a dead end | Terrain one way only |
| P5-D6 | **No ToF in the terrain crossing for now; to be added later** (owner, 2026-11-25): the crossing's inputs are kept so that a ToF check (the base edge at the entry, level floor at the exit) can be added as one more condition without changing the stages. Until then progress along the line from the SLAM pose; the crossing ends 2.04 m on, at the centre of the cell after. Aborts (stop, PAUSED): time over 60 s, heading error over 0.2 rad, pitch over 0.5 rad, no progress for 5 s | The ToF is not on the robot yet; SLAM keeps running (the slice sees the walls) | End on the ToF seeing level floor |
| P5-D7 | **The run's ordinary gait is a parameter** (`normal_gait_code`); mission control requests it at the start and the crossings return to it. Value: REG low speed as now, unless Luke wants RUG general obstacle as on 24 Nov | On 24 Nov the obstacle gait was set by hand before `rr go`; after a stairs crossing the robot would have dropped to REG low speed | Keep setting it by hand |
| P5-D8 | **Curtain push as the spec says (2.8), built on the same straight crossing:** on a curtain hint under 1 s old for a side that reads as a wall in the map, line up at the near cell centre, walk straight 1.02 m to the far cell centre at `push_speed_mps`, state `PUSHING_CURTAIN`. No progress for 2 s (pushing a real wall): stop, back off 0.1 m, mark the side failed, carry on exploring. The side stays a wall in the map; it is crossed again the same way if needed | A false curtain hint must not drive the robot into a wall for long | Wait for a curtain mock-up before building it |
| P5-D9 | **Covered lidar is detected from the scan:** under 20 % of the beams within 45 degrees of straight ahead have a return, for 1 s. Checked while exploring and at the end of a curtain push, not on stairs or terrain | Free of CPU cost (the scan is already in use); a covering sheet is nearer than `range_min`, so the scan goes empty. The three runs of 24 Nov, clouds cut to the 0.35-0.50 m slice once a second (2 365 samples): front share median 84-88 %, 1st percentile 65-77 %, lowest 22 % (one sample in run 1; run 2 76 %, run 3 51 %), never under 20 % | Count cloud points nearer than 0.3 m (a second 20 000-point subscriber on the NUC) |
| P5-D11 | **Default exploration speed 0.3 m/s. Set on 2026-11-25 on the owner's instruction ("exploration should run at 0.3m/s instead of 0.1"), before the simulations of task 9 were run at that speed: UNVERIFIED.** As planned: (owner, 2026-11-25: "plan for a higher default exploration speed of 0.3m/s, so future runs can be more realistic"). Nav2 `desired_linear_vel` and the velocity smoother limit go from 0.1 to 0.3 m/s (the locomotion limit `max_linear_mps` is already 0.3); crossings keep their own low speeds. To be switched on once the simulations pass at 0.3 m/s (task 9): the arrival tolerance, the stop distance, SLAM's 0.1 m step and the 15 s progress window were all set for 0.1 m/s | At 0.1 m/s the near side of a 3 x 5 arena takes about 5 min of a 12 min session | Keep 0.1 m/s |
| P5-D12 | **A terrain cell is assumed behind every curtain** (owner, 2026-11-25). The cell behind a curtain becomes a terrain cell once the robot has pushed through that side (changed the same day from "when the hint arrives": false curtain hints closed real cells); the push is walked in the terrain gait at the terrain speed and ends in that cell without switching back; the robot then leaves by a terrain crossing that starts where it stands (straight on preferred, back through the curtain last), with no Nav2 approach | The curtain hides the terrain: neither the lidar nor a terrain hint can show it before the push, and the ordinary gait must not meet the pipe | Push in the ordinary gait and rely on a terrain hint arriving in time |
| P5-D10 | **Response to a covered lidar:** cancel the goal, pause SLAM, then turn on the spot in alternating arcs of 0.8 rad either side of the heading at 0.5 rad/s until the front share is over 60 % for 1 s; resume SLAM and carry on. After 30 s without recovery: PAUSED for the operator | The 0.72 m robot can make a full turn only within 1 to 3 cm of a cell centre (corner radius 0.477 m, wall 0.49 m away); arcs of 0.8 rad fit when it stands on the centre line (rear corner 0.45 m out) | Full turns with Nav2 Spin; it refuses near walls |

## Tasks

Done 2026-11-25, in simulation and against stand-ins (history): 1 to 8. Open: 9 (0.3 m/s), and every HUMAN gate.

1. Fake robot: pipe fault counter (a foot on the pipe, turning or off-centre over it, or not in the high-step gait); a curtain side (in the scan, not a collision); lidar covered after the curtain until the robot has turned 1.5 rad in total.
2. `lite3_locomotion/core/straight_crossing.py` (ROS-free): TURN, SWITCH, GO, RETURN, aborts. pytest.
3. Action servers `/mission_nav/cross_terrain` and `/mission_nav/push_curtain` in the existing behaviour nodes; launch test with stand-ins.
4. Stairs registry: terrain cells and their keepout. Exploration: terrain and curtain crossings as goals (P5-D4, D5). pytest on synthetic arenas.
5. Mission control: `ON_TERRAIN` and `PUSHING_CURTAIN` sequences; the run's gait at the start (P5-D7). `test_mission_flow` scenarios.
6. Covered-lidar check and response (P5-D9, D10). pytest and launch test.
7. Closed-loop simulations: `arena_pipe` (crossing with 0 pipe faults); a curtain with the lidar covered after it (recovers and finishes).
8. Spec, history, HUMAN procedures.
9. Exploration at 0.3 m/s (P5-D11): run the closed-loop simulations at 0.3 m/s, retune what they show needs it, then make it the default.

## Gate tests

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | pytest for curtain trigger rules and terrain speed limit (spec) | All pass |
| G2 | HUMAN | Curtain mock-up (spec) | Pushes through in at least 3 of 3 attempts without leaving the line |
| G3 | HUMAN | Terrain mock-up (spec) | Crosses at reduced speed without falling, 3 of 3 attempts |
| G4 | AUTO (added) | `test_pipe_geometry.py` | Slice, ToF and depth camera see the pipe cell as in the table above |
| G5 | AUTO (added) | Simulation, `arena_pipe` | Pipe cell crossed in the high-step gait, 0 pipe faults, 0 collisions, run ends in the final cell |
| G6 | AUTO (added) | Simulation, curtain with covered lidar | Covered lidar detected; no wall mapped while covered; lidar clear again after the turns; run completes |
| G7 | HUMAN (added) | Pipe obstacle, spotter present | Steps over the pipe 3 of 3, no foot on the pipe |
| G8 | HUMAN (added) | Sheet over the lidar during a run | Stops, turns, carries on once the sheet is off; map unchanged |

## HUMAN test procedures

All four move the robot: run by Luke, spotter present, one hand on the remote. Branch `mission_nav/mission-start`; note the commit deployed (`deploy_robot.sh` prints it). Common setup: robot in the lab arena, `rr up` with the robot standing still, auto mode by the pub line and `lite3_auto` (session guide), `rr rec` before each attempt, `rr recstop` after. Record for each attempt: pass or fail, what happened, the bag name, and `rr cpu` once per test.

Hints: perception must be running, or the hint is sent by hand: `rr terrain <i> <j>` for a terrain cell; `rr curtain <i> <j> <k> <l>` for the two cells either side of a curtain, which keeps sending for 3 minutes, since a curtain hint counts only for 1 s. Cells are counted from the start cell (0, 0): +i forward, +j left. Practice only: not allowed in competition.

### G2: curtain mock-up
1. A sheet hung across the side between two cells, reaching the floor; start two cells before it, facing it.
2. `rr go`. Expected: the robot covers the near cells, lines up at the centre of the cell before the curtain, state `PUSHING_CURTAIN`, walks straight through and stops at the centre of the cell beyond; exploring goes on.
3. Pass: 3 of 3 attempts through without leaving the line (within 0.15 m of the line between the two cell centres, by eye against the floor grid) and without touching a wall.
4. Also record: whether the curtain shows as a wall in the map before the push (RViz); whether the lidar was covered afterwards (log line "lidar covered").

### G3: terrain mock-up
1. A terrain cell (raised tile or the blocks) with a free cell before and after it in line; hint for that cell.
2. `rr go`. Expected: line-up at the centre of the cell before, log "crossing the terrain cell", state `ON_TERRAIN`, a pause of about 4 s while the gait changes to high step, a straight walk at 0.10 m/s to the centre of the cell after, a pause, the ordinary gait back.
3. Pass: 3 of 3 crossings without a fall, at reduced speed, the robot within 0.15 m of the centre line throughout.
4. Then once with the cell after closed by a wall and a side open: the robot must stop at the centre of the terrain cell, turn and walk out to the side.
5. Stop at once (`rr stop`, remote) if the robot pitches hard on the step down: the high-step gait rolled it over on a stairs descent on 2026-11-20.

### G7: pipe obstacle
1. The pipe cell with a free cell before and after along the crossing direction; hint for the pipe cell. Measure and record first: base height, pipe diameter and length, the end blocks.
2. `rr go`. Expected as G3 step 2.
3. Pass: 3 of 3 crossings with no foot on the pipe (video from the side), square to the pipe and between the end blocks, no turn while over it.
4. Record whether the pipe appears as a wall in the map while the robot approaches (RViz): the simulated geometry says it does when the body is 0.12 m lower than leg odometry reports.

### G8: sheet over the lidar
1. Robot exploring in a cell with room around it. Drop a light cloth over the lidar.
2. Expected within about 2 s: log "lidar covered: turning until it is clear", the robot stops its goal and turns left and right by about 45 degrees. Pull the cloth off after two or three turns. Expected: "lidar clear again", exploring goes on.
3. Pass: stops and turns each time, 3 of 3; carries on after the cloth is off; the map (RViz, before and after) has no new wall around the robot.
4. Once more leaving the cloth on: after 30 s the run must end PAUSED.
5. Record the front share printed in the log while covered: the threshold (0.2) was set without a recording of a covered lidar.

## Facts to verify

- Pipe base height, pipe diameter and length, end blocks: UNVERIFIED (owner to measure).
- Whether perception sends a terrain hint for the pipe cell, and when: UNVERIFIED (ask Anton).
- High-step gait: speed range, body height that leg odometry reports in it, odometry quality: UNVERIFIED. The high-step gait rolled the robot over on a stairs descent on 2026-11-20; the pipe crossing ends with a 0.10 m step down.
- Curtain: material, whether the slice sees it, how far it reaches down: UNVERIFIED.
- What a covered lidar's cloud looks like: UNVERIFIED (no recording).

## Risks

- None of this can be proven before the competition without a robot session with the pipe, a curtain and the ToF.
- P5-D4 guesses the pipe's direction from the walls; a wrong guess walks along the pipe.
- P5-D1 depends on perception hinting the pipe cell; without a hint the robot treats the cell as floor (or as a wall, if the body is low).
