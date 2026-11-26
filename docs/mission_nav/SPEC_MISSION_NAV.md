# Mission_nav Section Specification

Owner: Luke. Scope: everything under `src/mission_nav/` and `docs/mission_nav/`.

Read `docs/SPEC.md` first. It holds the challenge summary, constraints, frames and the interface contract with perception (its section 7). This file never redefines that contract; where they disagree, `docs/SPEC.md` wins.

Markers: `TODO(mission_nav)` is an open item in this section. `TODO(both)` is a joint decision with perception. `UNVERIFIED` is a fact not yet checked on hardware or in official documentation; check it before building on it, and update this file when it is checked.

Status: draft of 2026-11-14, written from the owner's design notes (decisions D1-D7) and the owner's answers to open items O1-O6. The design notes and the SPEC change proposals were folded into this file and then removed from the tree; they remain in git history (proposals: commit `1feca04`; design notes: commit `c11de45`).

This file follows the contract on `main` as of the booklet v5.1 shared commit `df780c7` (2026-11-17): the `arena` frame and 1.02 m cells (SPEC 6), per-task `Report`, cell-based `Hint` and `AttentionRequest`, and the 7.3 rows agreed in mission_nav's review of 2026-11-16. SPEC change proposals 1-9 (2026-11-14) are on `main` too; their room-coverage item (6) was replaced by cell coverage.

Owner context for agents: the owner is new to robotics programming and implements through coding agents. Prefer existing ROS 2 Humble packages and plain Python over custom or C++ work, and explain choices in plain terms.

---

## 1. Responsibilities

In scope:

- Localisation and mapping (SLAM) on a 2D map built from a lidar height slice; publishing `map` -> `odom` TF.
- Odometry source for `odom` (choice in section 9, decided at the P1 gate).
- Exploration: choosing where to go next and passing near the centre of every arena cell (SPEC 7.3 cell coverage).
- The `arena` frame: publishing the static `map -> arena` transform at start-up (SPEC 6.1).
- Path planning and motion with Nav2.
- The single path from velocity sources to the robot: `twist_mux` and the locomotion manager, which is the only node that commands the Lite 3.
- Behaviours for stairs, curtains and uneven terrain.
- The ToF sensor: ESP32 firmware, driver node and its frame in the shared URDF (mount data).
- Acting on perception's hints and attention requests, or declining them.
- Publishing `/mission/state` (`docs/SPEC.md` section 7).
- Safety: software stop (pause lock), command watchdog, speed limits.
- Non-camera mounts in the shared URDF (`docs/SPEC.md` section 6), and recording the robot's existing TF tree.
- Ending the mission: finding the final cell (the Drone Launch Area), stopping in it without passing through its opening, and repositioning for the launch (SPEC 7.3 final-cell row, section 10). Who launches the drone: TODO(both).

Out of scope (perception): object detection, locating detections, VLM queries, QR codes, scene types, all submissions to the scoring server and reports on `/reports`, camera calibration and camera mounts.

---

## 2. Design overview

### 2.1 Data flow

```
 /livox/points ──> height slice ──> /mission_nav/scan ──> slam_toolbox ──> /map, map->odom TF
 (pointcloud_to_laserscan,                                  ^
  band in base_footprint)                                   │
 /leg_odom2 + /imu/data ──> odom_bridge ──> odom->base_footprint->base_link TF, /mission_nav/odom
 (robot clock)              (restamp, IMU tilt; section 5.5)

 /map ──> mission control ──(goals)──> Nav2 ──> /cmd_vel/nav ─────────┐
           │  ^      ^                                                 │
           │  │      └── /perception/hints, /perception/attention      v
           │  │                                                    twist_mux ──> /cmd_vel/mux ──> locomotion manager ──> Lite 3
           │  └── stairs registry, cells                               ^   ^                         (only commander, C1)
           │                                                           │   │
           └──(start/abort)──> behaviours (stairs, curtain) ── /cmd_vel/behaviour
                                    ^                                  │
           /mission_nav/tof ────────┘          teleop (O1, TODO) ── /cmd_vel/teleop
                                               pause lock ──────── /mission_nav/pause (Bool)

 mission control ──> /mission/state (contract)
```

Topic names under `/mission_nav/` and `/cmd_vel/` are this section's choices, set in config. Robot-side topic names, types and frames verified from a bag are in section 2.11; anything not listed there is UNVERIFIED.

### 2.2 Decisions

| # | Decision | Reason | Rejected |
|---|---|---|---|
| D1 | **2D map from a lidar height slice.** The 3D cloud is cut to a band between `min_height` and `max_height` and converted to a laser scan (`pointcloud_to_laserscan`) for SLAM and Nav2 | Arena is a grid of 1.02 m cells with walls about 0.5 m tall; 2D costs far less CPU and RAM on the shared 6 GB VM | Global 2.5D / elevation map (too heavy; stairs handled locally, D3) |
| D2 | **One velocity switch, one commander.** Nav2, behaviours and teleop each publish on their own topic; `twist_mux` passes one by priority; a Bool lock pauses all. The locomotion manager after the mux is the only node commanding the robot | Behaviours stay plain Python; `twist_mux` is YAML only; teleop fits without breaking C1 | Stairs and curtain behaviours as Nav2 behaviour-tree plugins (C++, against the Python rule) |
| D3 | **Stairs crossed by a scripted behaviour**, not Nav2. Confirmed stairs become a Nav2 keepout zone | Nav2 cannot plan on a 2D map across steps; a script with the AI gait (section 2.7, organiser rule of 2026-11-17) is simpler | |
| D4 | **ToF sensor (VL53L7CX) via ESP32 over USB serial** for the near floor | The lidar (Livox Mid-360 per the team architecture deck, UNVERIFIED on the robot; published field of view 360 degrees horizontal, -7 to +52 degrees vertical) sees only 7 degrees below horizontal, so low objects close to the robot get few or no points. The ToF and front depth camera cover that gap | micro-ROS on the ESP32 (deferred, section 9) |
| D5 | **Cells from the arena grid** (SPEC 6.2 and the 7.3 cell-coverage row; revised 2026-11-17). Cell centres come from the `arena` frame plus `cell_pitch_m`; mission_nav's 2D map says which cells are open and which have been visited | One scene per cell (coordinators, recorded in SPEC 1), so no map splitting is needed; no new message between sections | Splitting the map into rooms along the wall grid (the original D5; superseded); perception sending boundaries |
| D6 | **Mission state**: internal sub-states are reported as the contract state the robot was already in | Perception only adapts to the contract states | |

Arena facts from the owner (2026-11-20, rough): walls about 0.56 m high, above the lidar (about 0.47 m), so the lidar does not see over them; some cells (uneven terrain) have a base 0.10-0.15 m above the others; the robot may start on such a raised tile; some wall sections leave 0.10-0.15 m gaps between them. Consequences: a raised tile falls inside the 0.10-0.30 m slice whenever the robot stands 0.10-0.15 m lower, and maps as an obstacle; seen from a raised tile, a wall top is only about 0.41 m up. Owner decision 2026-11-20: slice 0.10-0.40 m for now (was 0.10-0.30 m), to be revisited with the arena recordings (`plans/ROBOT_SESSION_SIM_DATA.md`); raised tiles still map as obstacles when the robot stands 0.10-0.15 m lower (0.20-0.35 m would avoid that, at the cost of hiding objects under 0.20 m). Obstacle added by the organisers (owner, 2026-11-24, photos): a raised wooden base filling a cell, with a loose white plastic pipe (about 0.15 m diameter, nearly the full cell width) lying across the direction of travel between two wooden end blocks; its top is about 0.18 m above the base. The pipe can rotate: a foot placed on it, or the robot stepping off to the side onto it, slips. With the slice at 0.35-0.50 m the lidar does not see it (top about 0.28 m above the floor if the base is 0.10 m; base height UNVERIFIED). Whether leg odometry z follows the ground under the feet (so `base_footprint` z = 0 moves to each tile's surface) is UNVERIFIED; the data session's walk over raised tiles records it. **Things taller than the walls (owner, 2026-11-25, photos of the test arena):** the walls are about 0.55 m, but the stair rails, the curtain (about 0.95 m), some props (a toy market stall with an awning, a toy kitchen) and the wooden sides of the pipe cell stand higher. Height above the walls therefore does not identify a curtain, or anything else; hints from perception do. Seen from the floor the slice (0.35-0.50 m) is unaffected, since all of these also stand in it. Seen from the top of the stairs the slice is above the walls and shows only these tall things. **Removed from the course (owner, 2026-11-25):** the slots terrain and the rotating-pipe cell. Uneven terrain that remains: raised platforms (about 0.20 m, run1 of 25 Nov). The code for slots hints and for crossing a cell straight stays, unused while perception sends no slots hints.

D1 assumptions (UNVERIFIED): the tops of the walls are always in view of the lidar (superseded: walls are about 0.56 m, above the lidar); the floor after the stairs is at the same level as the start, so a start-referenced height band stays valid except during the stair crossing, when mapping is paused. Nav2 costmap point-cloud sources have equivalent height limits if the costmaps use the cloud directly.

### 2.3 Control rules

- **C1:** only the locomotion manager commands the Lite 3. C1 covers the mission stack. The owner-run robot-session tools (`src/mission_nav/tools`) are never started by a launch file and may publish motion-host codes directly only to stop the robot (soft stops) or leave the AI state, which must work when the stack is down (owner decision, 2026-11-23; `test_session_tools_c1.py`).
- **C2:** exactly one velocity source is active at a time, chosen by `twist_mux`.
- **C3:** mission control influences locomotion only through gait requests and by choosing which behaviour runs.
- **C4:** gait switches happen only from a stop.
- **C5:** speed limits and the terrain check apply to every command.
- **C6:** the locomotion manager sends only motion-host codes on its allow-list (section 5.8). Jumps, flips, other stunts, the AI jump, AI stand and AI extreme-speed gaits and all AI actions are never sent (organiser rule, 2026-11-17). The AI state is entered only for the stairs, within the cells the rule allows (section 2.7).

### 2.4 Stopping and teleoperation (O1)

- **Software stop:** the `twist_mux` pause lock (`/mission_nav/pause`, `std_msgs/Bool`, true = locked). While locked, no source reaches the robot. The lock has a 3 s timeout: mission control re-publishes it at 1 Hz, and if that stops (mission control crashed) the lock engages by itself (P2-D3); mission control reports PAUSED. Used before the start signal, for the marshal stop (rules 11-12) and on safety stops.
- **Hardware backup and teleoperation:** the Lite 3 vendor remote. How it takes over from ROS commands, and whether the onboard software can detect the takeover: UNVERIFIED (section 8).
- Whether teleoperation also passes through ROS (as `/cmd_vel/teleop` at the highest mux priority): TODO(mission_nav), after the vendor-remote check.
- How mission control detects manual control to publish MANUAL: TODO(mission_nav), depends on the two items above.

### 2.5 Mission control state machine

Contract states (`docs/SPEC.md` 7.2, with proposal 1): UNKNOWN, EXPLORING, APPROACHING, ON_STAIRS, ON_TERRAIN, PUSHING_CURTAIN, FINISHING, PAUSED, MANUAL.

| State | Entered when | Active velocity source |
|---|---|---|
| PAUSED | Start-up (waiting for the start signal), pause lock set, safety stop | none (lock) |
| EXPLORING | Start signal; any behaviour finished | Nav2 |
| APPROACHING | An attention request is accepted and its detour starts | Nav2 |
| ON_STAIRS | Stairs behaviour starts at the line-up pose | behaviour |
| ON_TERRAIN | Terrain behaviour starts at the line-up point (as built 2026-11-25; was: Nav2 at reduced speed in the cell) | behaviour |
| PUSHING_CURTAIN | Curtain behaviour starts at the line-up point | behaviour |
| FINISHING | Exploration complete and the final cell is the goal; entered before arrival when the final cell is known, otherwise on arrival (SPEC 7.3) | Nav2 |
| MANUAL | Manual control detected (section 2.4, TODO) | teleop |
| LAUNCH_ALIGN | The `launch_align` service, from a finished FINISHING (stopped in the final cell), MANUAL or PAUSED (owner, 2026-11-26: the team sets up between finishing and alignment). By itself on arrival only with `launch_align_on_arrival` (false) | launch_seq (`/cmd_vel/launch`, gated) |

- Published on every state change (SPEC 7.3), with transient-local QoS per SPEC 7.1.
- Start signal: service `/mission_nav/start` (`std_srvs/Trigger`), refused until `map -> arena` exists and Nav2 is active; `/mission_nav/stop` sets the lock and PAUSED (P3-D7). Mission control starts Nav2 through its lifecycle manager once the arena frame exists. In P3, exploration complete returns to PAUSED; P6 adds FINISHING.

### 2.6 Exploration and cells (O4: open)

- **Arena frame (SPEC 6.1, owner mission_nav):** the robot is placed on the organiser-marked start pose. At start-up, with the robot stationary, a node looks up `map -> base_footprint` once and publishes it as the static `map -> arena`, yaw only (roll, pitch and z zero). Hints and attention requests arrive in `arena` and are transformed to `map` with it; nothing that uses them works until it is published. Node and its tests: P3. Stillness is judged from pose change over `odom_speed_window_s` (the robot's odometry twist holds its last value). **Wall snapping (owner chose option A, 2026-11-21; `docs/SPEC.md` 6.1 change proposed, needs Anton):** with `refine_from_walls`, the node waits up to `refine_wait_s` for a SLAM map with at least `refine_min_points` wall points within `refine_radius_m` of the start. It snaps the yaw to the dominant wall direction if within `refine_max_yaw_deg`, then each axis so walls lie on cell boundaries if within `refine_max_shift_m` (`core/arena_frame.py`, `refine_arena_frame`), and otherwise falls back to the start pose. **Off by default** until validated on a start-pose recording: on the 2026-11-20 walk (start 17 deg off the walls) the full map gives +16.75 deg, but the start view alone (97 wall points) gave +8.75 deg. Until then the robot must be lined up within about 2 deg of the marked direction; the cell logic tolerates about ±8 deg.
- **Cells (D5):** cell (i, j) has its centre at (1.02 i, 1.02 j) in `arena`; a point's cell is (round(x / 1.02), round(y / 1.02)) (SPEC 6.2; `cell_pitch_m` read from `lite3_bringup/config/arena.yaml`). Not to be confused with the 0.05 m cells of the occupancy grid.
- **Coverage (SPEC 7.3, 2026-11-17 wording):** exploration visits every cell of the arena the robot can enter: within about 0.25 m of the centre where the centre is free, otherwise the free point nearest the centre inside the cell (props may block it). Not every grid position is a cell: mission_nav decides from its 2D map and the cell grid which cells exist and can be entered, and never requires reaching a grid position outside the layout or a blocked centre. All enterable cells count, including cells behind the curtain, uneven-terrain cells and cells beyond the stairs, so exploration cannot finish without crossing the curtain and the stairs. No turn on the spot by default (`cell_turn_rad` 0): the cameras cover about 290 degrees, and perception sends SECOND_VIEW for a cell it cannot resolve.
- **Arena size (owner assumption, 2026-11-17):** under 20 cells in total; final dimensions TBC by the organisers (booklet K3), check in the practice arena. On that size the simulator (branch `mission_nav/navsim-research`, `research/NAVSIM_FINDINGS.md`, 2026-11-17) passes every reachable cell centre in about 150-175 s at 0.3 m/s, about half the 360 s run, so full cell coverage is affordable. Planned exploration: lidar frontiers plus explicit cell-centre goals, no centre turn. If the arena turns out to have more than about 40 open cells, coverage no longer fits and SPEC 7.3 must be revisited with perception.
- **Method (O4, decided in P3, P3-D1):** own Python exploration node: lidar frontiers to reveal the map plus one goal per uncovered cell; the next goal is the nearest by step distance over safe pixels (frontiers carry a small penalty so cells win near-ties); no centre turn. Mission control asks for each goal over `/mission_nav/next_goal` and is the only Nav2 client (P3-D2). A grid position is a cell once a quarter of its inner square is known free; its goal point is the centre if the robot fits there in any heading (clearance 0.35 m, about the corner radius of Nav2's footprint: 0.345 m for 0.57 x 0.39 m; Nav2 checks the footprint itself), else the nearest such point in the inner square, else none (not required). A cell is passed when `base_footprint` comes within `cell_reach_m` of its goal point; two failed goals block it. **Ending short (2026-11-24):** when no goal is left, exploration lists the cells seen but not reached (`Explorer.unreached`: cells joined to the robot's cell through sides that do not read as a wall and are not an arena opening, stairs cells passed through but not listed), each with the reason (no point with the clearance, goals failed, no safe path). With none it logs "exploration complete"; otherwise it warns "exploration ended short" and returns the cells in `unreached_cells`, and mission control reports the same. Run 2 of 2026-11-24 ended "complete" with two cells passed while two empty cells had no point with the clearance. Research: branch `mission_nav/navsim-research` (`NAVSIM_FINDINGS.md`).
- Stairs as a door (D3): when the remaining frontiers or uncovered cells lie beyond confirmed stairs, mission control starts the crossing.
- **Final cell (SPEC 7.3, section 10; owner mission_nav).** The final cell is the Drone Launch Area; its wall facing the drone target is not installed (booklet p. 8), and the two arenas are mirrored (p. 13). Preferred: detect it as the cell with an opening in the arena's outer boundary. Fallback: a per-arena final cell `[i, j]` in mission_nav's own config; since booklet v6.3 this is lab-only, because exit positions may not be entered by hand (2.12). Exploration ends at the final cell and never passes through its opening (rule 9): the opening must not be treated as a frontier. **Detection (P3-D4, `core/walls.py`):** every cell side near the start is read from the map as wall, open or unknown. A side is a suspected opening if it is open, a side in line with it is a wall, and the next two positions straight beyond it are mapped and have no wall at all (lab floor). Exploration paints a virtual wall across every suspected opening. A suspected opening is confirmed when closing it alone leaves the start in a region of at most `max_arena_cells` positions while the other side is larger (unknown sides count as passable); the outermost such side is the opening, its region the arena, and the cell inside it the detected final cell. Known limitation: walls of a part of the arena the robot cannot reach stay unknown, so the opening is not confirmed and the `final_cell` fallback is needed (it stays excluded either way). Checked on a competition-shaped arena (3 x 5 plus the final cell, four start headings, `test_walls.py`, 2026-11-23): found when the missing wall is the final cell's far side or its side away from the block; not found when it is the side that looks along the block's outer wall, since the positions beyond it have a wall.
- **Final cell from the red tape (docs/SPEC.md 7.3, `KIND_FINAL_BOUNDARY`, agreed 2026-11-25).** The stairs registry keeps the most confident final boundary hint at or above `final_boundary_min_confidence` (0.6), whatever its age, with the newest position for that side, and publishes it latched on `final_boundary_topic`. Exploration then takes its near cell as the final cell (a lab `final_cell` setting still wins), treats the tape side as a wall (never crossed), sets the final goal `final_boundary_stop_m` (0.51 m) short of the measured tape midpoint back into the cell, and faces the robot towards the far cell at the end. The tape position shares the robot's own pose error, so the stop holds where the grid has drifted. Without a tape hint the wall-based opening detection and the arena-shape rule stand as before.
- **Dead ends (owner, 2026-11-25: "robot behaviour should not allow the robot to move far enough into a dead end that turning around is not possible").** A dead-end cell is one the map shows open on one side and walled on the other three. Its goal point lies `dead_end_setback_m` (0.15 m, Nav2's arrival tolerance) short of the centre, towards the way out, so the robot stops no deeper than the centre, the one place in a 1.02 m cell with room to turn. A terrain crossing that ends in a dead end ends at the same point. A terrain cell the robot walked through before it was reported as terrain is not crossed again for its own sake. Goal points already need `robot_clearance_m` (0.35 m, the footprint's corner radius) of free space around them, so a dead end made tighter by a prop gets a goal only where the map shows room to turn, or none. Not covered: the turns made by the terrain and curtain behaviours themselves, which are not checked against the map.
- **Middle of the final cell (owner, 2026-11-25: all legs inside, judged from the position).** A final goal reached more than `final_centre_tol_m` from the middle of the final cell is not the end: exploration gives another, nearer one, as long as each is nearer than the last. Needed when the final cell is entered straight after the stairs, hardly mapped: its first goal is then the nearest safe point, just inside it. Nav2's arrival tolerance (0.15 m) still applies.
- **Launch alignment by itself on arrival (owners WS and Luke, 2026-11-27; launch_seq's note `docs/launch_seq/proposals/2026-11-27_competition_handover/README.md`).** `launch_align_on_arrival` is true: once stopped in the final cell and turned to the opening (done, failed or skipped), mission control enters LAUNCH_ALIGN by itself. `rr launch-align` stays as the manual path (from a finished FINISHING, MANUAL or PAUSED). launch_seq must be running by then: `rr up` starts `ros2 launch lite3_launch_seq launch_seq.launch.py` once the stack is READY (the mission is PAUSED), with `rr`'s Fast DDS profile, and `rr down` stops it; `rr launch-seq up|down|status` by hand; never started while the mission is in LAUNCH_ALIGN (it would turn the robot at once); `MN_LAUNCH_SEQ=0` leaves it out. Its log is `~/mn_logs/lseq_*.log`. **docs/SPEC.md 7.3 rows "Launch handover" and "Manual entry to launch alignment" still say "never by itself on arrival" (agreed 2026-11-26): they need all owners' agreement and an edit of the shared file.** The paragraph below describes `launch_align_on_arrival` false.
- **Launch handover (SPEC 7.3; owner, 2026-11-26).** Mission control does not enter LAUNCH_ALIGN by itself: after stopping in the final cell (lock set, FINISHING) it waits for the `launch_align` service from the dashboard, because the team has setup to do between finishing and alignment (owner: "the robot should wait for a separate launch_align command from the dashboard before carrying out the alignment"). This replaces the same day's earlier decision to enter it by itself after the turn to the opening; `launch_align_on_arrival` (false) keeps that behaviour one setting away. It differs from `docs/SPEC.md` 7.3 "Launch handover" ("enters STATE_LAUNCH_ALIGN once the robot has stopped in the final cell"): contract change proposed to all owners (history, 2026-11-26). In LAUNCH_ALIGN nothing drives (no Nav2 goal, no behaviour), the lock is off and the locomotion manager's escape step is off (not a Nav2 state). STOP and MANUAL leave it; `start` is refused there. **launch_seq's input (2026-11-26, perception's proposal section 4):** the locomotion manager subscribes to `/launch_seq/cmd_vel` (contract QoS, reliable, volatile, depth 1) and, only in LAUNCH_ALIGN, republishes `angular.z` alone, clamped to `launch_max_angular_rps` (0.3; not finite gives 0), on `launch_mux_topic` `/cmd_vel/launch`, the mux's `launch` input (priority 20: below teleop and behaviour, above Nav2; timeout 0.5 s, so the robot stops if launch_seq stops). In every other state the command is dropped; on leaving LAUNCH_ALIGN one zero is published so the input closes at once. The total yaw limit (60 deg) and the 30 s limit are launch_seq's (SPEC 7.3).
- **Operator finish and launch alignment (2026-11-26, perception's proposal `docs/perception/proposals/2026-11-26_operator_finish_launch_align/`).** `finish_service` `/mission_nav/finish` (`rr finish`): from EXPLORING, APPROACHING, FINISHING, MANUAL or PAUSED, the goal is cancelled without an outcome, any detour (active or queued) and any stairs, terrain or curtain line-up dropped, then FINISHING with finished and the lock set (rule 3, "manually stop the robot in the final cell"; whether the robot is in the final cell is the team's call). Refused during a crossing (ON_STAIRS, ON_TERRAIN, PUSHING_CURTAIN) and in LAUNCH_ALIGN; "already finished" if finished. As after an autonomous arrival, LAUNCH_ALIGN then waits for `launch_align`. `launch_align_service` `/mission_nav/launch_align` (`rr launch-align`): LAUNCH_ALIGN from MANUAL, PAUSED or a finished FINISHING (SPEC 7.3 manual entry), refused otherwise. **After teleop the robot is in manual mode and ignores our output: `rr auto-mode` before `rr launch-align`** (history, 2026-11-26, open issue 3).
- **Arrival and launch.** Reaching the final cell ends the ground run and records the time (p. 8); stopping inside it autonomously scores 10 (p. 16). **Facing the opening (owner, 2026-11-25):** once in the final cell the robot turns on the spot to face the cell's missing wall and only then sets the lock. Mission control asks exploration for that heading after arrival (`Explorer.final_heading`: the side of the final cell that is the detected or a suspected opening, or, when the arena shape gave the doorway, the other side that reads open), waits up to `final_face_wait_s` for it, and turns with Nav2's Spin; if the heading is not known or the turn fails, the lock is set without turning. Being inside the cell is judged from the robot's position estimate (owner, 2026-11-25: "using the position is fine"). After the organisers' "reached this last cell" message (form TBC, SPEC section 10), the robot may reposition and face the target (+10). The launch itself is triggered manually. Who launches the drone: TODO(both). Whether mission_nav must wait for perception's submissions before entering the final cell depends on a coordinator answer (SPEC section 10, proposed `/perception/ready_to_finish`).

### 2.7 Stairs (D3)

- Geometry (team observation): three steps up, a narrow platform, three steps down. Dimensions UNVERIFIED.
- Geometry from the owner's photos of the test arena (2026-11-25): three steps of aluminium tread plate up from the floor, starting at the cell side behind an aluminium floor rail, and steps down on the far side. An aluminium A-frame rail stands along each side for the whole length, about twice the height of a wall, over wall panels: both sides of the stairs cell are closed, so the stairs have exactly two ways in, and the clear width between the rails is less than the cell (about 0.8 m). One cell beyond the far end, in the photo, a wall panel faces the stairs. All dimensions read off the photos: UNVERIFIED. The simulated competition stairs carry these rails (`world3d.stairs_plus_y_railed`).
- Detection: perception's `KIND_STAIRS` hint is stored as a candidate whatever its age, since stairs do not move; repeated hints are merged by `hint_id` (SPEC 7.3 hint-identity row). Its `position` is the nearest observed point where the stairs meet the floor (approximate), in `arena`, and is the starting point for the line-up pose; near and far cells are both the stairs cell (stairs never span two cells, SPEC 1). Mission_nav approaches and confirms with the ToF and front depth camera before acting (SPEC 7.3 stairs-hints row). The 2D map alone cannot identify stairs: depending on the height band they appear as a wall or as free floor.
- Stairs registry: stores confirmed stairs (position, crossing direction, line-up pose); publishes RViz markers and the keepout mask (`nav_msgs/OccupancyGrid` plus `nav2_msgs/CostmapFilterInfo`), so Nav2 never plans across them. Nav2 is inactive during the crossing, so the zone never needs disabling.
- **Organiser rule (announced 2026-11-17, may change):** an AI gait mode, unlocked per robot by the manufacturer on the organisers' request, is allowed **only for the stairs**: the robot may switch into it at the earliest in the cell before the stairs and must switch back by the cell after the stairs. Every other terrain uses the normal gaits, which the organisers call "REG/RUG": REG is the flat-ground gaits (low `0x21010300`, medium `0x21010307`, high speed `0x21010303`), RUG the rugged-mode gaits (general obstacle `0x21010401`, grip obstacle `0x21010402`, high step `0x21010407`) (Luke, 2026-11-17). Jumps and other stunts are banned in both normal and AI modes, including the AI sub-modes on the vendor controller; the team is liable for damage caused by them. Switch into AI by command, not from the controller. The organisers report that teleoperation in AI mode is fast, and that lower speeds worked through `cmd_vel` sent programmatically. Unlock status on our robot: pending (organisers expected it by 17-18 Nov).
- **AI state, from the motion host manual** (DEEP Robotics "Motion Host Communication Interface", UDP section 1.2; the English excerpt from the organisers matches the Chinese copy read on 2026-11-17; codes UNVERIFIED on our robot until the lifted test):
  - Enter AI state `0x21010528`, exit AI state `0x2101052B` (simple commands, value 0, type 0).
  - In the AI state, the AI basic gait `0x2101052A` is the walking gait used for the stairs. AI jump `0x21010529` and AI stand `0x2101052C` are for posture adjustment only (the manual says not to command motion in them), and AI extreme-speed `0x2101052E` is not needed; none of the three is ever sent (C6). AI actions `0x2101030E` (handstand, flip, jump) are stunts and never sent.
  - Normal gait-switch commands (section 1.2.5) and the in-place/moving mode commands (1.2.4) are valid only outside the AI state, so returning to a normal gait means exit AI first, then select the gait. (The organisers' note says to switch back "using the usual commands you have been using for gait-switching"; the manual's restriction is taken as authoritative until checked on the robot.)
  - The robot cannot be switched into autonomous mode (`0x21010C03`, the mode in which it obeys velocity commands from the onboard computer) while in the AI state. So the robot must already be in autonomous mode when it enters AI; whether `/cmd_vel` velocity commands are obeyed in the AI state (the organisers say yes) is UNVERIFIED on our robot.
  - State report: `robot_basic_state` 16 means AI state; `robot_policy_state` gives the AI gait (0 basic, 16 jump, 18 stand, 20 extreme speed). How these reach ROS through `transfer` is UNVERIFIED.
- Crossing behaviour:
  1. Nav2 drives to the line-up pose, which lies in the cell before the stairs (the earliest cell where the AI state is allowed).
  2. Square up using left versus right ToF columns; confirm the stepped profile.
  3. Stop; request `GAIT_STAIRS` (C4), which the locomotion manager carries out as enter AI state, then AI basic gait, after checking the robot is in an allowed cell; pause SLAM mapping with `/slam_toolbox/pause_new_measurements` (`slam_toolbox/srv/Pause`; verified on slam_toolbox 2.6.10, 2026-11-15). The service is a toggle with an empty request. Its response `status` is `true` on both calls (success, not the new state; checked by `test_p1_pause.py`), so the behaviour reads the slam_toolbox parameter `paused_new_measurements` to know the state before and after each call.
  4. Walk forward slowly, holding heading from the IMU.
  5. Exit when the ToF shows level floor for `exit_level_frames` frames and pitch is under `exit_max_pitch_rad`: stop, request `GAIT_NORMAL` (exit AI state, then the normal gait) before the robot leaves the cell after the stairs, resume SLAM, hand back to Nav2.
  6. Abort on heading error over `max_heading_error_rad`, timeout `crossing_timeout_s` or pitch over `abort_max_pitch_rad`: stop, set PAUSED, log the reason.
- **As built, 2026-11-23 (P4-D9 to P4-D13; `core/stairs_crossing.py`):** the behaviour's stages are TURN (turn to the crossing direction given with the goal, then sidestep onto the line through the line-up point), LINEUP (square up on the ToF), CONFIRM (back off if the rise is under 0.45 m; a rise must be seen and shown to be a step, by the lidar slice from 0.50 m and by the ToF nearer), SWITCH (stand still, request the stairs gait and the SLAM pause, wait for the gait sequence), CLIMB (hold the heading; the end of the stairs is level floor near the robot and a level body after the body has tilted), CLEAR (walk on 0.20 m to about the middle of the next cell), RETURN (stand still, request the normal gait and the SLAM resume, wait). A refusal before the gait request leaves nothing changed, and mission control lets exploration try another side; a failure after it ends PAUSED for the operator. Simulated end to end on a competition-shaped arena (`test_v63_sim_competition.py`): the robot explores the near side, crosses and stands in the cell after the stairs within 0.10 m of the centre line, AI on in the cell before and off in the cell after.
- **Open, found in that simulation (2026-11-23): the position estimate after the crossing.** When mapping resumes, slam_toolbox matches the first scan against scans taken on the other side of the stairs and shifts the estimate by about 0.2 m, although the robot stands centred. The walls already mapped from the near side then lie too close to the estimated robot for Nav2 to turn in a 1 m cell, and the run ends PAUSED in the cell after the stairs. On the robot the AI gait's odometry over the crossing adds to it (P4-D8). The final cell is therefore not yet reached in a closed loop.
- **Centring between the sides of the stairs, 2026-11-25 (`rail_centre_enabled`; simulation only):** after squaring up and before the wall check, the crossing sidesteps to the middle between the two sides of the stairs as the lidar slice shows them (`stairs.rail_offset`: returns `rail_forward_min_m` to `rail_forward_max_m` ahead and `rail_side_min_m` to `rail_side_max_m` to each side; each side is the `rail_side_percentile` of its returns, so a riser showing between them does not count; the two must be `rail_width_min_m` to `rail_width_max_m` apart). Reason: the line-up point comes from the cell grid, which lay 0.16 m off the true middle in simulation, and the rails leave about 0.8 m. No two sides in the scan within `data_timeout_s`, or an offset over `rail_max_offset_m`: the map position stands. Not centred within `lineup_timeout_s`: the crossing is refused before any gait change. This is the one use of the lidar to recognise the stairs: the steps themselves are below the slice from the line-up point, the sides are not.
- **Without the ToF, 2026-11-25 (P4-D14; `tof_enabled: false` in `locomotion.yaml`):** no ToF sensor is available for the challenge. Steps 2 and 5 above change: squaring up uses the map heading after moving onto the line-up point, the step-or-wall check is the lidar slice alone at the known distance of the first riser, and the exit is judged from body pitch (up, down, then level). Untested in simulation when written.
- **Safeguards without the ToF, 2026-11-25 (P4-D15):** exploration offers only stairs sides with no wall in the map on the cell's near and far side (`stairs_walled_sides: false`), and drops a side where the crossing was refused with the robot within `stairs_refused_within_m` (0.25) of the line-up goal; the climb is aborted (AI kept, PAUSED) when `notof_descent_max_m` (1.2 m commanded) has passed since the body first tilted down with no level exit; `locomotion_manager` keeps the AI state as last commanded in `ai_state_file` across restarts (`run_robot.sh` sets it to `/tmp/mn_ai_state`). Unit-tested and simulated; UNVERIFIED on the robot.
- **Owner decisions, 2026-11-25 (P4-D16):** any refusal before the gait switch ends PAUSED (step 6 applies to refusals too; it is reported to exploration at the next start); without the ToF the robot stands `notof_lineup_back_m` (0.05) behind the line-up point for the wall check and the climb, with `notof_wall_max_m` 0.68. UNVERIFIED on the robot.
- Superseded 2026-11-17: the earlier assumption of a built-in stair gait. The stairs gait is the AI basic gait under the organiser rule above.
- Open, TODO(mission_nav), decided in the P4 plan: what an abort does about the AI state (stay in AI and stop on the stairs, or exit AI first; the rule allows AI anywhere from the cell before to the cell after); how "the cell after" is judged when the stairs cell's far side is not yet mapped; speed limits in AI mode (`max_linear_mps` applies to every command, C5).
- Main risk: the platform may be shorter than the robot body; sideways drift could take the robot off the edge.
- Open for P4, TODO(mission_nav) (raised 2026-11-15):
  - **Mapping during a manual stairs crossing.** Only the stairs behaviour pauses SLAM; teleoperation (vendor remote, `/cmd_vel/teleop`) and MANUAL do not, so a marshal or operator driving the robot over the stairs would map the steps as walls or misplace scans. Options: mission control pauses SLAM whenever the state is ON_STAIRS, whoever drives; or a sensor guard. A pitch guard does not fit (the `lab_walk` bag shows over 30 degrees of pitch while standing); a height-change guard from leg odometry needs leg-odometry z to track the stairs (UNVERIFIED; check on `stairs_walk`).
  - **Re-localisation after the pause.** While paused, `map -> odom` is held and the pose is carried by leg odometry. slam_toolbox's scan matcher searches a 0.5 m window (`correlation_search_space_dimension`), so leg-odometry drift above about 0.25 m over the crossing may misplace the first scans after resuming; loop closure (`loop_search_maximum_distance` 3 m) may repair it. Test on `stairs_walk` replay with the pause applied over the crossing.

### 2.8 Curtains (O3)

- Trigger: a curtain hint under about 1 s old, judged from its `header.stamp` (the camera frame time) (SPEC 7.3), plus mission_nav's own check with lidar and ToF.
- Geometry from the hint: `position` is the midpoint of the boundary shared by the near cell (robot's side) and the far cell; the push direction is from the near cell centre to the far cell centre.
- Behaviour: line up facing the curtain, push straight through at `push_speed_mps`, stop once past (`clear_distance_m` beyond the boundary midpoint along the push direction), hand back to Nav2. State PUSHING_CURTAIN.
- The curtain stays in the SLAM map (perception rejected removing curtain points). How Nav2 plans a route through the curtain gap: TODO(mission_nav) (e.g. mission control sends the goal beyond the curtain only to the behaviour, not to Nav2).
- Curtain material, stiffness and lidar visibility: UNVERIFIED.
- **Covered lidar (owner, 2026-11-24):** passing through, the curtain may (small chance) drape over the lidar and cover it. The robot must then turn on the spot for a while until the lidar sees clearly again; SLAM must not map from a covered lidar.
- **As built, 2026-11-25 (plan P5, decisions P5-D8 to P5-D10; simulation only, nothing run on the robot):**
  - The stairs registry keeps curtain hints (confidence at least `curtain_min_confidence`) as cell pairs on `/mission_nav/curtain_sides`. **One curtain and one staircase (owner, 2026-11-25, `curtain_single`, `stairs_single`; `core/evidence.py`):** the course has one of each, so the registry keeps the side or cell with the most evidence (the sum of the confidences of its accepted hints); another replaces it only once its evidence is greater. During a push (`PUSHING_CURTAIN`) the pushed side, and while `ON_STAIRS` the stairs cell, are not replaced (evidence still accumulates), so the crossing is still recognised. Run2 of 25 Nov: two curtain hints on adjacent sides of one cell; run4: stairs hints for (2, -1) (real), (2, -2) (false, last) and (2, 0) (under 0.6). A first decision the same day, newest hint wins, was replaced: with run4's order it would have kept the false (2, -2). Exploration offers a `KIND_CURTAIN` goal for such a side only where the map shows a wall there (a curtain the lidar does not see is open floor to Nav2), when nothing else is left on the robot's side, and while the curtain has not been passed or something is left beyond it. The curtain is pushed through again, from the other side, if work is left on the near side.
  - Mission control drives to the centre of the near cell and pushes only if a hint for that side is under `curtain_hint_max_age_s` old; it waits `curtain_wait_s` for one, then reports the goal failed. The push is the `push_curtain` action: turn onto the line through the two cell centres, walk straight to the far cell centre at `push_speed_mps`. No progress for `push_stall_s` (a wall taken for a curtain): walk back `push_backoff_m`, fail, and exploration tries the side at most `max_goal_attempts` times.
  - **Covered lidar:** `curtain_behaviour` computes, for every scan, the share of beams within `cover_front_half_angle_rad` of straight ahead that have a return. Under `cover_share` (0.2) for `cover_hold_s` (1 s) the lidar counts as covered, over `clear_share` (0.6) for as long as clear; the verdict is on `/mission_nav/lidar_covered`. In the three runs of 2026-11-24 the share never fell under 0.2 (lowest 0.22, once; typically 0.84 to 0.88). While exploring or heading for the final cell, mission control then cancels its Nav2 goal (not counted as failed) and runs `clear_lidar`: SLAM paused, turns of `shake_arc_rad` (0.8) either side of the heading until the lidar is clear, SLAM resumed. After `shake_timeout_s` (30 s) the action fails with SLAM left paused and the run ends PAUSED. Arcs, not full turns: there is no room for a full turn in a cell (history 2026-11-24). What a covered lidar's scan really looks like is UNVERIFIED.
  - **A wall is not a cover (2026-11-26, run9).** Nose to a wall, the wall is inside the slice's `range_min` (0.45 m) and the beams ahead are empty, while the sides still have returns (run9: 0.17 to 0.22 of all beams; 0.35 to 0.44 before). The lidar counts as covered only if, as well, under `cover_all_share` (0.08) of all beams have a return. What a really covered lidar returns stays UNVERIFIED.
  - **A curtain hint stays good for the run, and the curtain is pushed as soon as one side is explored (owner, 2026-11-27, run70: "The curtain hint should stay up until both grids on either side of the curtain have been explored. When the grid on one side of the curtain has been explored, the robot should navigate to the other side of it").** (1) `curtain_fresh_hint_required` false: once lined up, the push starts without waiting for a hint under `curtain_hint_max_age_s` old. **This departs from docs/SPEC.md 7.3 ("Mission_nav acts only on a hint under about 1 s old"): that row needs all owners' agreement; true restores it.** (2) `curtain_when_one_side_explored`: a curtain between a passed cell and one not passed is a goal like a cell's and is taken when it is the nearest thing to do, not only when nothing else is left. (3) Standing in a cell beside a known curtain whose other side is not explored (driven there by hand, then `rr go`; owner, 2026-11-27: "If the robot starts there, it should immediately move through the curtain"), the push is the first goal, before any cell goal, whether or not the cell it stands in counts as passed. After a push both cells count as passed. Still only where the map shows a wall on that side, and still pushed once for its own sake if both cells were reached another way. In run70 no curtain hint reached mission_nav before exploration had ended (the first came 167 s after the start).
  - **A terrain cell is assumed behind every curtain (owner, 2026-11-25: "assume there is a terrain cell behind the curtain when passing through it"; the photos of the same day show a raised wooden base behind the curtain).** The stairs registry adds the cell behind a curtain to the terrain cells once the robot has crossed that side during the push (`curtain_far_is_terrain`, state `PUSHING_CURTAIN`); not when the curtain is reported, since a false curtain hint on a wall then closed the cell behind it to Nav2 (integrated simulation, 2026-11-25). The push is then walked in the terrain gait at `terrain_speed_mps` (`curtain_terrain_gait`), with the terrain crossing's pitch limit, and ends at the far cell's centre still in the terrain gait. Standing in a terrain cell, exploration's next goal is the way out of it, a `KIND_TERRAIN` goal whose route starts at that cell's centre: straight on if that side is open in the map, else a side with something left beyond it, else any open side, and back through the curtain only when nothing else is open. Mission control sends no Nav2 goal for a route that starts within `door_at_m` of the robot (Nav2 cannot plan inside the keepout). The ordinary gait comes back at the end of that crossing. Simulation only; curtain hints whose far cell is not terrain would cost one slow cell, nothing else.

### 2.9 Uneven terrain (O2)

- Nav2 crosses at a reduced speed limit (`terrain_max_speed_mps`, applied by the locomotion manager) while the state is ON_TERRAIN. Terrain hints from perception, confirmed by the ToF, switch the limit.
- Gait for terrain: a normal gait only; the AI state is not allowed on terrain (organiser rule, section 2.7). Candidates from the motion host manual (section 1.2.5, valid only outside the AI state and in moving mode): general obstacle gait `0x21010401`, grip obstacle gait `0x21010402`, high-step obstacle gait `0x21010407`. These are the organisers' RUG gaits (REG is the flat-ground gaits; section 2.7). Choice among them: TODO(mission_nav), P5. Cell type and geometry: UNVERIFIED. **Owner, 2026-11-24:** the rotating-pipe obstacle (section 2, arena facts) must be stepped over in the high-step gait `0x21010407`; the general obstacle gait used in the 2026-11-24 runs is not enough (`plans/FINDINGS_20261124.md` 5.1).
- No detours on terrain (SPEC 7.3).
- **As built, 2026-11-25 (plan P5, decisions P5-D1 to P5-D7; simulation only, nothing run on the robot):**
  - Slots and the pipe cell are no longer on the course (owner, 2026-11-25; section 2.2). What follows about them is kept as built.
  - Slots hints (`KIND_SLOTS`, docs/SPEC.md 7.3, 2026-11-25) are taken exactly as terrain hints: same cut-off, same crossing, same high-step gait (a slots-specific gait is allowed by the contract; none chosen).
  - Terrain cells come from perception's `KIND_UNEVEN_TERRAIN` hints (confidence at least `terrain_min_confidence`), kept for the run by the stairs registry on `/mission_nav/terrain_cells` and added to Nav2's keepout. One gait for all of them: `terrain_gait_code` is RUG high step.
  - **Cells walked on flat floor are not terrain (owner, 2026-11-26, run9: "Ignore terrain hints for any cell the robot has already passed in the normal gait, with the start cell always exempt").** The stairs registry ignores terrain and slots hints for the start cell (0, 0), and for any cell in which the robot has been within `terrain_walked_radius_m` (0.25) of the centre while Nav2 drove it in the ordinary gait (EXPLORING, APPROACHING, FINISHING), `core/walked.py`; `terrain_ignore_walked` (true). Cells already terrain or stairs are not recorded as walked. In run9 a false hint (0.71) closed the start cell and the robot left it by the terrain crossing, in the terrain gait.
  - **Wall check of the terrain crossing (2026-11-26, run9: that crossing walked the robot into a wall).** While walking a leg, the crossing aborts with `wall ahead` when the scan's free distance ahead is less than the way left to walk straight on plus `terrain_wall_front_m` (0.30: the body ahead of its centre), for `terrain_wall_hold_s` (0.3). Free distance: the nearest return in the lane `terrain_wall_half_width_m` (0.20) either side of straight ahead, measured along the heading (a lane, not a sector: a corridor's side walls must not count). A return last seen within `terrain_wall_near_m` (0.10) of `range_min` and then lost is a wall inside `range_min` until a return comes back or the robot has moved further than that distance (it went through: a curtain). Not checked when pitched over `terrain_wall_max_pitch_rad` (0.15), and not in the curtain push. A wall 0.51 m beyond the end of a leg (the far wall of the cell it ends in) leaves 0.21 m of margin.
  - **Terrain gait first, and until the robot is down (owner, 2026-11-26, run11: the tile lay one cell beyond the cell reported, the crossing ended on top of it and asked for the normal gait there; "Terrain gait should be active when the robot is in doubt").** (1) A terrain route that starts within `terrain_at_m` (0.6) of the robot gets no Nav2 approach, and an approach that fails that near counts as arrived. (2) The behaviour asks for the terrain gait where the robot stands, then turns and sidesteps onto the line (`terrain_gait_first`, `terrain_align_tol_m` 0.04). (3) It counts tilt episodes (|pitch| over `terrain_tilt_on_rad` 0.26, then under `terrain_tilt_off_rad` 0.17; everywhere else is flat): up onto a tile is one, down another. At the end of the route a robot that is tilted, or has climbed and not come down, walks straight on until it is down and `terrain_level_m` (0.30) further, at most `terrain_extend_max_m` (1.02), with the wall check on. Still up at the limit: the crossing ends without the normal gait (the terrain gait stays; the locomotion manager keeps its speed limit while that gait is the last one sent). (4) A crossing that fails after the gait switch is a failed goal and exploration goes on in the terrain gait (`terrain_fail_pauses` false; before: PAUSED).
  - **Tilt decides what is a tile (owner, 2026-11-26; run10, run11).** Every terrain hint that could be checked against the IMU was wrong, at mean confidences of 0.59 to 0.84 (up to 0.92): no confidence cut-off separates them. The stairs registry drops a terrain cell whose middle (`terrain_level_radius_m` 0.35) the robot has passed without tilting over `terrain_tilt_on_rad` (0.26, pitch or roll), and ignores further hints for it (`terrain_level_drop`). A cell is not yet made terrain from tilt alone: tilt marks a tile's edges, half a body length from the robot's centre.
  - **Terrain cells are driven through like any other cell (owner, 2026-11-26, run10: perception reported eight terrain cells, all were closed to Nav2 and nothing was reachable; "Goal should be able to be set in terrain tiles ... it paths into a terrain tile like any other tile (goals still set for cell centres for terrain tiles as well), just that it switches gait in the tile before and only switches back after getting off the terrain tile (checked by making sure robot pitches down then back to flat terrain). If getting off terrain and exiting into a tile with props that take up space in the tile, the robot should just remain in terrain gait").** This replaces the scripted crossing of the next two bullets, which stays in the code behind three switches that must agree: `terrain_drive_through` true for exploration and mission control, `terrain_keepout` false for the stairs registry.
    - The stairs registry keeps terrain cells out of the keepout mask; exploration treats them as ordinary cells (goals in their centres, paths and routes through them, passed like any cell). No `KIND_TERRAIN` goal and no ON_TERRAIN state: the state stays EXPLORING. The cell behind a curtain is still taken as terrain by the registry, so the terrain gait stays on there.
    - Mission control sets the gait (`core/terrain_gait.py`). Terrain gait when the robot is in a terrain cell, or the way ahead enters one within `terrain_ahead_m` (0.8) of path: Nav2's plan (`plan_topic`) from the point nearest the robot, or the straight line to the goal before a plan has come. On a straight way in that is in the cell before, at the latest 0.29 m before its centre.
    - Back to the ordinary gait only when all of these hold: the robot's centre is `terrain_clear_m` (0.35) from every terrain cell; the way ahead enters none; it is not up (tilt episodes as in the crossing: over `terrain_tilt_on_rad` 0.26 then under `terrain_tilt_off_rad` 0.17, pitch or roll, is one episode; the climb is one, the descent the next, an odd count is up); after a descent it has walked `terrain_level_m` (0.30) level; and the occupied map area more than `terrain_props_inset_m` (0.20) inside the sides of the cell it stands in is under `terrain_props_min_m2` (0.01). A level walk of `terrain_flat_reset_m` (1.0) in one go clears the count (a stumble, or a start on a tile). A cell reported as terrain and crossed without tilting needs no descent. Standing between goals the gait is not switched back; that is decided when the next goal is sent.
    - A switch: the Nav2 goal is cancelled without an outcome, the robot stands `gait_stop_hold_s` (1.5), the gait is requested (refused as `not_stopped`: again after `gait_retry_s`, `gait_retries` times), `gait_settle_s` (2.5) later the same goal is sent again. A request that fails otherwise is not repeated and the run carries on. The speed limit of the terrain gait is the locomotion manager's (`terrain_max_speed_mps`, while the terrain gait is the gait last commanded). A start (`rr go`) on or within `terrain_clear_m` of a terrain cell, or up by the tilt count, requests the terrain gait instead of the ordinary one.
    - The IMU goes through the IMU guard and is read only once a terrain cell is known.
    - UNVERIFIED on the robot: Nav2 driving over a tile (the lidar slice tilts on the edges: false returns in the costmap and the map are possible, and the map inside a terrain cell was the reason for the scripted crossing, plan P5); the props threshold on the robot's maps; about 4 s standing per switch.
  - **Gaits of a run (owner, 2026-11-27: "instead of using the flat terrain gait, the robot should use default rugged gait by default, and hi step rugged gait for terrain. Also add an option to start the run with the whole run being in hi step rugged gait. The only exception to this rule is the stairs, which should always be ran in AI gait").** `normal_gait_code` is RUG general obstacle `0x21010401` (was REG low speed `0x21010300`); `terrain_gait_code` stays RUG high step `0x21010407`; the stairs keep the AI gait (2.7). `rr hi-step on|off|status` (owner, 2026-11-27: "The option for default hi step should be available through the dashboard buttons"): the choice is kept on the robot (`/tmp/mn_hi_step_run`, cleared by a power cycle) and passed to the next `rr up` and restart as `hi_step_run:=true`, and a running stack is switched through `/mission_nav/hi_step_run` (`std_srvs/SetBool`), taking effect at its next goal or start; the dashboard buttons are in `plans/PATCH_DASHBOARD_BUTTONS.patch` for perception. Also by hand: `rr up hi_step_run:=true` (mission control `terrain_gait_whole_run`). With it the high-step gait is requested at the start, asked for again after the stairs, and never switched back; the terrain speed limit (`terrain_max_speed_mps` 0.15) then holds for the whole run. UNVERIFIED on the robot: a whole run in a RUG gait (the body stands about 0.12 m lower than leg odometry reports in the obstacle gait, measured 2026-11-24, which moves the height slice), and 0.3 m/s in the general obstacle gait.
  - **A tilt belongs to the cell under the raised end of the body (2026-11-27, run69).** The tile in (1, -1) was flat on top: 16 to 20 degrees nose up while the robot climbed on, 5 to 7 degrees with it in the middle. The rule of 2026-11-26 read the tilt in the cell's middle only, called the tile level, dropped it and ignored its hints; the next goal went into it in the ordinary gait and stalled at its edge. Now (`core/walked.py` `LevelCrossings`): nose up counts for the cell under the front of the body (`terrain_body_half_m` 0.285 ahead of the centre), nose down for the cell under the rear, roll for the centre's cell; a terrain cell is dropped only if its middle was passed and no tilt over `terrain_tilt_on_rad` was ever its. Pitch sign checked on run69: negative is nose up.
  - **No detour on or beside terrain, and none to an explored cell (owner, 2026-11-27, run69: "The robot should not be pathing through explored cells unless it needs to path through those cells to get to an unexplored cell").** In run69 an attention request for the explored cell (2, 0) was accepted 1 s after the robot had climbed onto the tile and turned it round there (with terrain driven through the state stays EXPLORING, so the ON_TERRAIN rule no longer held). Mission control now declines a request while a gait switch is under way, the robot is up by the tilt count, or within `terrain_clear_m` of a terrain cell; and declines a request for a cell the robot has stood in the middle of (`detour_explored_radius_m` 0.35), unless `detour_explored_cells` is true. This removes second views of cells already explored: to agree with Anton (docs/SPEC.md 7.3 lets mission_nav decline).
  - With `terrain_drive_through` false: a terrain cell is never a Nav2 goal or on a Nav2 path. When nothing else is left on the robot's side, exploration offers a `KIND_TERRAIN` goal: the line-up point (centre of a neighbouring cell whose side to the terrain cell is not a wall) and a route. The route goes straight through to the opposite cell, or stops at the terrain cell's centre and turns left or right to a side that is not a wall (owner, 2026-11-25). Turning on the spot, on a terrain tile too, is allowed since the pipe and the slots left the course (owner, 2026-11-25); until then a cell that could be crossed straight was never turned in. Cost: the distance to the line-up point, plus `terrain_turn_penalty_m` for a turn, plus twice that for an exit with nothing left beyond it, so straight on wins unless only a side exit leads to work left. A crossing is offered while the cell has not been crossed or something is left beyond its exit, in either direction, as often as needed; stairs stay one way.
  - Mission control drives to the line-up point and runs the `cross_terrain` action (state ON_TERRAIN): turn to the entry direction and sidestep onto the line, stand still, terrain gait, walk the route at `terrain_speed_mps` (0.10) with the heading held, no sideways command and the turn rate capped at `go_max_turn_rps`, stand still, ordinary gait. Aborts: `terrain_timeout_s`, heading error over `max_heading_error_rad`, pitch over `terrain_max_pitch_rad` (0.7 since 2026-11-25) for `terrain_pitch_hold_s` (0.2) without a break, no progress for `terrain_stall_s`. A gait request refused as `not_stopped` is sent again after `gait_retry_s` (1.0), up to `gait_retries` (3) times; other refusals abort (run4, 25 Nov: the robot was still settling after a crossing in the high-step gait). A failure after the gait request ends PAUSED for the operator; a refusal before it is reported failed and exploring goes on.
  - No ToF is used for now (owner, 2026-11-25: to be added later): progress comes from the SLAM pose. `core/straight_crossing.py` keeps its inputs in one structure so that a ToF condition can be added without changing the stages.
  - **The run's ordinary gait** is requested by mission control at each start (`start_gait_enabled`, `GAIT_NORMAL`, i.e. `normal_gait_code`), and no goal is sent for `start_gait_settle_s` after it. The crossings return to it.
  - What the sensors see of the pipe (`test_pipe_geometry.py`, dimensions UNVERIFIED): the slice does not show it at the body height leg odometry reports and does once the body is 0.12 m lower; the ToF sees only the edge of the base from the cell before; the depth camera sees the pipe.

### 2.10 Attention requests

- Accept or decline by priority (APPROACH above SECOND_VIEW), expiry, the detour budget (about 20 s each, about a quarter of the run in total) and state (never on stairs or terrain) (SPEC 7.3).
- Accepted: state APPROACHING. The goal is in the target cell (`cell_x`, `cell_y`); when `has_point` is set (e.g. a QR code on a side wall), the goal pose faces `point` at decoding distance instead of the cell centre. Return to exploration when reached, expired or cancelled.
- How perception learns the outcome: not in the contract today; TODO(both) if needed.

---

### 2.11 Robot data verified from bag `lite3_20261111_113315` (2026-11-15)

Recorded 2026-11-11 on the robot, 250 s, 18.8 m walked, about 1836 degrees of total turning. Stored at `~/bags/lite3_20261111_113315/` on the dev machine (not in git). Facts read with `ros2 bag info` and `rosbag2_py`:

| Topic | Type | Frame | Rate in bag |
|---|---|---|---|
| `/livox/points` | `sensor_msgs/PointCloud2`, fields x y z t intensity tag line, about 19 900 points per message | `livox_frame` | 10 Hz |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | | 10 Hz |
| `/livox/imu` | `sensor_msgs/Imu` | `livox_frame` | 26 Hz |
| `/imu/data` | `sensor_msgs/Imu` (orientation filled; covariance 0) | `base_link` | 26 Hz |
| `/leg_odom` | `geometry_msgs/PoseWithCovarianceStamped` | `odom` | 26 Hz |
| `/leg_odom2` | `nav_msgs/Odometry` (same pose as `/leg_odom`, plus twist) | empty `frame_id` and `child_frame_id` | 26 Hz |
| `/us_publisher/ultrasound_distance` | `std_msgs/Float64` | | 26 Hz |
| `/tf` | `tf2_msgs/TFMessage` | | 0 messages: nothing publishes `odom -> base_link` |

- **Static TF** (`/tf_static`): `base_link -> livox_frame` at (0.187, 0.000, 0.125) m, pitched down about 15 degrees (quaternion y = 0.131); `base_link -> camera_link -> camera_depth_frame -> camera_color_frame -> camera_color_optical_frame` (camera pitched down about 20 degrees).
- **Two clocks.** `/imu/data`, `/leg_odom` and `/leg_odom2` are stamped with a robot clock about 1 794 393 761.7 s behind wall time (stamps around 3000 s); the offset drifted 0.05 s over 250 s. `/livox/*` are stamped in wall time. TF lookups that mix the two fail, so leg odometry must be restamped before use (P1).
- **Leg odometry is planar:** roll and pitch are always 0; z ranged 0.18-0.34 m (about 0.32 m standing, so `odom` z = 0 is near floor level). Body roll and pitch come only from `/imu/data` (ranges in this bag: roll -44 to +29 degrees, pitch -41 to +40 degrees; cause not checked).
- **Lidar view:** with the 15 degree downward pitch, the Mid-360's lower limit of -7 degrees becomes about -22 degrees ahead of the robot and about +8 degrees behind it. Verified 2026-11-18 (P1 G3 floor bag): lowest beams -21.8 degrees ahead, -7.6 degrees to the sides, +8.8 degrees behind. Floor first seen 1.35 m ahead, 1.4 m at 30 degrees, 1.75 m at 60 degrees, 3.1-3.5 m to the sides, never behind. An object of height h is seen ahead only beyond 0.19 + (0.47 - h) / 0.40 m (h = 0.10 m: 1.1 m; 0.30 m: 0.6 m), to the sides beyond (0.47 - h) / 0.13 m (0.10 m: 2.8 m; 0.30 m: 1.3 m), and never behind when lower than the lidar (about 0.47 m), so 0.35 m walls behind the robot are not in the scan. Lidar height about 0.45 m above the floor (0.32 + 0.125). Verified 2026-11-18 on the robot standing: tape 0.43 m; leg odometry z 0.322 m + 0.125 m = 0.447 m; a plane fit to the floor in the P1 G3 floor bag puts `base_link` 0.341 m above the floor (rms 0.5 cm), i.e. the lidar 0.466 m above it. `tf_static` `base_link -> livox_frame` (0.187, 0, 0.125) m, pitch 15.06 degrees.
- IMU rates of 26 Hz were a recording limit. Live on the Group 9 computer (2026-11-18, P1 G3): `/livox/imu`, `/imu/data` and `/leg_odom2` arrive at about 169 Hz on average, with a median spacing of 5.05 ms (about 198 Hz) and gaps of up to 1.25 s that hit all three topics at the same moment (24 gaps over 50 ms in 30 s), so the gaps come from the domain bridge or network, not the sensors; samples in a gap are lost, not delayed. `/livox/points` 10 Hz, arriving 131 ms after its stamp (median; p95 0.40 s, max 1.38 s). At standstill: `/imu/data` gyro bias under 0.09 deg/s per axis, orientation within 0.05 degrees of its accelerometer tilt and within 0.33 degrees of the floor-plane fit; `/livox/imu` acceleration is in units of g (|a| = 0.996), not m/s^2, and its tilt confirms the 15 degree mount pitch (15.4 degrees); `/leg_odom2` does not drift (0.0000 m in 30 s) and reports zero roll and pitch. `/imu/data` and `/leg_odom2` stamps are robot-clock time (about 2800 s), `/livox/*` stamps are wall-clock time, as in the bag.

### 2.12 Booklet v6.3 (read 2026-11-23): what changes for mission_nav

Source: `SUTD_Legged_Robot_Challenge_Booklet_2026_v6.3.pdf` (section letters and page numbers in brackets). `docs/SPEC.md` still summarises v5.1; the changes to it are proposed to both owners (history 2026-11-23). Until they are agreed, this section is the mission_nav reading.

- **Arena shape (H, p. 22; sample p. 28).** A fixed 3 x 5 block of cells plus one more cell, the final cell (drone launch area), outside the block. The start is always in the first row; the start heading may vary and need not point towards the final cell. `max_arena_cells` is 16. Layouts: two for practice, an undisclosed one for the preliminary rounds, possibly another for the final.
- **No arena-specific input, no parameter changes (H "Prohibited Actions", K.2).** Teams must not enter maps, coordinates, routes, mission locations or exit positions, nor change software or runtime parameters after the software freeze, including between rounds. So the `final_cell` fallback, `allowed_cells` and `lab_keepout_cells` are lab-only: a competition run must find the final cell itself (2.6). The nodes warn when they are set. Permitted: predefined start and restart procedures, monitoring, judge-approved manual recovery.
- **Stairs are on the only route to the exit (FAQ 1).** Reaching the final cell needs the stairs: by the crossing behaviour, or by manual teleoperation as one intervention. The final-cell stop (10), the autonomy bonus and the drone launch all depend on reaching it. Mission control does not yet call `cross_stairs` (open, P4/P6); this is now on the critical path.
- **AI gait (F.6, F.7, FAQ 12).** Enter AI one cell before the stairs, exit one cell after; AI on any other cell or terrain earns no points for it, "whether intentionally or due to incorrect terrain identification". Matches 2.7 and P4-D6. `lab_ai_gait` stays lab-only.
- **Curtains (D.4, FAQ 1-2).** Mounted at about 1 m; never at the entrance to a scene cell, at the entrance to the stairs cell, or at the start or exit. Routes around a curtain may exist, and what lies behind one may not lead to the exit: passing through is worth 15 but is not always needed to finish.
- **Scene cells are at floor level; neighbours may be raised (FAQ 3).** The robot may come down into a scene cell from a raised terrain cell.
- **Stopping in the final cell (D.8, G).** All four legs inside the cell, no leg touching or over the frame: 10 points, autonomous only. After that the robot may be teleoperated to face the target. The +10 for autonomous repositioning is no longer in the bonus table (G), though drone rule 11 still mentions it: unclear, ask the organisers.
- **Manual intervention (F.2-F.5, G).** The captain may switch to manual teleoperation or have the robot repositioned, with the marshal; each counts as one intervention. Autonomy bonus on reaching the final cell with at least one valid mission report: +20 with at most 1 intervention, +10 with 2, +5 with 3. Teams should switch between manual and autonomous quickly (F.5). Finding of P2 G3: while our stack streams `/cmd_vel` the remote's sticks do not drive, so a hand-over to manual and back needs our output to stop and resume (O1, 2.4; open).
- **Session and restarts (H, F restarts 8-11).** One 12 minute session for the ground run and up to three drone launches (drone last). Ground re-attempts are allowed within it; each restart is a new attempt with cleared maps and state, and the best attempt counts. Time is only a tie-breaker; there is no completion-time bonus. `expected_run_s` (360) predates this: owner decision.
- **Scores (G).** Terrain cell 5 each (4); stairs 10 (was 20); curtain 15; stop in the final cell 10; major collision -10; manual recovery no longer costs 10 but lowers the autonomy bonus.
- **Start-up (H).** Robots and NUCs are handed in powered off and powered on only when the team is next or on standby, so the start procedure runs from a cold boot under time pressure.

Built for these rules on 2026-11-23 (owner: "1-4: Proceed as recommended"):

- **Final cell from the arena shape** (`core/walls.py`, `arena_block_*` parameters): a 3 x 5 block around the start fits when its boundary is wall except for exactly one open side, the doorway, with at most `arena_block_max_unknown_sides` (3) unmapped. If exactly one block fits, the position beyond the doorway is the final cell, whichever of its walls is missing, and its three other sides are closed to exploration. The same shape drops false openings: an open area inside the arena (two wall-less cells in a row) no longer closes the doorway of a cell beside it. If no 3 x 5 block is possible the rule stays silent and the opening rule works as before.
- **The run ends in the final cell** (`core/explore.py`, mission control): the final cell is kept for last; when nothing else is left exploration answers `KIND_FINAL`, mission control enters FINISHING and drives there, and on arrival sets the pause lock, turns to the opening, and stays FINISHING with the lock until the `launch_align` service (2026-11-26). A failed final goal is retried up to `max_goal_attempts` times, then the run ends PAUSED.
- **Stairs** (stairs registry, exploration, mission control): perception's `KIND_STAIRS` hints (confidence at least `stairs_min_confidence`, 0.5) make a cell a stairs cell: closed to goals and paths, kept out by Nav2, and known to the locomotion manager for the gait's cell rule. When no goal and no final cell can be reached, exploration answers `KIND_STAIRS`: a line-up point `stairs_lineup_distance_m` (0.51, the centre of the cell before) and the crossing direction. Any side whose line-up point can be reached is offered; sides with no wall on their line (read in a narrow band, `stairs_side_band_m`) come first, and a side is dropped after `max_goal_attempts` failures. Mission control drives there and runs `cross_stairs` with the point and direction (ON_STAIRS); the behaviour turns, centres and squares up itself (2.7). After a crossing exploration carries on from the far side. Stairs are crossed one way only: none is offered once the start cell cannot be reached from the robot. A failed crossing ends PAUSED for the operator. **Without a stairs hint from perception the robot does not cross**: it ends PAUSED before the stairs and needs a manual intervention.
- **No reversing from the start (owner, 2026-11-26: "it CANNOT reverse from start").** Run10 and run11: the first goal failed within 0.5 s and Nav2's back-up recovery reversed the robot (0.30 m in run10) into the wall behind the start cell. The locomotion manager, the last stage before the robot, sets any backward `linear.x` to zero while the robot is in the start cell (0, 0) or its cell is not known, whatever the source (Nav2, a behaviour, the escape step, teleop on our mux); sideways and turning parts pass (`start_no_reverse`, `core/limits.py` `no_reverse_at_start`).
- **Late lidar (2026-11-26).** Cause of those failed goals: on the robot the lidar, IMU and leg odometry reach us at 5 to 8 Hz and 0.8 to 1.2 s late (all bags since 25 Nov show the three at one common rate; the cause on the robot's side is not known). slam_toolbox stamps `map -> odom` with the scan time plus `transform_timeout`, so with 0.2 s the transform was always about 1 s old and Nav2's controller refused it. `slam.yaml` `transform_timeout` 2.0; the controller's `transform_tolerance` 0.5. Waiting for fresh data before the first goal would not help: the delay is there for the whole run.
- **Ending short retries by itself (owner, 2026-11-26).** When exploration ends short with cells left, mission control waits `auto_retry_wait_s` (5) and asks again with `OUTCOME_RETRY`, as `rr go` does, up to `auto_retry_max` (3) times in a row; a goal reached in between, or a start by the operator, gives the retries back. Then PAUSED as before. The retry now also gives terrain crossings their tries back.
- **Manual hand-over** (O1; `manual_service` `/mission_nav/manual`): mission control cancels its goal, publishes MANUAL and sets the lock; the locomotion manager sends `manual_zero_count` zero velocities and then publishes neither velocity nor heartbeat, so the remote drives (P2 G3: while we stream, the sticks do not). `set_gait` is refused in MANUAL. `/mission_nav/start` from MANUAL resumes exploring; the mission start message is not sent again. UNVERIFIED on the robot: that stopping our stream is enough for the sticks (HUMAN test); which mode switch the robot needs on each side of it.
- **Restart** (`tools/run_robot.sh`): `up` starts the stack detached from the terminal and waits for the arena frame and Nav2; `restart` stops it (zero velocity first) and starts it again with a fresh map, arena frame and mission state; `go`, `manual`, `stop` call the services; `rec` records a bag. A predefined procedure in the sense of booklet H.
- **Stairs gait switch:** `mission_nav.launch.py` argument `stairs_gait` (default true) sets `stairs_gait_enabled`; `locomotion.yaml` keeps false so the P2 gate tests are unchanged.

### 2.13 No ToF sensor (owner, 2026-11-25)

The only VL53L7CX breakout is faulty and cannot be replaced before the challenge. Owner, 2026-11-25: "the ToF sensor will no longer be a part of the project. Hints from the perception side should be used to identify terrain cells and obstacles such as stairs and curtains"; "Remove the ToF related parts from the tests and requirements"; "Trust the perception side hint for the stairs."

- `tof_node` is not started by `mission_nav.launch.py`. The `lite3_tof` package, the firmware and the ToF branches of the stairs code stay in the tree behind `tof_enabled` (false), with their unit tests; nothing depends on them.
- Stairs are crossed with the lidar slice and IMU pitch only (P4-D14, section 2.7): line-up on the map pose, a wall refused when the slice shows one within `notof_wall_max_m`, the climb holding the crossing direction, the end judged from pitch (up, down, level).
- **The stairs hint is trusted.** The slice cannot see a wall nearer than its `range_min` (0.45 m), and a wall at the cell side is 0.46 to 0.48 m from the line-up point, so the wall check fails if the robot stands a few centimetres too near (`test_stairs_lidar_geometry.py`). A wrong hint for a walled side is not reliably caught.
- Requirements dropped with the sensor: P4 gates "tof_node against a fake serial port", "ToF on the robot", "ToF versus Orbbec depth", and the ToF parts of the other P4 gates (section 7); decision D4 (section 2.2) no longer applies; section 5.11 describes a node that is not run.

## 3. Packages and code layout

```
src/mission_nav/
  CLAUDE.md
  lite3_mission/                    ament_python
    package.xml  setup.py  setup.cfg  resource/
    lite3_mission/
      nodes/                        thin ROS 2 wrappers, one file per node
        mission_control_node.py     state machine, /mission/state, attention handling
        exploration_node.py         frontiers and cell coverage; /mission_nav/next_goal (P3)
        arena_frame_node.py         static map -> arena at start-up (SPEC 6.1; P3)
        tf_util.py                  planar TF lookups
        stairs_registry_node.py     confirmed stairs, markers, keepout mask
        odom_bridge_node.py         leg odometry + IMU tilt -> odom TF (section 5.5)
      core/                         ROS-free logic, unit-tested with pytest
        clock_sync.py               robot-clock offset estimator
        frames.py                   quaternions, footprint / base_link split
        state_machine.py            P3: PAUSED, EXPLORING, APPROACHING
        grid.py                     occupancy grid helpers, safe mask, wavefront
        frontiers.py
        cells.py                    arena cell grid (SPEC 6.2), cell sides, coverage bookkeeping
        walls.py                    cell-side wall model, outer-opening detection (P3-D4)
        explore.py                  next-goal choice, virtual walls at openings
        arena_frame.py              map -> arena from the start pose
        attention.py                accept/decline rules, detour budget
        hints.py                    hints by hint_id, curtain freshness
        keepout.py                  keepout mask generation
    config/
      mission_nav.yaml              node parameters
      slam.yaml                     SLAM parameters (section 9 choice)
      nav2.yaml                     Nav2 parameters (keepout filter; lab keepout cells since 2026-11-21)
      navigate_to_pose.xml          Nav2 behaviour tree without spin
      slice.yaml                    pointcloud_to_laserscan parameters
      remappings.yaml               topic remaps for nodes from other packages, read by the launch file
    launch/
      mission_nav.launch.py         all mission_nav nodes
      mission_nav_bag.launch.py     same, with use_sim_time for bag replay
    test/                           unit and launch tests; also the closed-loop simulation (not collected):
                                    fake_robot.py, arenas.py, world3d.py (2.5D heights), gz_world.py (Gazebo world),
                                    sim_props.py and props/ (survivor, QR, hazard prints and floor objects)
  lite3_locomotion/                 ament_python
    lite3_locomotion/
      nodes/
        locomotion_manager_node.py  limits, watchdog, terrain check, gait, robot interface
        stairs_behaviour_node.py
        curtain_behaviour_node.py   curtain push, terrain crossing, covered-lidar turns (one node, P5)
      core/
        limits.py                   clamping, watchdog, stop detection, ToF stop check
        unstick.py                  stuck-turn detection and the escape step (P5, 2026-11-25)
        gait.py                     gait request to code, C6 allow-list and deny-list
        stairs.py                   line-up, exit and abort checks from ToF/IMU
        straight_crossing.py        crossing along straight legs: terrain cells and curtains (P5)
        lidar_cover.py              covered-lidar detection from the scan; the turns that shake it off (P5)
    config/
      locomotion.yaml
      twist_mux.yaml                sources, priorities, timeouts, lock
    launch/
    test/
  lite3_tof/                        ament_python
    lite3_tof/
      nodes/tof_node.py             serial reader, publishes 8x8 distances
      core/serial_protocol.py       frame parsing
    config/tof.yaml
    test/
  lite3_sim/                        ament_cmake; Gazebo Fortress system plugin that moves the robot model to the
                                    fake robot's pose (simulation only; builds empty without Gazebo, 2026-11-22)
  lite3_mission_nav_interfaces/     ament_cmake; section-internal types (section 4)
  lite3_mission_nav_common/         ament_python; contract QoS, typed parameters, node entry point
                                    (shared by the three Python packages; added in P0, decision P0-D1)
  transfer_interfaces/              ament_cmake; verbatim copy of DEEP Robotics' Lite3_ROS message types
                                    (MotionSimpleCMD, MotionComplexCMD; MIT) for /simple_cmd (P2-D11)
  firmware/
    esp32_tof/                      Arduino sketch for the ESP32 (not a ROS package; COLCON_IGNORE)
  tools/                            scripts run by hand, not a ROS package (colcon finds no package.xml)
    g3_compute.py                   P1 G3: live topic checks and compute budget on the NUC
    play_contract.py                replays perception's contract sample timeline (practice runs without perception);
                                    --follow-robot sends each step when the robot reaches its cell, --send sends single files
    sim_run.sh                      closed-loop simulation on the laptop; CONTRACT=1 adds the contract replay
                                    (use arena arena_contract, the samples' mock layout)
```

Rules:

- **Logic goes in `core/`, not in nodes.** `core/` imports nothing from `rclpy` or ROS message packages and is tested with plain `pytest`. Nodes convert messages to plain Python types, call `core/`, and convert back.
- **Prefer existing ROS 2 Humble packages** (`twist_mux`, `pointcloud_to_laserscan`, `slam_toolbox`, Nav2) configured by YAML over custom code.
- **Every number is a parameter** in `config/`. Defaults are starting values to tune.
- **Safety first in locomotion code:** every path that can fail ends in a zero-velocity command.

Shared-file follow-ups (to propose, not to edit): the `TODO(mission_nav): packages` line in `docs/SPEC.md` section 4 and the mission_nav conventions in `AGENTS.md` section 9.

---

## 4. Internal interfaces

These live in `lite3_mission_nav_interfaces` or use standard types, and may change without involving perception. Log changes in `docs/mission_nav/HISTORY_MISSION_NAV.md`. Field lists are drafts: TODO(mission_nav), finalised in the phase that first uses them.

| Topic / action / service | Type | From | To |
|---|---|---|---|
| `/mission_nav/scan` | `sensor_msgs/LaserScan` | height slice | SLAM, Nav2 costmaps |
| `/cmd_vel/nav` | `geometry_msgs/Twist` | Nav2 | twist_mux |
| `/cmd_vel/behaviour` | `geometry_msgs/Twist` | stairs and curtain behaviours | twist_mux |
| `/cmd_vel/teleop` | `geometry_msgs/Twist` | teleop, if through ROS (section 2.4) | twist_mux |
| `/cmd_vel/mux` | `geometry_msgs/Twist` | twist_mux | locomotion manager |
| `/mission_nav/pause` | `std_msgs/Bool` | mission control, operator | twist_mux lock |
| `/mission_nav/tof` | `sensor_msgs/Image`, 8 x 8, `32FC1`, metres, frame `tof_link` | tof_node | behaviours, locomotion manager |
| `/mission_nav/stairs/markers` | `visualization_msgs/MarkerArray` | stairs registry | RViz |
| `/mission_nav/keepout_mask`, `/mission_nav/costmap_filter_info` | `nav_msgs/OccupancyGrid`, `nav2_msgs/CostmapFilterInfo` | stairs registry | Nav2 keepout filter |
| `/mission_nav/cross_stairs` | `CrossStairs.action` | mission control (client) | stairs behaviour |
| `/mission_nav/push_curtain` | `PushCurtain.action` | mission control (client) | curtain behaviour |
| `/mission_nav/cross_terrain` | `CrossTerrain.action` | mission control (client) | curtain behaviour |
| `/mission_nav/clear_lidar` | `ClearLidar.action` | mission control (client) | curtain behaviour |
| `/mission_nav/lidar_covered` | `std_msgs/Bool` (latched) | curtain behaviour | mission control |
| `/mission_nav/terrain_cells` | `std_msgs/Int32MultiArray` (latched) | stairs registry | exploration |
| `/mission_nav/curtain_sides` | `std_msgs/Int32MultiArray` (latched), `[ai, aj, bi, bj, ...]` | stairs registry | exploration |
| `/mission_nav/set_gait` | `SetGait.srv` | mission control, behaviours | locomotion manager |
| `/mission_nav/next_goal` | `NextGoal.srv` | mission control (client) | exploration |
| `/mission_nav/start`, `/mission_nav/stop`, `/mission_nav/manual`, `/mission_nav/finish`, `/mission_nav/launch_align` | `std_srvs/Trigger` | operator | mission control |
| `/mission_nav/stairs_cells` | `std_msgs/Int32MultiArray` (latched) | stairs registry | exploration, locomotion manager |
| `/mission_nav/exploration/markers` | `visualization_msgs/MarkerArray` | exploration | RViz |
| `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | mission control (client) | Nav2 bt_navigator |

Draft types:

```
# CrossStairs.action
geometry_msgs/PoseStamped lineup_pose   # map
float32 crossing_heading                # rad, map
---
bool success
string error                            # empty on success; abort reason otherwise
bool engaged                            # the stairs gait had been requested: on failure the robot may be in the AI state or on the steps
---
string stage                            # lineup | climbing | platform | descending | exiting
```

```
# PushCurtain.action
geometry_msgs/PoseStamped start_pose    # map, facing the curtain
float32 push_distance_m
---
bool success
string error
---
float32 distance_pushed_m
```

```
# CrossTerrain.action (P5)
geometry_msgs/PoseStamped[] route       # map: line-up point, the terrain cell's centre if the way out is to the side, centre of the cell after
---
bool success
string error
bool engaged                            # the terrain gait had been requested
---
string stage                            # turn | switch | go | return
float32 progress_m
```

```
# ClearLidar.action (P5)
float32 arc_rad                         # 0: the node's default
float32 timeout_s                       # 0: the node's default
---
bool success
string error                            # "lidar still covered" on timeout
---
float32 front_share
```

```
# SetGait.srv
uint8 GAIT_NORMAL=0                     # normal walking gait; exits the AI state first if needed
uint8 GAIT_STAIRS=1                     # AI state + AI basic gait; only from the cell before to the cell after the stairs (2.7)
uint8 GAIT_TERRAIN=2                    # the terrain gait (2.9): RUG high step since 2026-11-25
uint8 gait
---
bool success
string error                            # e.g. "not_stopped" (C4)
```

```
# NextGoal.srv (P3)
uint8 OUTCOME_NONE=0
uint8 OUTCOME_REACHED=1
uint8 OUTCOME_FAILED=2
uint8 last_outcome
geometry_msgs/PoseStamped last_goal
---
uint8 KIND_NONE=0                       # exploration has ended: complete if unreached_cells is empty
uint8 KIND_CELL=1
uint8 KIND_FRONTIER=2
uint8 KIND_WAIT=3                       # map, arena frame or pose not ready; ask again
uint8 KIND_FINAL=4                      # everything else is done: go to the final cell and stop there
uint8 KIND_STAIRS=5                     # nothing else can be reached: line up at goal, cross the stairs in (cell_x, cell_y)
uint8 KIND_TERRAIN=6                    # nothing else can be reached: line up at goal, cross the terrain cell (cell_x, cell_y) along route
uint8 KIND_CURTAIN=7                    # nothing else can be reached: line up at goal, push through the curtain along route
uint8 kind
geometry_msgs/PoseStamped goal          # map
int32 cell_x
int32 cell_y
float32 heading                         # KIND_STAIRS: crossing direction, rad in map
geometry_msgs/PoseStamped[] route       # KIND_TERRAIN, KIND_CURTAIN: map points to walk in straight lines, from the line-up point
int32[] unreached_cells                 # KIND_NONE and KIND_FINAL: cells seen but not reached, flat [i0, j0, i1, j1, ...]
```

Using `sensor_msgs/Image` for the ToF keeps it a standard type viewable in RViz and `rqt_image_view`.

---

## 5. Node specifications

### 5.1 mission_control

- **Purpose:** the decision-maker of the section; runs the state machine (2.5).
- **Subscribes:** `/perception/hints`, `/perception/attention`, `/reports` (optional, for logging), `/map`, TF.
- **Publishes:** `/mission/state` (contract QoS), `/mission_nav/pause`, `/mission/start` (`std_msgs/Header`, reliable, transient local, keep last 1; `mission_start_topic`).
- **Services:** `/mission_nav/start`, `/mission_nav/stop`, `/mission_nav/manual`, `/mission_nav/finish`, `/mission_nav/launch_align` (all `std_srvs/Trigger`; 2.12, 2.6).
- **Clients:** Nav2 `NavigateToPose` action, `/mission_nav/cross_stairs`, `/mission_nav/push_curtain`, `/mission_nav/set_gait`.
- **Behaviour:** starts PAUSED with the lock set; on the start signal (TODO) releases the lock and explores. Handles attention requests per 2.10, stairs per 2.7, curtains per 2.8, terrain per 2.9. Internal sub-states (recovering, waiting for Nav2) are reported as the current contract state (D6).
- **Parameters:** `detour_max_s` (20), `detour_budget_fraction` (0.25), `expected_run_s` (360; booklet p. 4, about 6 min, tentative), `curtain_hint_max_age_s` (1.0), `hint_confirm_*` thresholds, topic names.
- **Facing an APPROACH target:** Nav2's goal checker ignores heading (`yaw_goal_tolerance` 6.3 rad, exploration goals), so after an APPROACH detour to a point is reached, mission control turns the robot on the spot with Nav2's Spin behaviour (`spin_action`, plugin added to `behavior_server`) to face the point, unless already within `face_tolerance_rad` (0.3). The turn counts as detour time; a Spin is always cancelled explicitly (a new navigation goal does not preempt it) (2026-11-22).
- **Limits on a running detour:** a detour ends when its measured time reaches `detour_max_s` or the remaining budget, not only on arrival, expiry or cancel (2026-11-22).
- **Mission start (2026-11-23, Luke, for perception):** at the first accepted call of the start service (`/mission_nav/start`, which the operator calls once the robot is in autonomous mode), mission control publishes one `std_msgs/Header` on `/mission/start`, its stamp the start time, latched so a late or restarted subscriber still receives it. A restart after a stop does not publish again: it is the same run. Perception uses it to know when to start reporting. Not yet in the shared contract (SPEC 7.1): proposed, needs both owners. Mission control cannot see the robot's auto mode itself (`0x21010C03` gives no report through `transfer`, UNVERIFIED), so the start call is the signal.
- **Service-call timeouts** (AGENTS.md 9): `next_goal_timeout_s` (5; a call with no reply is dropped and counts as "not ready", so a dead exploration node faults to PAUSED after `next_goal_wait_s`); `nav2_manage_timeout_s` (60; a Nav2 start-up with no reply counts as failed: reset, then retry).

### 5.2 exploration (O4: method open)

- **Purpose:** choose the next goal: frontiers, uncovered cell centres (optional turn `cell_turn_rad`), stairs as a door; never the final cell's opening.
- **Subscribes:** `/map`, stairs registry output.
- **Interface to mission control:** TODO(mission_nav), depends on O4.
- **Parameters:** `min_frontier_size_m`, `cell_turn_rad` (0; SPEC 7.3), `cell_reach_m` (0.25; SPEC 7.3), `goal_timeout_s`.
- **Known lab layout (2026-11-21):** with `allowed_cells_set`, goals and completion are limited to `allowed_cells`, and every map pixel outside them counts as a wall in the safe mask (goal points keep `robot_clearance_m` from excluded cells). Lab only; the competition arena is unknown in advance.

### 5.3 stairs_registry

- **Purpose:** store confirmed stairs; publish markers and the keepout mask.
- **Inputs (2026-11-23):** `/perception/hints`: a `KIND_STAIRS` hint with confidence at least `stairs_min_confidence` (0.5) adds its cell for the rest of the run. The crossing behaviour confirms with the ToF and the lidar before acting (2.7, P4-D9).
- **Publishes:** `/mission_nav/stairs/markers`, `/mission_nav/keepout_mask`, `/mission_nav/costmap_filter_info`, `/mission_nav/stairs_cells` (`std_msgs/Int32MultiArray`, latched, flat `[i0, j0, ...]`; read by exploration, mission control's sequence and the locomotion manager's cell rule).
- **Parameters:** `keepout_margin_m` (0.03; was 0.1 until 2026-11-24, lowered so the robot can turn at the cell centre before the stairs), `stairs_min_confidence`. The line-up distance is exploration's `stairs_lineup_distance_m` (0.51).
- **Lab keepout (2026-11-21):** with `lab_keepout_set`, the mask also marks `lab_keepout_cells` (e.g. the lab mock arena's stairs cell while stairs are not tested), grown by `keepout_margin_m`, once `map -> arena` exists. Without it the mask is empty until P4. Nav2 reads the mask through `costmap_filter_info_server` (`nav2_map_server`, managed by the Nav2 lifecycle manager) and a `KeepoutFilter` in both costmaps (`config/nav2.yaml`). The node publishes the mask; the filter info server publishes `/mission_nav/costmap_filter_info`.

### 5.4 height slice (`pointcloud_to_laserscan`, existing package)

- **Subscribes:** the Livox cloud (`/livox/points`, `sensor_msgs/PointCloud2`, frame `livox_frame`; verified, section 2.11).
- **Publishes:** `/mission_nav/scan`.
- **Parameters** (`config/slice.yaml`, starting values, P1-D4): `target_frame` `base_footprint` (gravity-aligned, z = 0 at floor level, from `odom_bridge`; slicing in `base_link` would tilt the band with the body), `min_height` 0.35 m (owner, 2026-11-24; was 0.20 m, before that 0.10 m: leg odometry z does not follow the body height, so in the 2026-11-24 runs the floor showed up at 0.20-0.25 m while the robot crouched or sat and 0.13-0.17 m while walking in the obstacle gait, and SLAM mapped a false wall 0.9 m ahead of the start in run 2; also over a 0.10 m platform with an 0.18 m obstacle; anything lower than 0.35 m is not seen by the lidar), `max_height` 0.50 m (owner, 2026-11-24; was 0.40 m: the robot starts on flat ground, not a raised tile, and 0.50 m stays under the 0.56 m wall top; the thin 0.35-0.40 m band kept few side returns: beams with a return on the sides 14-52 % with 0.35-0.40 m, 32-65 % with 0.35-0.45 m, 47-89 % with 0.35-0.50 m in the run 2 and 3 bags; standing on a raised tile the band reaches over the walls), `range_min` 0.45 m (drops the robot's own legs), `range_max` 12 m, `angle_increment` 0.5 degrees.
- `odom` z = 0 at floor level relies on leg odometry z being body height above the floor (about 0.32 m standing). Checked standing still on 2026-11-18 (P1 G3 floor bag, plane fit): the floor lies 0.019 m below `base_footprint` z = 0, well clear of the `min_height` (0.10 m then, 0.20 m now); replayed through the launch, the scan has no return nearer than 1.21 m (the nearest clutter), i.e. no floor points. While walking: UNVERIFIED.

### 5.5 SLAM and odometry

- **Odometry chain (candidate (a), P1):** `odom_bridge` (in `lite3_mission`) reads `/leg_odom2` and `/imu/data`, corrects the robot-clock stamps onto ROS time (offset = minimum of `receive_time - stamp` over `offset_window_s`, reset on a jump over `offset_reset_s`), and publishes TF `odom -> base_footprint` (x, y, yaw), TF `base_footprint -> base_link` (z from leg odometry, roll and pitch from the IMU sample nearest in robot-clock time, within `imu_max_age_s`; a leg odometry sample without such a match is skipped, and only after `imu_fallback_s` without any match is tilt 0 used, so a link stall never publishes a level tilt for a tilted body; `use_imu_tilt` switches the tilt off), and `/mission_nav/odom` (`nav_msgs/Odometry`, `odom` -> `base_footprint`, body-frame twist) for Nav2.
- **Position jumps removed (2026-11-23):** the robot changes its leg-odometry estimator when it enters or leaves the AI state, and the reported position jumps in one sample while the robot stands still: 0.36 m at enter AI and 0.47 m at exit AI, back to the pre-AI position, in the AI walk of 2026-11-21; 2.70 m to (0, 0) in `walk_cells__2026-11-20`. Heading does not jump. `odom_bridge` takes a step longer than `jump_speed_mps` (2.0) times the stamp interval plus `jump_margin_m` (0.05) as such a switch and adds it to an offset, so `odom -> base_footprint` and `/mission_nav/odom` carry on (`core/pose_jump.py`; `jump_filter_enabled`, true). Without it a stairs crossing would end with the pose thrown back by the distance walked in AI.
- **Position from scan matching (option, 2026-11-22; default off):** `odom_source: scan` makes `odom_bridge` take position from scan matching on `/mission_nav/scan` (`core/scan_odom.py`: point-to-point ICP against a keyframe scan, seeded with the leg-odometry yaw change; a new keyframe after `keyframe_dist_m` 0.10 m or `keyframe_yaw_rad` 0.2 rad; a match is accepted below `scan_max_residual_m` and `scan_max_step_m`, otherwise the leg translation is used). Heading stays leg odometry's (IMU-based, good in every gait). Between scans the published position is the leg position plus an offset reset at each scan. For the AI gait, whose leg odometry reports false translation (history 2026-11-22). Owner decision (2026-11-23): `scan` for runs walked in the AI gait (set in the run's mission override file, as in `arena_lab.yaml`); `leg` stays the default for normal-gait runs. CPU on the NUC is to be checked with `top` in the first robot session that uses it.
- **SLAM:** slam_toolbox `online_async` (`config/slam.yaml`), `base_frame` `base_footprint`, `scan_topic` `/mission_nav/scan`, resolution 0.05 m, laser range 0.45-12 m. Publishes `/map` and TF `map -> odom`.
- **Pause:** `/slam_toolbox/pause_new_measurements` during stairs crossings (section 2.7).
- Final choice between the section 9 candidates at the P1 gate (G4).

### 5.6 Nav2

- Nav2 Humble configured in `nav2.yaml` (P3-D5): NavFn planner (known free space only), Regulated Pure Pursuit at a steady 0.1 m/s (owner, 2026-11-20), behaviours backup and wait only (behaviour tree `navigate_to_pose.xml`, no spin), velocity smoother into `/cmd_vel/nav`; footprint 0.585 x 0.39 m (length x width: 0.285 m ahead of `base_footprint`, 0.30 m behind; owner, 2026-11-25: as long as navigation allows. The rear knees swing up to 0.15 m past the 0.57 m body, owner 2026-11-24, which is 0.72 m; that was set on 2026-11-24 and cannot turn in a 1.02 m cell. Nav2 turns the robot on the spot and checks the turn against the map, whose walls are 5 to 10 cm thicker than the real ones, so in simulation 0.585 m is the longest footprint with no refused turn, 0.60 m is refused in dead-end cells and 0.695 m nearly everywhere. The legs' reach beyond the footprint is covered only by that map thickness; the simulated robot counts the steps with a wall inside the legs' reach, `/sim/leg_contacts`); corner radius 0.358 m; local costmap includes the static map because the lidar never sees low walls behind the robot. Keepout filter on the global costmap: P4.
- **Changed 2026-11-25 (owner, after the robot session):** footprint back to 0.57 x 0.39 m (0.285 m ahead of and behind `base_footprint`), since Nav2 refused every move in the cell before the stairs on the robot with 0.585 m; speed 0.3 m/s instead of 0.1 m/s (`desired_linear_vel` and the velocity smoother limit; plan P5-D11). Both UNVERIFIED in the closed-loop simulations and on the robot; the figures in the line above describe the settings before this change.
- Lifecycle manager `autostart: false`: mission control starts Nav2 once the arena frame exists (Nav2 Humble aborts on shutdown while it waits for TF).

### 5.7 twist_mux (existing package)

- Config: `lite3_locomotion/config/twist_mux.yaml`; launched from `mission_nav.launch.py` (twist_mux 4.3.0).
- Inputs: `/cmd_vel/teleop` (priority 100, if used), `/cmd_vel/behaviour` (50), `/cmd_vel/launch` (20; launch_seq's yaw, gated by the locomotion manager, 2026-11-26), `/cmd_vel/nav` (10); timeout 0.5 s each (starting values; SPEC 7.3 for the launch input). The highest-priority source that has sent within its timeout wins.
- Lock: `/mission_nav/pause`, priority 255 (above all inputs), timeout 3.0 s (engages when its publisher goes silent).
- Output: `cmd_vel_out` remapped to `/cmd_vel/mux` (`lite3_mission/config/remappings.yaml`).

### IMU guard (all nodes that read `/imu/data`; owner 2026-11-25)

The Lite 3's IMU is known to output nonsense now and then. `lite3_mission_nav_common/imu_guard.py` (`ImuGuard`) runs in the locomotion manager (heading for stuck turns), the curtain/terrain behaviour (pitch), the stairs behaviour (roll, pitch, yaw) and odom_bridge (tilt). A sample is dropped when its quaternion is not finite or its norm is off 1 by more than `imu_norm_tol` (0.05), or when it lies further from the last accepted orientation than `imu_max_rate_rps` (6.0) allows for the time between their stamps (the IMU's own stamps: samples arrive in bursts, so receive times would make small changes look fast). `imu_confirm_samples` (3) dropped samples in a row that agree with each other are accepted, so a real fast change is not locked out; after a gap of `imu_max_gap_s` (0.5) the next valid sample is taken as is. Pitch aborts need the limit exceeded without a break for a hold time: `terrain_pitch_hold_s` and `abort_pitch_hold_s` (stairs), both 0.2 s; the stairs exit check (level again) uses each sample. Replayed on the real IMU data of run1 and run2 (25 Nov, 5696 samples): none dropped, every norm 1.0000, run1's real 32.5 deg climb accepted.

### 5.8 locomotion_manager

- **Purpose:** the only node commanding the Lite 3 (C1).
- **Subscribes:** `/cmd_vel/mux`, `/mission_nav/tof`, `/imu/data` (heading, for stuck turns), `/mission_nav/odom` (measured speed for C4; step distance), `/mission/state`, `/mission_nav/scan` (escape steps, with `unstick_enabled`).
- **Publishes (only when `robot_output_enabled`, launch argument `robot_output`, default false; P2-D1):** `/cmd_vel` (`geometry_msgs/Twist`, continuous at `output_rate_hz` 20, zero when stale; P2-D2) and `/simple_cmd` (`transfer_interfaces/MotionSimpleCMD`, allow-listed codes only; C6). With output off these publishers do not exist.
- **Serves:** `/mission_nav/set_gait`.
- **Behaviour (`core/limits.py`, `core/gait.py`):** clamps `linear.x` to `max_linear_mps` (0.3), `linear.y` to `max_lateral_mps` (0.15), `angular.z` to `max_angular_rps` (0.5), and the planar speed to `terrain_max_speed_mps` (0.15) in ON_TERRAIN, keeping direction; non-finite commands become zero; sends zero if no command for `watchdog_timeout_s` (0.3); with `tof_stop_enabled` (false until P4) stops on a ToF range under `tof_stop_distance_m` in `tof_rows` or on ToF data older than `tof_max_age_s`. `set_gait` (P2-D7): `output_disabled` with output off; `not_stopped` unless the command is zero (within `cmd_zero_tolerance`) and the measured planar speed has stayed under `stopped_speed_mps` (0.03) for `stopped_hold_s` (0.5) (C4); then `GAIT_NORMAL` sends `normal_gait_code` (REG low speed `0x21010300`), `GAIT_TERRAIN` sends `terrain_gait_code` (RUG high step `0x21010407` since 2026-11-25, plan P5-D2; was general obstacle `0x21010401`), `GAIT_STAIRS` answers `not_supported` until P4. `send_moving_mode` and `heartbeat_enabled` (both false until the lifted test, P2-D12) add moving mode before a gait code and a 2 Hz heartbeat. Since the lifted test the heartbeat is known to be needed (the robot obeys `/cmd_vel` only while it runs, and stops about 1.7 s after it stops). Owner decision (2026-11-23): the default in `locomotion.yaml` stays false, so the P2 gate tests are unchanged, and `mission_nav.launch.py` sets `heartbeat_enabled` from `robot_output`, after any override file, so robot output cannot run without the heartbeat. The node warns if it is started with output on and the heartbeat off. The simulated robot obeys velocity only with the heartbeat (`FAKE_ROBOT_HEARTBEAT=1`, set by the simulation tests). Every code passes the `allowed_codes` list and a fixed deny-list in `core/gait.py` (stunts, AI jump/stand/extreme-speed, AI actions, stand/sit, reset, save data, voice); `code_not_allowed` otherwise.
- **Stuck turns (`core/unstick.py`, owner 2026-11-25):** while Nav2 drives (EXPLORING, APPROACHING, FINISHING), the output and the IMU heading are watched. A turn on the spot is a command with `|angular.z|` over `unstick_turn_min_rps` (0.05) and no translation (`|linear|` at most `unstick_translate_max_mps`, 0.02). Triggers: a **blocked turn**, at least `unstick_blocked_min_turn_rad` (0.5) of turn commanded on the spot within `unstick_blocked_window_s` (3) with less than `unstick_blocked_max_ratio` (0.3) of it achieved in the commanded direction; or **repeated turns**, `unstick_repeat_turns` (3) separate turns on the spot (a pause of `unstick_turn_gap_s`, 0.5, ends one) within `unstick_repeat_window_s` (20) with no translation commanded since the first. Third trigger, **no progress**: in those states, neither moved `unstick_stall_move_m` (0.1) nor turned `unstick_stall_turn_rad` (0.3) for `unstick_stall_s` (20), longer than the mission's own waits (curtain 5 s, final face 5 s; exploration "not ready" pauses after 30 s); added after the simulation of 25 Nov, where Nav2 stood refusing ("collision ahead", "controller patience exceeded") without commanding any turn. On a trigger the output is replaced by a straight **escape step** of `unstick_escape_distance_m` (0.2) at `unstick_escape_speed_mps` (0.1), forward if the scan leaves room for the whole step, otherwise to the side with more room, otherwise in the direction with the most room if at least `unstick_escape_min_m` (0.08); room is the free travel of the body rectangle (`unstick_body_length_m` 0.57 x `unstick_body_width_m` 0.39, as Nav2's footprint) plus `unstick_margin_m` (0.05) among the scan points in the footprint frame. The step ends on distance (odometry), `unstick_escape_timeout_s` (4), free travel under `unstick_stop_clearance_m` (0.02), a scan older than `scan_max_age_s` (0.5), or leaving the navigation states; it sends zero on the tick it ends, then the normal command stream resumes. No new trigger for `unstick_cooldown_s` (8) after a step or after a trigger with no room. The step passes the same ToF check and limits as every command. Why: run2 of 25 Nov, boxed in beside a wall, the robot turned 130 deg on the spot (its rear swept into the wall), then made 30 s of short turns, each stopped by Nav2's collision check. Sideways steps in REG low speed are UNVERIFIED on the robot.
- **Robot interface:** per DEEP Robotics' `Lite3_ROS` README (branch `ros2-foxy`, read 2026-11-15), the `transfer` package bridges ROS 2 and the motion host over UDP. It subscribes to `/cmd_vel` (`geometry_msgs/Twist`: `linear.x` forward m/s, `linear.y` left m/s, `angular.z` rad/s; other fields ignored) and publishes `/leg_odom`, `/leg_odom2`, `/imu/data`, `/joint_states` (matching the bag, section 2.11). Velocity commands take effect only after the robot is switched to auto mode in the vendor App; switching back to manual mode stops autonomous motion. The `jetson2app` node publishes App button and joystick status as ROS topics (names not documented; candidate source for MANUAL detection, section 2.4). It also defines `MotionSimpleCMD`/`MotionComplexCMD` (`/simple_cmd`, `/complex_cmd`).
- **Command path (read in the `transfer` source, `src/transfer/src/Jetson2Motion.cpp`, branch `ros2-foxy`, 2026-11-17):** `/simple_cmd` (`transfer_interfaces/MotionSimpleCMD`: `int32 cmd_code`, `int32 size`, `int32 type`) is forwarded unchanged over UDP to the motion host, port 43893. `/cmd_vel` becomes the complex velocity commands `0x140` (forward m/s), `0x145` (lateral m/s) and `0x141` (turn rad/s). The bridge sends no heartbeat.
- **Command codes (motion host manual, section 1.2; see 2.7 for its provenance):** heartbeat `0x21040001` at 2 Hz or more for UDP clients (whether simple commands through `transfer` need it: UNVERIFIED); soft emergency stop `0x21020C0E` per the manual and the organisers, but DEEP Robotics' newer `sdk_deploy` repository sends `0x21010C0E` for its emergency stop (firmware-dependent; UNVERIFIED which our robot obeys, lifted test); autonomous mode `0x21010C03`, manual mode `0x21010C02`; moving mode `0x21010D06`; normal gaits (outside AI only) `0x21010300` low speed, `0x21010307` medium, `0x21010303` high, `0x21010401` general obstacle, `0x21010402` grip obstacle, `0x21010407` high step; AI codes in 2.7. Velocity command limits: forward -1.0 to 1.0 m/s, lateral -0.5 to 0.5 m/s, turn -1.5 to 1.5 rad/s; velocity commands only in autonomous mode.
- **Allow-list (C6):** the locomotion manager publishes on `/simple_cmd` only the gait, mode, AI enter/exit, AI basic gait and stop codes above. Never: stand/sit and reset to zero while running, the action commands of manual section 1.2.6 (twist body `0x21010204`, roll over `0x21010205`, moonwalk `0x2101030C`, backflip `0x21010502`, greet `0x21010507`, jump forward `0x2101050B`, twist jump `0x2101020D`; stunts, including jumps and flips), AI jump/stand/extreme-speed gaits, AI actions `0x2101030E`, save-data `0x21010C01` (zeroes motor torque).
- Still UNVERIFIED on our robot: that `transfer` is what runs, the App status topic names, whether the codes above act as documented (lifted test, section 8), and how AI-state status is reported.
- **Safety:** agents never run this node against the real robot; motion tests are HUMAN tests run by the owner (`AGENTS.md` section 5).

### 5.9 stairs_behaviour

- **Serves:** `/mission_nav/cross_stairs`. **Publishes:** `/cmd_vel/behaviour`. **Uses:** ToF, IMU, `set_gait`, SLAM pause service.
- **Behaviour:** section 2.7, steps 2-6, as the ROS-free state machine `core/stairs_crossing.py` (line up, confirm a rise, stairs gait and SLAM pause, climb holding heading, exit on level floor and small pitch, normal gait and SLAM resume; any abort stops and keeps the AI state, P4-D5), stepped by a 10 Hz timer (P4, 2026-11-22). ToF geometry in `core/tof_geometry.py` (zones evenly over 60 x 60 deg, mount and radial distance as parameters, UNVERIFIED). With the planned mount the riser hides the tread, so the ToF sees a rise but cannot tell a step from a wall at the same distance; the lidar slice (a wall shows, a 0.15 m step does not) is the confirmation from 0.50 m, and the ToF alone nearer (P4-D9, P4-D10, 2026-11-23): with `lidar_confirm_enabled` (true), slice returns straight ahead (`scan_corridor_half_width_m` 0.15) nearer than the ToF rise plus `min_tread_m` (0.12) are a wall and abort the crossing before any gait request; none there for `confirm_ticks` (3) ticks confirm the step; no scan, or a rise nearer than `scan_min_range_m` (0.45) plus `scan_margin_m` (0.05), does not confirm. It depends on the slice band staying above the first step (`slice.yaml` `min_height` 0.20 against 0.15 m); the tread depth is UNVERIFIED.
- **Gait (locomotion manager, P4):** `stairs_gait_enabled` (false by default) lets `GAIT_STAIRS` send enter AI, then the AI basic gait, only with the robot in a stairs cell or a 4-neighbour (`stairs_cells`, TF `arena -> base_footprint`; P4-D6); a normal gait from the AI state sends exit AI first, and the moving-mode code after exit AI.
- **Parameters:** `climb_speed_mps` (0.1), `max_heading_error_rad`, `crossing_timeout_s` (30), `exit_level_frames` (5), `exit_max_pitch_rad`, `abort_max_pitch_rad`, ToF column indices for line-up, line-up and confirm limits, ToF mount; all in `locomotion.yaml`.

### 5.10 curtain_behaviour

- **Serves (as built 2026-11-25):** `/mission_nav/push_curtain`, `/mission_nav/cross_terrain`, `/mission_nav/clear_lidar`, one at a time ("busy" otherwise). **Publishes:** `/cmd_vel/behaviour`, `/mission_nav/lidar_covered`. **Uses:** TF `map -> base_footprint`, `/imu/data` (pitch), `/mission_nav/scan`, `set_gait`, the SLAM pause service.
- **Behaviour:** sections 2.8 and 2.9. One node for the three, so that the NUC runs no further Python process (each costs 25 to 45 % of a core there, history 2026-11-24). The ROS-free machines are `core/straight_crossing.py` and `core/lidar_cover.py`, stepped by a 10 Hz timer; every finish path ends with a zero velocity.
- **Parameters:** `push_speed_mps` (0.15), `clear_distance_m` (0.5; used only if a goal gives no distance), `push_timeout_s` (30), `push_stall_s`, `push_backoff_m`; `terrain_speed_mps` (0.10), `terrain_timeout_s`, `terrain_stall_s`, `terrain_max_pitch_rad`, `terrain_pitch_hold_s`; the leg-following and gait-timing values; `cover_share`, `clear_share`, `cover_hold_s`, `shake_arc_rad`, `shake_turn_rps`, `shake_timeout_s`; all in `locomotion.yaml`, all starting values.

### 5.11 tof_node

- **Purpose:** read the ESP32 serial stream and publish 8 x 8 distances.
- **Publishes:** `/mission_nav/tof` at the sensor rate.
- **Behaviour:** parse frames (`core/serial_protocol.py`), drop corrupt frames, reconnect on serial loss, mark invalid zones as NaN.
- **Parameters:** `port`, `baud`, `frame_id` (`tof_link`), `reconnect_period_s` (1).
- **Firmware:** `firmware/esp32_tof/` reads the VL53L7CX over I2C (STM32duino VL53L7CX library) and writes binary frames to USB serial (P4-D2, 2026-11-22): `'T' 'F'`, version 1, sequence `uint16`, zone count `n`, `n` distances `uint16` mm (0 = no target), `n` target-status bytes, CRC-16/CCITT-FALSE over version to the last status byte; little-endian, 115200 baud. Compiled for the ESP32 (not yet flashed). Host parser `lite3_tof/core/serial_protocol.py`.
- **Node (P4, 2026-11-22):** `serial_enabled` (false until the sensor is mounted); non-blocking reads in a timer; zones valid when the status is in `valid_status` (5, 9; UNVERIFIED) and the range in `[min_range_m, max_range_m]`, otherwise NaN; reconnects every `reconnect_period_s`.
- **Sensor (ST and Pololu product pages):** ST VL53L7CX, 4 x 4 or 8 x 8 zones, 60 x 60 degree field of view (90 degrees diagonal), range up to 3.5 m, up to 60 Hz, I2C (address 0x52). Processing cost is negligible (64 values per frame).
- **Mount:** front of the robot, angled about 30-45 degrees forward of straight down (tunable) for look-ahead. Exact mount TODO(mission_nav), measured in P4 for the URDF.
- **Uses:** stair line-up and confirmation, stair exit detection, drop-off and low-obstacle detection, curtain check.
- **Existing package to evaluate first:** `tof_imager_ros` supports VL53L5CX/VL53L7CX; its hardware assumptions are UNVERIFIED. Use it if it fits the ESP32 serial setup; otherwise the custom node above.
- **Frame:** `tof_link` (name to be confirmed), added to the shared URDF in `lite3_bringup` with the mount supplied by mission_nav (SPEC 6, proposal 5). No URDF/xacro exists in `lite3_bringup` yet; adding it is a shared-file change.

---

## 6. Configuration

| File | Contents |
|---|---|
| `lite3_mission/config/mission_nav.yaml` | mission control, exploration, stairs registry parameters |
| `lite3_mission/config/slice.yaml` | `pointcloud_to_laserscan` parameters |
| `lite3_mission/config/remappings.yaml` | topic remaps for `pointcloud_to_laserscan` (`cloud_in`, `scan`) |
| `lite3_mission/config/slam.yaml` | SLAM parameters (section 9 choice) |
| `lite3_mission/config/nav2.yaml` | Nav2 parameters, including the keepout filter |
| `lite3_locomotion/config/locomotion.yaml` | locomotion manager, stairs and curtain behaviour parameters |
| `lite3_locomotion/config/twist_mux.yaml` | velocity sources, priorities, timeouts, lock |
| `lite3_tof/config/tof.yaml` | serial port, baud, frame id |
| `lite3_bringup/config/arena.yaml` | Shared; `cell_pitch_m` (`docs/SPEC.md` 6.2); read by file path, not as ROS parameters. Mission_nav reads no task data |

---

## 7. Phases and gates

Test types follow `AGENTS.md` section 4: **AUTO** runs in a terminal with a pass/fail result; **HUMAN** needs the owner, the robot or a visual judgement. Numeric criteria marked "(target)" are starting values the owner may revise after measurement. Bag-replay AUTO tests skip with a clear message if the bag is missing; a skipped test does not pass a gate. Every test that moves the real robot is HUMAN.

**Owner override (2026-11-14):** the ToF hardware and firmware part of P4 may start in parallel with P1-P3. All other phases start only after the previous gate passes and the phase is merged.

### Bags (store outside git)

| Bag | Contents |
|---|---|
| `lab_walk` | Lidar, IMU, leg odometry, TF while walking the robot through a lab mock arena. Currently `lite3_20261111_113315` (section 2.11); tests read its path from `LITE3_LAB_WALK_BAG` |
| `stairs_walk` | Same, plus ToF, while approaching and crossing the stairs |

### P0. Skeleton (14-15 Nov; overdue)

All packages build; stub mission control publishes `/mission/state` and subscribes to hints and attention requests; launch files and config files exist. Plan: `plans/PLAN_P0_MISSION_NAV.md` (adds `lite3_mission_nav_common` as a fifth package, and the last two tests below).

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `colcon build --packages-up-to lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common` | Exit code 0, no warnings from our packages |
| AUTO | `colcon test` for the five packages | All tests pass (lint included) |
| AUTO | `launch_testing`: start `mission_nav.launch.py` | All stub nodes alive after 10 s |
| AUTO | `ros2 topic info -v` on `/mission/state`, `/perception/hints`, `/perception/attention` | Publisher / subscribers present with QoS per `docs/SPEC.md` 7.1 |
| AUTO | `ros2 interface show` for each internal type | Fields match section 4 |
| AUTO | Late subscriber on `/mission/state` | Receives `STATE_PAUSED` |
| AUTO | No velocity output from stubs | No message on `/cmd_vel/behaviour`, `/cmd_vel/nav`, `/cmd_vel/mux` in 10 s |

### P1. SLAM and height slice (16-17 Nov)

Height slice, SLAM and odometry choice (section 9), compute budget. Plan: `plans/PLAN_P1_MISSION_NAV.md` (adds the `odom_bridge` node and the last five tests below).

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | Bag replay of `lab_walk` | `/map` published; `map` -> `odom` -> `base_link` TF available for > 95% of the replay (target) |
| HUMAN | Map from `lab_walk` viewed in RViz | Walls continuous, no doubled walls; owner judges usable |
| HUMAN | On the NUC with perception running | Mission_nav CPU and RAM recorded; total RAM under 6 GB with margin (target: mission_nav < 1.5 GB) |
| HUMAN | Odometry choice | Candidate chosen and logged in history with measurements |
| AUTO | `colcon build` and `colcon test` for the five packages, incl. the P0 tests | Exit 0, no warnings, all tests pass, 0 skipped |
| AUTO | pytest `test_clock_sync.py`, `test_frames.py` | All pass |
| AUTO | `test_odom_bridge.py` | TF `odom -> base_link` at current ROS time; `base_footprint` z = 0; `/mission_nav/odom` restamped with frame ids |
| AUTO | `ros2 service type /slam_toolbox/pause_new_measurements` with the launch running | `slam_toolbox/srv/Pause` |
| AUTO | `test_p1_pause.py`: pause toggle during `lab_walk` replay | While paused: no scans processed (no `/pose` arriving from 5 s after the pause call to 0.5 s before the resume call, and no processed scan taken from 0.5 s after the pause call to 0.5 s before the resume call), map unchanged, TF `map -> base_link` > 95 %; after the second call: scans processed and the map changes |

### P2. Locomotion manager, twist_mux and safety (17-18 Nov)

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for clamping, watchdog and C4 gait rule in `core/` | All pass |
| AUTO | `launch_testing` with fake velocity sources | Priority order respected; lock blocks all sources; zero command within `watchdog_timeout_s` of input loss |
| HUMAN | Robot lifted (legs off the ground) | Commands reach the robot; pause lock stops it; watchdog stops it when the source is killed; vendor remote takes over (records how, for O1) |
| HUMAN | Robot on the floor, owner present | Slow forward, turn, stop on lock; record latency |
| AUTO (added in P2 plan) | `colcon build` and `colcon test`, all six packages incl. P0 and P1 tests | Exit 0, no warnings, all pass, 0 skipped |
| AUTO (added in P2 plan) | `test_p2_mux.py`: lock timeout | Output zero within lock timeout + watchdog after the lock publisher stops |
| AUTO (added in P2 plan) | `test_p2_output_off.py` | No `/cmd_vel` or `/simple_cmd` publisher and no message on either with defaults; `set_gait` answers `output_disabled` |
| AUTO (added in P2 plan) | `test_p2_mux.py`: C4 and gait output | `not_stopped` while moving; once stopped, `GAIT_NORMAL` and `GAIT_TERRAIN` each publish exactly their configured code; `GAIT_STAIRS` answers `not_supported` and publishes nothing |
| AUTO (added in P2 plan) | `test_gait.py`: C6 allow-list | No deny-listed code is ever allowed, even if put in `allowed_codes`; AI codes refused in P2; unknown codes refused |

### P3. Nav2, exploration and cell coverage (18-20 Nov)

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for frontiers, cell indexing (SPEC 6.2), cell coverage and attention rules on synthetic maps | All pass |
| AUTO | `pytest` for the `map -> arena` transform from a start pose (SPEC 6.1) | Yaw-only transform; a point at the start pose maps to `arena` (0, 0, 0) |
| AUTO | `launch_testing` with scripted hints and attention requests | Accept/decline per SPEC 7.3; state changes published |
| HUMAN | Lab mock arena, at least two runs | Explores to completion without manual help; visits every enterable cell of the mock arena, within about 0.25 m of each free centre and at the free point nearest each blocked centre, without needing any grid position outside the layout (SPEC 7.3); does not leave through an opening in the outer wall; zero major collisions |
| AUTO (added in P3 plan) | Closed-loop simulation (`test_p3_sim_explore_a.py`): first goal | Nav2 active; the first goal after the start cell reached within 60 s; `/cmd_vel/nav` within the locomotion limits; no collision |
| AUTO (added in P3 plan) | Closed-loop simulation, two synthetic arenas (`test_p3_sim_explore_a.py`, `_c.py`) | Exploration ends within 360 s; every enterable cell passed; the fake robot never enters a position outside the layout; no collision; detected final cell correct |
| AUTO (added in P3 plan) | `colcon build` and `colcon test`, all six packages incl. P0-P2 tests | Exit 0, no warnings, all pass, 0 skipped |
| AUTO (added in P3 plan) | `/tf_static` in the simulation | `map -> arena` present, yaw only, published once |

### P4. ToF and stairs (ToF part from 15 Nov; stairs 19-22 Nov)

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for line-up, step-or-wall, exit and abort checks without the ToF (`test_stairs_crossing_notof.py`, `test_stairs_lidar_geometry.py`); `test_p4_stairs_behaviour.py` against stand-ins | All pass |
| dropped 2026-11-25 (no ToF, 2.13) | ~~tof_node against a fake serial port (pty)~~ | |
| dropped 2026-11-25 (no ToF, 2.13) | ~~ToF on the robot, objects at known distances~~ | |
| dropped 2026-11-25 (no ToF, 2.13) | ~~ToF versus Orbbec depth, on and off~~ | |
| AUTO (added 2026-11-17) | `pytest` for the AI-state codes and the cell rule in `core/` (the base allow-list test is P2 `test_gait.py`) | AI enter/exit and AI basic gait are allowed only via `GAIT_STAIRS`/`GAIT_NORMAL`; codes outside the allow-list are never published; `GAIT_STAIRS` is refused outside the cell before, the stairs cell and the cell after; `GAIT_NORMAL` from the AI state sends exit AI before any normal gait code |
| HUMAN | Stair gait selection, robot lifted then on a single step | Gait switch works from a stop; enter AI, AI basic gait and exit AI work by command (never from the controller); `/cmd_vel` at low speed is obeyed in the AI state; records the codes and the state report |
| HUMAN | Full stairs crossing, at least three attempts, spotter present | Three consecutive successful crossings; aborts stop safely; logs show the AI state entered no earlier than the cell before the stairs and exited by the cell after, in every attempt |

### P5. Curtains and terrain (22-23 Nov)

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for curtain trigger rules and terrain speed limit | All pass |
| HUMAN | Curtain mock-up | Pushes through in at least 3 of 3 attempts without leaving the line |
| HUMAN | Terrain mock-up | Crosses at reduced speed without falling, 3 of 3 attempts |
| dropped 2026-11-25 (pipe off the course) | ~~`test_pipe_geometry.py`~~ | ~~Slice, ToF and depth camera see the pipe cell as the plan's table says~~ |
| AUTO (added in P5 plan) | `test_p5_behaviours.py`: `curtain_behaviour` against stand-ins | Terrain straight and with a turn, curtain, a wall taken for a curtain, covered lidar cleared and not cleared |
| dropped 2026-11-25 (pipe off the course) | ~~`test_p5_sim_pipe.py`~~ | ~~Pipe cell crossed in the high-step gait, 0 pipe faults, 0 collisions, run ends in the final cell~~ |
| AUTO (added in P5 plan) | `test_p5_sim_curtain.py` | Curtain passed once; covered lidar detected and cleared; no wall mapped while covered; run completes |
| dropped 2026-11-25 (pipe off the course) | ~~Pipe obstacle, spotter present~~ | ~~Steps over the pipe 3 of 3, no foot on the pipe~~ |
| HUMAN (added in P5 plan) | Sheet over the lidar during a run | Stops, turns, carries on once the sheet is off; map unchanged |

### P6. Attention requests and finishing (21-23 Nov; with perception P6 integration)

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | Mission_nav plus perception launched together on bags | Contract topics connected (`ros2 topic info -v`); state changes received by perception |
| HUMAN | Lab run on the real robot with perception | Requests accepted or declined per SPEC 7.3; detours within budget; robot finds and stops in the final cell without passing through its opening (SPEC 7.3) |

### P7. Arena tuning (23-26 Nov)

| Type | Gate test | Pass when |
|---|---|---|
| HUMAN | Mock missions in the practice arena, at least three runs | Completes autonomously in the last two runs; zero major collisions; bags recorded |
| HUMAN | Parameters updated | Final values committed and logged in `HISTORY_MISSION_NAV.md` |

---

## 8. Hardware checks outstanding

- Motion command interface: DEEP Robotics Lite 3 ROS bridge over UDP (architecture deck): topics, message types, rate.
- AI mode (organiser rule, section 2.7): unlock on our robot (organisers, pending); enter/exit AI and AI basic gait codes act as documented; `/cmd_vel` obeyed in AI at low speed; how AI state shows in ROS. Normal gait-switch codes (5.8) act as documented. Soft emergency stop: `0x21020C0E` or `0x21010C0E`.
- Vendor remote: how it takes over from ROS commands and whether the takeover is visible to software (O1).
- Existing robot TF tree (`ros2 run tf2_tools view_frames`), required by `docs/SPEC.md` section 6. Static part known from the bag (section 2.11); check on the live robot that nothing publishes `odom -> base_link`.
- ~~Message types and frames of `/leg_odom`, `/leg_odom2`, `/imu/data`, `/livox/points`~~: verified from the bag (section 2.11). Still to check live: the robot clock offset, and the real IMU rates.
- Lidar model (Mid-360 per the deck). Mounting from the bag: 0.125 m above `base_link`, pitched down about 15 degrees (section 2.11).
- Stairs: step height, step depth, platform depth, width, side rails; robot body length versus platform depth.
- Curtains: material, stiffness, whether the lidar sees them.
- Uneven-terrain cells: type and geometry.
- NUC: usable I2C (assumed none), free USB port for the ESP32.
- ToF versus Orbbec depth interference (compare the depth image with the ToF on and off).
- ToF and bracket do not block the front camera's view.
- ~~slam_toolbox pause service name on Humble~~: verified on the dev machine (section 2.7). Still to check: same slam_toolbox version on the NUC (P1 G3).

### Waiting on others

| Item | Waiting on |
|---|---|
| Organisers' "reached this last cell" message: form and delivery (SPEC 10) | Anton (coordinators) |
| Whether submissions close on arrival in the final cell; if so, the `/perception/ready_to_finish` mechanism (SPEC 10) | Anton (coordinators), then both owners |
| Drone launch owner and trigger | Both owners |
| Attempt length, restarts, allowed intervention (booklet p. 9, TBC) | Organisers |

---

## 9. Rejected, deferred or undecided designs

Do not reintroduce rejected designs without a reason recorded in `docs/mission_nav/HISTORY_MISSION_NAV.md`.

| Design | Status | Reason |
|---|---|---|
| Global 2.5D / elevation map | Rejected | Too heavy for the shared 6 GB VM; stairs handled locally (D3) |
| Stairs and curtain behaviours as Nav2 behaviour-tree plugins | Rejected | C++ BehaviorTree.CPP plugins; conflicts with the Python rule; harder to build |
| Perception sending room boundaries | Rejected | Cells come from the arena grid (D5); no new message needed |
| Splitting the map into rooms along the wall grid (original D5) | Superseded 2026-11-17 | One scene per cell (booklet v5.1 contract); cells come from the `arena` frame and `cell_pitch_m` |
| Removing the curtain from the costmap | Rejected (perception spec) | A false detection would erase a real wall |
| micro-ROS on the ESP32 | Deferred | More setup than plain serial |
| SLAM and odometry | Undecided, chosen at the P1 gate | Candidates: (a) slam_toolbox on the 2D slice with leg odometry; (b) `fast_lio` for `odom` plus slam_toolbox for `map`; (c) `fast_lio` alone with a 2D projection. Criteria: CPU and RAM with perception running; odometry quality while SLAM is paused on the stairs; robustness when the robot pitches |
| Exploration method | Undecided (O4) | Section 2.6 |

---

## 10. References

- Livox Mid-360 specs: https://www.livoxtech.com/mid-360s/specs
- twist_mux (Humble): https://index.ros.org/p/twist_mux/
- pointcloud_to_laserscan (Humble): https://index.ros.org/p/pointcloud_to_laserscan/
- Nav2 keepout filter parameters: https://docs.nav2.org/configuration/packages/costmap-plugins/keepout_filter.html
- Nav2 BT plugin tutorial (why BT plugins were rejected): https://docs.nav2.org/plugin_tutorials/docs/writing_new_bt_plugin.html
- slam_toolbox: https://github.com/SteveMacenski/slam_toolbox
- VL53L7CX product page: https://www.st.com/en/product/vl53l7cx.html
- VL53L7CX carrier and datasheet (Pololu): https://www.pololu.com/product/3418
- stm32duino VL53L7CX library: https://github.com/stm32duino/VL53L7CX
- Adafruit VL53L7CX library: https://github.com/adafruit/Adafruit_VL53L7
- tof_imager_ros: https://github.com/adityakamath/tof_imager_ros
