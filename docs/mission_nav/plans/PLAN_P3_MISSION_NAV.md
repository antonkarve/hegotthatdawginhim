# Plan P3: Nav2, exploration and cell coverage

Branch: `mission_nav/p3-exploration`, stacked on `mission_nav/p2-locomotion` `c78322f` (P2 not yet merged; G3 and G4 pending). Rebased onto `main` once P2 merges.

Status: approved by Luke on 2026-11-20 (P3-D1 to P3-D9; open choices: opening detection, RPP, simulation kept; footprint 0.61 x 0.39 m assumed until measured). Owner override (2026-11-19, AGENTS.md 4.3.5): P3 AUTO work may start before the P2 gate passes and P2 merges. No P3 HUMAN test runs before P2 is merged.

## Goal and scope

From `SPEC_MISSION_NAV.md` section 7, P3:

> Nav2, exploration and cell coverage.

Also spec 2.5 (state machine), 2.6 (arena frame, cells, coverage, final cell), 2.10 (attention requests), 5.1 (mission_control), 5.2 (exploration), 5.6 (Nav2), and `docs/SPEC.md` 6.1 (`map -> arena`), 6.2 (cells), 7.3 (cell coverage, request priority, lifetime, detour budget, curtain and stairs hints, hint identity, final cell).

In scope:

- The static `map -> arena` transform at start-up.
- Cell bookkeeping: which grid positions are cells, the goal point in each, which have been passed.
- Frontier detection and the choice of the next goal.
- Nav2 (planner, controller, costmaps, behaviour server, velocity smoother) into `/cmd_vel/nav`.
- Mission control: start signal, EXPLORING, APPROACHING, PAUSED, the Nav2 goal loop, accepting or declining attention requests.
- Storing hints by `hint_id` and judging them (curtain freshness, stairs candidates). Acting on them is P4 and P5.
- Keeping the robot inside the arena: never a goal beyond an opening in the outer wall.
- A closed-loop software simulation for AUTO tests (P3-D8).

Out of scope:

- Stairs crossing and the keepout zone (P4).
- Curtain push and terrain speed (P5).
- Driving to the final cell, FINISHING and the launch repositioning (P6). P3 needs only to stop at the end of exploration without leaving the arena.
- MANUAL detection: needs the App topic names from P2 G3.

## What P3 builds on

- P1: `/map` and TF `map -> odom -> base_footprint -> base_link` from slam_toolbox and `odom_bridge`; `/mission_nav/odom` (body-frame twist) for Nav2; `/mission_nav/scan`.
- P2: `twist_mux` (`/cmd_vel/nav` priority 10), the pause lock, and the locomotion manager limits (0.3 m/s forward, 0.15 m/s lateral, 0.5 rad/s turn), with robot output off by default.
- Installed and checked with `dpkg -l` on 2026-11-19: Nav2 1.1.20 with `nav2_navfn_planner`, `nav2_smac_planner`, `nav2_regulated_pure_pursuit_controller`, `nav2_mppi_controller`, `nav2_rotation_shim_controller`, `nav2_velocity_smoother`, `nav2_behaviors`, `nav2_bt_navigator`, `nav2_lifecycle_manager`, `nav2_map_server`, `nav2_collision_monitor`. Default parameters at `/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml`; `nav2.yaml` starts from that file.
- Research (`mission_nav/navsim-research`, `NAVSIM_FINDINGS.md`, 2026-11-17):
  - On arenas of under 20 cells, lidar frontiers plus explicit cell-centre goals with no centre turn pass 98 % of cell centres in about 150 s, with 100 % completion.
  - Frontiers alone pass only about 60 % of centres.
  - `explore_lite` is not in the Humble apt repositories here.
  - The simulator did not model an opening in the outer wall.

## Decisions for approval

| # | Decision | Reason | Alternative |
|---|---|---|---|
| P3-D1 | **Exploration method (O4): own Python node.** Lidar frontiers to reveal the map, plus one explicit goal per uncovered cell. The next goal is the nearest candidate by path cost on the robot's own inflated grid, with cells ahead of frontiers at equal cost. No turn at cell centres (`cell_turn_rad` 0). Logic in ROS-free `core/frontiers.py`, `core/cells.py` and `core/explore.py` | Recommended by the simulator; plain Python; handles cells, blocked centres and the outer-wall rule in one place | `explore_lite` (not packaged for Humble here; experimental slam_toolbox support; would still need a cell node) |
| P3-D2 | **One Nav2 client.** Mission control is the only node that sends Nav2 goals. Exploration answers a new internal service `/mission_nav/next_goal` (`NextGoal.srv`, below). Each request reports the outcome of the previous goal, so exploration can mark failed cells | Keeps decisions in mission control (spec 5.1); exploration stays a pure goal chooser and is testable alone | Exploration sends Nav2 goals itself (two nodes would then compete for Nav2 during attention detours) |
| P3-D3 | **What counts as a cell** (`docs/SPEC.md` 6.2 and 7.3). Grid position (i, j) is a cell once at least `cell_min_free_frac` (0.25) of its inner square (the cell shrunk by `cell_inner_margin_m`, 0.1 m) is known free in `/map`. Its goal point is the centre if the centre is free with robot clearance; otherwise the free point with clearance nearest the centre, inside the inner square. It is passed when `base_footprint` comes within `cell_reach_m` (0.25) of its goal point, whatever goal the robot is driving to. After `max_goal_attempts` (2) failed goals, or with no reachable goal point, it is "blocked" and never required again | Implements the 2026-11-17 wording: every enterable cell, nearest free point for a blocked centre, never a grid position outside the layout | Require the centre (fails on prop-filled cells) |
| P3-D4 | **Keeping inside the arena (outer-wall rule; most uncertain item).** Exploration keeps a wall model: for each side of each grid position, wall, open or unknown, read from `/map` along the boundary line. The arena is the set of positions reachable from the start cell through open sides. An open side is the outer opening if closing it alone cuts the start's region off from the edge of a search window of `arena_window_cells` (6) around the start. Once found, positions beyond it are outside, and frontiers there are never goals. Until it is found, a frontier is a goal only if its grid position has at least one mapped wall side or neighbours a cell with one. The cell inside the opening becomes the detected final cell (input to P6). Fallback (`docs/SPEC.md` section 10): parameter `final_cell` (`[i, j]`, empty by default) in `mission_nav.yaml` | The opening is the only 1 m gap in a closed outer wall, so it is the one open side whose closing encloses the start. The window and the wall-nearby rule stop the robot wandering onto the lab floor before the outer wall is fully mapped. Matches the spec's preferred method. Not layout-specific | A hand-set arena bounding box in config (layout-specific, against `docs/SPEC.md` section 2); perception spotting the opening (not in the contract) |
| P3-D5 | **Nav2 configuration (`config/nav2.yaml`).**<br>- Planner: NavFn, Dijkstra.<br>- Controller: Regulated Pure Pursuit with `max_linear_vel` 0.3 m/s and rotate-to-heading.<br>- Behaviours: only backup and wait, no spin.<br>- Velocity smoother: limits matching the locomotion manager, output `/cmd_vel/nav`.<br>- `robot_base_frame` `base_footprint`, `odom_topic` `/mission_nav/odom`.<br>- Footprint: rectangle from the measured robot size.<br>- Global costmap: static `/map`, obstacle layer from `/mission_nav/scan`, inflation.<br>- Local costmap: 3 m rolling window with the same layers; no voxel layer.<br>- Keepout filter: P4. | RPP and NavFn are the lightest and most documented choices for a 6 GB VM, and easy to tune. The static layer in the local costmap covers walls behind the robot, which the lidar never sees (spec 2.11) | MPPI with the Omni model (uses lateral motion; heavier on CPU; try only if RPP tracks poorly in 1 m cells); DWB (Nav2 default, many parameters) |
| P3-D6 | **Launch.**<br>- Nav2 nodes are added to `mission_nav.launch.py` as plain `Node` actions plus one lifecycle manager (autostart), behind launch argument `nav2` (default true). `nav2_bringup`'s launch file is not included.<br>- `arena_frame` node added.<br>- P0/P1/P2 launch tests keep launching everything; their node list grows | One launch file for the robot; explicit node list; nav2_bringup's launch also starts nodes we don't use (waypoint follower, AMCL in other modes) | Include `navigation_launch.py` |
| P3-D7 | **Mission control in P3.**<br>- Start signal: service `/mission_nav/start` (`std_srvs/Trigger`), refused until `map -> arena` exists.<br>- On start: release the lock, enter EXPLORING, loop: `next_goal`, then `NavigateToPose`.<br>- When exploration answers NONE: set the lock, enter PAUSED, log "exploration complete". P6 replaces this with FINISHING.<br>- Service `/mission_nav/stop` (`std_srvs/Trigger`): lock and PAUSED (marshal stop).<br>- Attention requests: accept or decline in `core/attention.py`, by<br>&nbsp;&nbsp;- priority (APPROACH above SECOND_VIEW);<br>&nbsp;&nbsp;- expiry;<br>&nbsp;&nbsp;- state (never on stairs or terrain);<br>&nbsp;&nbsp;- estimated detour time: straight-line distance there and back × `detour_path_factor` (1.5) / `nominal_speed_mps` (0.25), at most `detour_max_s` (20);<br>&nbsp;&nbsp;- remaining budget: `detour_budget_fraction` × `expected_run_s`, charged with the measured detour time.<br>&nbsp;&nbsp;An accepted request enters APPROACHING. The goal is in the target cell, or faces `point` from `approach_distance_m` (0.6) when given. The robot returns to EXPLORING when the goal is reached, expires or is cancelled. One request at a time; a higher-priority request waits for the current one. Logic in `core/state_machine.py` and `core/attention.py`<br>- Hints: stored by `hint_id` in `core/hints.py`. A curtain hint is fresh if under `curtain_hint_max_age_s` old by `header.stamp`; stairs hints are kept as candidates whatever their age. Logged only | A Trigger service is the simplest start signal from a laptop or the robot shell; the decline rules are exactly SPEC 7.3 | Topic-based start; Nav2 path length for the detour estimate (an extra planner call per request; can replace the estimate later) |
| P3-D8 | **Closed-loop simulation for AUTO tests (added gate tests G5, G6).** A test-only node `fake_robot` replaces the robot:<br>- loads a synthetic arena (PGM + YAML, made by `test/arenas.py`);<br>- integrates `/cmd_vel/mux` into a pose;<br>- publishes `/leg_odom2` and `/imu/data` with a robot-clock offset, so the real `odom_bridge` and clock correction run;<br>- publishes a static `base_link -> fake_laser` and a `LaserScan` ray-cast from the arena at 10 Hz on `/mission_nav/scan` (launch with `slam:=true slice:=false`, so slam_toolbox maps it);<br>- records any collision with an occupied pixel.<br>Exploration, mission control, Nav2, twist_mux, the locomotion manager (with output on to an isolated topic the fake robot reads) and slam_toolbox all run unchanged | The lab mock arena is the scarce resource. This finds config and logic errors (Nav2 frames, lifecycle, exploration loops, leaving the arena) before the robot session. It needs no Gazebo install (not on the machine; install needs the owner) | Gazebo (not installed, heavy); only unit tests (would leave Nav2 and the loop untested until the robot) |
| P3-D9 | **New launch argument `slice`** (default true): turns off `pointcloud_to_laserscan` alone, so the simulation can feed the scan directly. `robot_cmd_topic` of the locomotion manager is already a parameter (P2), so the simulation remaps it to `/sim/cmd_vel` | Smallest change that lets the real launch file run in simulation | A separate simulation launch file (would drift from the real one) |

Draft internal type (in `lite3_mission_nav_interfaces`; spec section 4 gains it):

```
# NextGoal.srv
uint8 OUTCOME_NONE=0                    # first request, or previous goal not tracked
uint8 OUTCOME_REACHED=1
uint8 OUTCOME_FAILED=2                  # Nav2 aborted or goal_timeout_s passed
uint8 last_outcome
geometry_msgs/PoseStamped last_goal     # map; as returned by the previous call
---
uint8 KIND_NONE=0                       # exploration complete
uint8 KIND_CELL=1
uint8 KIND_FRONTIER=2
uint8 kind
geometry_msgs/PoseStamped goal          # map
int32 cell_x                            # arena cell of the goal
int32 cell_y
```

New parameters (all in `mission_nav.yaml` or `nav2.yaml`):

- arena_frame: `stationary_speed_mps` (0.02), `stationary_hold_s` (1.0), `arena_wait_timeout_s` (30).
- exploration: `cell_min_free_frac`, `cell_inner_margin_m`, `max_goal_attempts`, `robot_clearance_m` (half the footprint width plus margin), `arena_window_cells`, `final_cell`, `arena_yaml_path` (shared `arena.yaml`).
- mission_control: `detour_path_factor`, `nominal_speed_mps`, `approach_distance_m`, `goal_timeout_s` (moved here from exploration).

## Tasks

Commit after each task, after running its AUTO tests; push to `origin mission_nav/p3-exploration`.

1. **`core/cells.py`** with `test_cells.py`:
   - grid indexing to and from `arena` (SPEC 6.2);
   - `cell_pitch_m` read from `arena.yaml`;
   - inner-square free fraction; goal point (free centre, or nearest free point with clearance);
   - passed-cell bookkeeping; blocked after attempts.

   Synthetic grids from `test/arenas.py`: a small generator of cell arenas with walls on the 1.02 m lines, missing grid positions, a prop-blocked centre and one outer opening.
2. **`core/arena_frame.py`** with `test_arena_frame.py`: yaw-only transform from a start pose (roll, pitch and z dropped); stationary detector. **`nodes/arena_frame_node.py`**: waits for a stationary robot and `map -> base_footprint`, then publishes static `map -> arena` once.
3. **`core/frontiers.py`** with `test_frontiers.py`: frontier cells (free next to unknown), clustering, `min_frontier_size_m`, goal point with clearance.
4. **`core/walls.py`** with `test_walls.py` (P3-D4): side states from the map; arena region; outer opening by single-side cut; detected final cell; outside positions excluded; the wall-nearby rule before the opening is found. Cases:
   - closed arena with one opening (found);
   - a wall still unknown (not found yet, no goal outside);
   - interior open cells with no walls (stay inside);
   - an arena with a missing grid position on its edge (not mistaken for an opening).
5. **`core/explore.py`** with `test_explore.py`: next-goal choice (path cost on the inflated grid, cells before frontiers on ties, failures, NONE when nothing remains). Synthetic end-to-end: a scripted "robot" that teleports to each chosen goal on a progressively revealed map. Every enterable cell is passed; no goal lies outside the layout or beyond the opening; the run ends with NONE.
6. **`NextGoal.srv`** and **`nodes/exploration_node.py`**: map subscription, TF pose, passed-cell tracking at `pose_rate_hz`, service. Debug markers for cells and frontiers on `/mission_nav/exploration/markers`.
7. **`core/state_machine.py`, `core/attention.py`, `core/hints.py`** with pytest: transitions per spec 2.5 (PAUSED, EXPLORING, APPROACHING) and the 7.3 rules (priority, expiry, state, detour cap, budget, cancel, one at a time, curtain freshness, `hint_id` merge, stairs kept whatever their age).
8. **`nodes/mission_control_node.py`**: start and stop services, Nav2 action client, goal loop, attention handling, state publishing on every change.
9. **`config/nav2.yaml`** and launch (P3-D5, D6, D9): Nav2 nodes, lifecycle manager, `nav2` and `slice` arguments; node lists in `test_launch.py` updated. P0/P1/P2 tests re-run.
10. **`test_p3_attention.py`** (launch_testing, G3): mission control with a stub `next_goal` server and a stub `NavigateToPose` action server; scripted hints and attention requests; checks accept/decline and the published state sequence.
11. **Simulation** (P3-D8): `test/fake_robot.py`, `test/arenas.py` fixtures. Then **`test_p3_sim_nav.py`** (G5) and **`test_p3_sim_explore.py`** (G6).
12. **Spec and history**: spec 2.6 (method, cells, outer-wall rule), 3 (new files), 4 (`NextGoal.srv`, start and stop services), 5.1, 5.2, 5.6, P3 gate table with the added tests. Shared follow-up proposed, not edited: `docs/SPEC.md` section 10 row "Who writes the `map -> arena` node" can be removed once the node exists.
13. **Gate**: AUTO tests on the branch (rebased on `main` if P2 has merged by then); HUMAN procedure below handed to the owner after P2 merges.

## Files

- `src/mission_nav/lite3_mission/lite3_mission/core/{cells,arena_frame,frontiers,walls,explore,state_machine,attention,hints}.py`
- `src/mission_nav/lite3_mission/lite3_mission/nodes/{arena_frame_node,exploration_node,mission_control_node}.py`
- `src/mission_nav/lite3_mission/config/{mission_nav,nav2}.yaml`, `launch/mission_nav.launch.py`, `package.xml` (Nav2 and `std_srvs` exec dependencies), `setup.py`
- `src/mission_nav/lite3_mission_nav_interfaces/srv/NextGoal.srv`, `CMakeLists.txt`
- `src/mission_nav/lite3_mission/test/`: `test_cells.py`, `test_arena_frame.py`, `test_frontiers.py`, `test_walls.py`, `test_explore.py`, `test_state_machine.py`, `test_attention.py`, `test_hints.py`, `test_p3_attention.py`, `test_p3_sim_nav.py`, `test_p3_sim_explore.py`, `arenas.py`, `fake_robot.py`, `test_launch.py`
- `docs/mission_nav/SPEC_MISSION_NAV.md`, `docs/mission_nav/HISTORY_MISSION_NAV.md`

## Gate tests

Spec P3 tests (G1-G4) plus added tests (G5-G8).

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `pytest` for frontiers, cell indexing (SPEC 6.2), cell coverage, outer-wall rule and attention rules on synthetic maps (`test_frontiers.py`, `test_cells.py`, `test_walls.py`, `test_explore.py`, `test_attention.py`, `test_state_machine.py`, `test_hints.py`) | All pass |
| G2 | AUTO | `pytest` for the `map -> arena` transform from a start pose (`test_arena_frame.py`) | Yaw-only transform; a point at the start pose maps to `arena` (0, 0, 0) |
| G3 | AUTO | `launch_testing` with scripted hints and attention requests (`test_p3_attention.py`) | Accept/decline per SPEC 7.3; state changes published |
| G4 | HUMAN | Lab mock arena, at least two runs | Explores to completion without manual help; visits every enterable cell of the mock arena, within about 0.25 m of each free centre and at the free point nearest each blocked centre, without needing any grid position outside the layout (SPEC 7.3); does not leave through an opening in the outer wall; zero major collisions |
| G5 | AUTO (added) | `test_p3_sim_nav.py`: closed loop on a synthetic arena, one goal two cells away | Nav2 becomes active; the goal is reached within 60 s; `/cmd_vel/nav` never exceeds the locomotion limits; no collision |
| G6 | AUTO (added) | `test_p3_sim_explore.py`: closed loop, at least two synthetic arenas (under 20 cells, a blocked centre, a missing grid position, one outer opening), started with `/mission_nav/start` | Exploration ends (state PAUSED, "exploration complete") within 360 s simulated run time. Every enterable cell passed within 0.25 m of its goal point. The fake robot never enters a grid position outside the layout or crosses the opening. No collision. The detected final cell equals the cell inside the opening |
| G7 | AUTO (added) | `colcon build` and `colcon test`, all six packages incl. P0-P2 tests | Exit 0, no warnings, all pass, 0 skipped |
| G8 | AUTO (added) | Late subscriber on `/tf_static` after start-up in the simulation | `map -> arena` present, yaw only, published once |

### Before G4 (prerequisites)

- P2 gate passed and merged; P3 rebased onto `main`.
- G5-G8 pass on the commit to be tested.
- Lab mock arena (owner):
  - at least 3 x 3 grid positions of 1.02 m cells, walls 0.35-0.5 m;
  - one grid position left out of the layout;
  - one cell whose centre is blocked by a prop;
  - one 1 m opening in the outer wall;
  - marked start pose and forward direction.
- The P1 G3 compute check is repeated during the run with Nav2 running (mission_nav RSS and CPU recorded).

### G4 procedure (HUMAN): lab mock arena

Full setup and commands are written into the robot-session guide before the session. Outline:

- **Setup:** robot on the marked start pose, facing the forward direction. Owner with the remote, ready to E-stop. Group 10 told. Launch on the Group 9 computer: `ros2 launch lite3_mission mission_nav.launch.py robot_output:=true`. RViz on the laptop showing `/map`, the exploration markers, the Nav2 path and the footprint. Bag of all light topics plus `/mission_nav/scan`.
- **Steps:**
  1. Wait for the log line that `map -> arena` is published.
  2. `ros2 service call /mission_nav/start std_srvs/srv/Trigger`.
  3. Watch without touching. Note every collision, stall over 10 s and manual intervention.
  4. When the log says "exploration complete", or after 360 s, call `/mission_nav/stop`.
  5. Repeat with a second start pose or layout change.
- **Pass:** both runs end with "exploration complete" with no manual help. The markers show every enterable cell passed. The robot never went through the opening. Zero major collisions.
- **Record:** run time; cells passed and blocked (from the markers and the log); minimum distance to each goal point (from the bag); collisions and interventions; whether the opening was detected and when; mission_nav RSS and CPU with Nav2; the commit hash tested.

## Facts to verify

- Lite 3 footprint (length and width) for the Nav2 footprint: UNVERIFIED. Owner decision 2026-11-20: use 0.61 x 0.39 m (the simulator's value) until measured; re-check before G4.
- Nav2 parameter names: taken from the installed Humble 1.1.20 `nav2_params.yaml`, not from Rolling docs.
- Wall thickness and whether 0.35-0.5 m walls map as continuous lines at 0.05 m: UNVERIFIED (P1 G2 showed continuous lab walls, but not arena walls). Gaps would let NavFn plan through walls and break the wall model of P3-D4.
- Nav2 RAM and CPU on the NUC: measured during G4.
- Whether the robot can follow RPP paths through 1 m doorways at 0.3 m/s with the P2 limits: G4.

## Risks and open questions

- **P3-D4 is the riskiest item.** If the outer wall has gaps in the map (thin walls, blind zone behind the robot), the opening may be found late or wrongly. Mitigations:
  - the wall-nearby rule before detection;
  - the `final_cell` fallback;
  - G6 arenas include an unmapped-until-late wall.
- **Simulation fidelity:** the fake robot has no IMU noise, no leg slip and a perfect 2D scan, so G5/G6 test logic and configuration, not real-world robustness. G4 remains the real test.
- **Test length:** G6 runs in real time (about 3-6 min per arena). The suite already uses `--executor sequential`. G6 runs on its own `ROS_DOMAIN_ID` like the other launch tests.
- **CPU:** Nav2 plus slam_toolbox plus the fake robot on the dev machine is fine. On the NUC, Nav2 is new load next to perception.
- **SLAM map origin vs arena:** the map origin is the SLAM start pose. If slam_toolbox starts before the robot is placed, `map -> arena` absorbs the offset only if the robot is stationary on the start pose when `arena_frame` fires. The procedure starts the launch with the robot already on the start pose.
- **Narrow passages:** inflation radius vs 1 m doorways with a 0.39 m-wide robot. Too much inflation closes doorways for the planner, too little scrapes walls. Starting value 0.25 m, tuned in G4.
- **Open (owner):**
  - P3-D4 approach vs starting with the `final_cell` fallback only;
  - P3-D5 RPP vs MPPI;
  - P3-D8 simulation in scope (about a day of work) or dropped.
