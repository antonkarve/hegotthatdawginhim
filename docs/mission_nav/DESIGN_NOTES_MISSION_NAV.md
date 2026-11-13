# Mission_nav Design Notes (handoff, 2026-11-14)

Owner: Luke. Scope: `src/mission_nav/`, `docs/mission_nav/`.

This file carries the decisions, assumptions and open items from Luke's planning sessions into the repository. It is the reference for mission_nav design until its content is moved into `docs/mission_nav/SPEC_MISSION_NAV.md`; after that, this file can be deleted.

Precedence: `docs/SPEC.md` wins over this file. `AGENTS.md` governs workflow. Markers follow the repo convention: `TODO(mission_nav)` = open item in this section, `TODO(both)` = joint decision, `UNVERIFIED` = not yet checked on hardware or in official documentation.

---

## 1. Current status

| Item | Status |
|---|---|
| SPEC change proposals 1-9 (`docs/mission_nav/proposals/SPEC_CHANGE_PROPOSALS_2026-11-12.md`) | Agreed by Anton on 2026-11-14, unchanged. To be applied to shared files (see that file, "How to apply once agreed") |
| `docs/mission_nav/SPEC_MISSION_NAV.md` | Template only; every section is `TODO(mission_nav)` |
| `docs/mission_nav/HISTORY_MISSION_NAV.md` | No entries yet |
| Code under `src/mission_nav/` | None yet |
| SPEC section 9 milestones | Skeleton was due 13 Nov (overdue). Sections work alone 18 Nov. First integration 21 Nov. Practice arena 23-26 Nov. Freeze 26 Nov. Competition 27 Nov |

Owner context: Luke is not experienced in robotics programming and implements through Claude Code. Prefer existing ROS 2 Humble packages and plain Python over custom or C++ work. Explain choices in plain terms.

---

## 2. Decisions made by Luke

Each decision lists the reason and any rejected alternative, so it can be copied into the section spec (sections 2, 5 and 9) and the history.

### D1. 2D map from a lidar height slice

- The lidar point cloud is cut to a horizontal band between a configurable minimum and maximum height and converted to a 2D scan for SLAM and Nav2. Candidate package: `pointcloud_to_laserscan` (Humble), which takes `min_height` / `max_height` parameters. Nav2 costmap point-cloud sources have equivalent height limits.
- Heights are measured relative to the robot's starting position (the `map` origin, SPEC section 6).
- Reason: the arena is a grid of rooms with walls about 0.5 m tall, so a 2D map describes it; a 2D map costs far less CPU and RAM than a 3D or 2.5D map on the 6 GB robot VM shared with perception.
- Rejected: global 2.5D / elevation map (too heavy; stairs are handled by a local behaviour instead, D3).
- Assumptions (UNVERIFIED): the tops of the walls are always in view of the lidar; the floor after the stairs is at the same level as the start, so a start-referenced height band stays valid except during the stair crossing, when mapping is paused.
- Known limit: the Livox Mid-360 vertical field of view is -7 to +52 degrees (Livox spec), so low objects close to the robot are often invisible to the lidar. The ToF sensor and front depth camera cover the near floor.

### D2. One velocity switch, one node commanding the robot

- Velocity sources each publish on their own topic: Nav2 (low priority), scripted behaviours for stairs and curtains (medium), manual teleoperation (highest).
- `twist_mux` (released for Humble) selects one source by priority and timeout; a `std_msgs/Bool` lock acts as the pause signal that blocks all sources.
- The locomotion manager sits after the mux: velocity clamping, command watchdog (stop on stale input), terrain check, gait selection. It is the only node that commands the Lite 3.
- Control rules for the section spec:
  - C1: only the locomotion manager commands the Lite 3.
  - C2 (revised): exactly one velocity source is active at a time, chosen by `twist_mux`.
  - C3: mission control influences locomotion only through gait requests and by choosing which behaviour runs.
  - C4: gait switches happen only from a stop.
  - C5: speed limits and the terrain check apply to every command.
- Reason: scripted behaviours can be plain Python nodes; `twist_mux` needs only a YAML config; teleop fits without breaking C1.
- Rejected: stairs and curtain behaviours as Nav2 behaviour-tree plugins (C++ BehaviorTree.CPP plugins; conflicts with the SPEC Python rule and is harder to build).
- Open: whether teleop commands pass through ROS at all (see open item O1).

### D3. Stairs handling

- Geometry (team observation): three steps up, a narrow platform, three steps down. Dimensions UNVERIFIED (see section 4).
- Detection: perception's `KIND_STAIRS` hint gives a candidate location; mission_nav confirms with its own check (ToF and front depth camera) before acting (agreed SPEC 7.3 row from proposal 7). The 2D map alone cannot identify stairs: depending on the height band they appear as a wall or as free floor.
- Stairs registry (mission_nav node): stores confirmed stairs (position, crossing direction, line-up pose) and shows them as RViz markers.
- No-go zone: once confirmed, the stairs are published as a Nav2 keepout filter mask (`nav_msgs/OccupancyGrid` mask plus `nav2_msgs/CostmapFilterInfo`, publishable from Python) so Nav2 never plans across them. Nav2 is inactive during the crossing, so the zone never needs disabling.
- Exploration treats the stairs as a door: when the remaining frontiers lie beyond them, mission control triggers the crossing.
- Crossing behaviour:
  1. Nav2 drives to the line-up pose.
  2. Square up using left versus right ToF columns; confirm the stepped profile.
  3. Stop, switch to the built-in stair gait (C4), pause SLAM (`/slam_toolbox/pause_new_measurements` if slam_toolbox is used).
  4. Walk forward slowly holding heading from the IMU.
  5. Exit when the ToF shows level floor for several frames and pitch is near zero: stop, switch back to the normal gait, resume SLAM, hand back to Nav2.
  6. Abort on heading error, timeout or excessive pitch: stop and report.
- Mission state during the crossing: ON_STAIRS.
- Assumption (UNVERIFIED): the Lite 3 has a built-in stair-climbing gait selectable by command and climbs unaided.
- Main risk: the narrow platform may be shorter than the robot body, and sideways drift could take the robot off the edge.

### D4. ToF sensor

- ST VL53L7CX: 4x4 or 8x8 zones, 60 x 60 degree field of view (90 degrees diagonal), up to 3.5 m, up to 60 Hz, I2C interface (address 0x52).
- Connection: VL53L7CX -> ESP32 dev kit (I2C) -> USB serial -> onboard computer (NUC). A Python node reads the serial stream and publishes the 8x8 distances. Arduino libraries exist (stm32duino VL53L7CX, Adafruit VL53L7CX); an existing ROS 2 package `tof_imager_ros` supports VL53L5CX/VL53L7CX but its hardware assumptions are UNVERIFIED.
- Mount: front of the robot, angled about 30-45 degrees forward of straight down (tunable) for look-ahead.
- Uses: stair line-up and confirmation, stair exit detection, drop-off and low-obstacle detection, curtain check.
- Processing cost: negligible (64 values per frame).
- Deferred: micro-ROS on the ESP32 (more setup; plain serial is simpler).
- UNVERIFIED: whether the NUC VM has a usable I2C bus (assumed not); whether the ToF's infrared light disturbs the Orbbec depth image.

### D5. Rooms found by mission_nav

- Mission_nav splits its own 2D map into rooms along the grid of walls, enters each room and turns on the spot so the cameras cover it (agreed SPEC 7.3 room-coverage row). Perception still identifies room types.

### D6. Mission state reporting

- Contract states after the agreed change: UNKNOWN, EXPLORING, APPROACHING, ON_STAIRS, ON_TERRAIN, PUSHING_CURTAIN, FINISHING, PAUSED (waiting to start, marshal stop, safety stop), MANUAL (teleoperation).
- Internal states not in the contract (e.g. recovering) are reported as the state the robot was already in.

### D7. SLAM and odometry: undecided

List as candidates in section 9 and choose in an early phase gate:
- slam_toolbox on the 2D slice, odometry from leg odometry.
- `fast_lio` for `odom` (3D lidar-inertial) plus slam_toolbox for `map`.
- `fast_lio` alone with a 2D projection.

Selection criteria: CPU and RAM on the 6 GB VM with perception running; odometry quality while SLAM is paused on the stairs; robustness when the robot pitches.

---

## 3. Open items blocking the section spec

Luke has not yet answered these. Recommendations are proposals, not decisions.

| # | Item | Affects | Recommendation |
|---|---|---|---|
| O1 | Teleoperation device and marshal stop method | Spec 2, 5, 7 | Check how the Lite 3 vendor remote takes over (UNVERIFIED). Software stop = `twist_mux` pause lock; vendor remote as hardware backup |
| O2 | Uneven-terrain cells: what they are, gait needed | Spec 2, 5, 7 | If unknown: Nav2 at reduced speed, gait TODO(mission_nav) |
| O3 | Curtains: material, stiffness, whether lidar sees them | Spec 2, 5, 7 | If unknown: slow straight push after perception hint plus lidar/ToF check |
| O4 | Exploration method | Spec 2, 3, 5 | Custom Python frontier node (room coverage needs custom logic anyway) |
| O5 | Package layout under `src/mission_nav/` | Spec 3; SPEC 4 TODO; AGENTS.md section 9 mission_nav conventions | e.g. `lite3_mission` (mission control, exploration, rooms, stairs registry), `lite3_locomotion` (locomotion manager, behaviours, twist_mux config), `lite3_tof` (serial reader node), `lite3_mission_nav_interfaces` (section-internal msgs), ESP32 firmware in its own non-ROS folder |
| O6 | Phases, dates, gate pass criteria | Spec 7 | Proposed order: P0 skeleton (stub publishing `/mission/state`, subscribing hints and attention, packages build; overdue) -> P1 SLAM + height slice + compute budget -> P2 locomotion manager + twist_mux + safety (robot lifted) -> P3 Nav2 + exploration + room coverage -> P4 ToF driver + stairs behaviour -> P5 curtains and terrain -> P6 attention requests + finishing. Starting values for every pass criterion, tuned later |

---

## 4. Hardware checks outstanding (for spec section 8)

- Motion command interface: DEEP Robotics Lite 3 ROS bridge over UDP (architecture deck) - UNVERIFIED.
- Built-in stair gait: existence and how to select it; gait-switch commands.
- Existing robot TF tree (`ros2 run tf2_tools view_frames`), required by SPEC section 6.
- Message types and frames of `/leg_odom`, `/leg_odom2`, `/imu/data`.
- Lidar model (Mid-360 per deck) and mounting height.
- Stairs: step height, step depth, platform depth, width, side rails; robot body length versus platform depth.
- NUC: usable I2C (assumed none), free USB port for the ESP32.
- ToF versus Orbbec depth interference (compare depth image with ToF on and off).

---

## 5. Waiting on others

| Item | Waiting on |
|---|---|
| How mission_nav learns the Drone Launch Area location (SPEC 10) | Organisers, then both owners |
| Drone launch owner and trigger | Both owners |
| `ROS_DOMAIN_ID` | Both owners |
| Attempt length, restarts, allowed intervention (booklet p. 9, TBC) | Organisers |

---

## 6. References

- Livox Mid-360 specs: https://www.livoxtech.com/mid-360s/specs
- twist_mux (Humble): https://index.ros.org/p/twist_mux/
- pointcloud_to_laserscan (Humble): https://index.ros.org/p/pointcloud_to_laserscan/
- Nav2 keepout filter parameters: https://docs.nav2.org/configuration/packages/costmap-plugins/keepout_filter.html
- Nav2 BT plugin tutorial (why C2 option (a) was rejected): https://docs.nav2.org/plugin_tutorials/docs/writing_new_bt_plugin.html
- slam_toolbox: https://github.com/SteveMacenski/slam_toolbox
- VL53L7CX product page: https://www.st.com/en/product/vl53l7cx.html
- VL53L7CX carrier and datasheet (Pololu): https://www.pololu.com/product/3418
- stm32duino VL53L7CX library: https://github.com/stm32duino/VL53L7CX
- Adafruit VL53L7CX library: https://github.com/adafruit/Adafruit_VL53L7
- tof_imager_ros: https://github.com/adityakamath/tof_imager_ros
