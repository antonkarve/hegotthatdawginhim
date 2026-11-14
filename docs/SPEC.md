# Lite 3 Search-and-Rescue Challenge: System Specification

Shared document. It defines what the whole system must do, the fixed constraints, who owns what, and the contract between the perception and mission_nav sections. Section internals live in the section specs:

- `docs/perception/SPEC_PERCEPTION.md` (owner: perception)
- `docs/mission_nav/SPEC_MISSION_NAV.md` (owner: mission_nav)

Rules for this file:

- Where a section spec conflicts with this file on anything in the Interface contract (section 7), this file wins.
- Changes to this file are agreed by both owners before they are committed. Agents never edit it on their own initiative; they propose the change to their owner instead.
- `TODO(mission_nav)` marks content the mission_nav owner still has to supply. `TODO(both)` marks a decision still to be made jointly. `UNVERIFIED` marks a fact not yet checked against hardware or official documentation.

---

## 1. Challenge summary

Source: `Legged_Robot_Challenge_Booklet_2026.pdf` (course booklet; page numbers in brackets).

A DEEP Robotics Lite 3 quadruped starts in a Start Area inside a ground robot arena representing an earthquake-damaged shopping mall. It must explore autonomously, complete scene-understanding mission tasks, traverse uneven terrain, stairs and movable obstacles (curtains), and reach the Drone Launch Area, where a drone is launched towards a distant target (pp. 2-6).

- Props may be miniature or toy objects, printed graphics or simulated features, to be interpreted as the real-world object (p. 3).
- The arena layout is changed on the morning of 27 Nov 2026. Pre-mapping is not allowed; autonomous exploration during the attempt is compulsory (pp. 3, 7).
- Mission tasks are given before the competition starts. They may name a room type or describe objects rather than give coordinates (rule 8, p. 7).

### Rules that constrain the design (p. 7)

| Rule | Requirement |
|---|---|
| 3 | Manual teleoperation past an obstacle is allowed, but that obstacle scores nothing. Switching needs the Captain and the Marshal |
| 9-10 | Stay in the arena; avoid striking walls, props, people or equipment. Major collisions are penalised |
| 11-12 | Safe gait selection, stop and recovery behaviour on difficult terrain; stop immediately on marshal instruction |
| 13 | Report a room, object, survivor or hazard only when sensor observations support it |
| 14 | Recover gracefully if the scene-understanding service is slow or returns an unusable answer |

Design guidance (p. 9): trigger scene-understanding queries from sensor data, not every frame; treat their outputs as uncertain and cross-check them; expect retries and timeouts.

### Scoring (p. 8, marked TBC by the organisers)

| Task | Points | Section |
|---|---|---|
| Detect and localise each survivor | 10 | perception |
| Decode and report a QR code | 5 | perception |
| Correctly identify each room type and location | 10 | perception |
| Identify the correct hazard | 10 | perception |
| Autonomously pass each uneven-terrain cell | 5 | mission_nav |
| Autonomously cross the stairs | 20 | mission_nav |
| Autonomously pass each movable obstacle | 10 | mission_nav (perception supplies curtain hints) |
| Drone component | 20 (TBC) | TODO(both): owner |
| Fastest / 2nd / 3rd completion | +20 / +10 / +5 | both |
| Major collision | -10 | mission_nav |

Completion means passing through the arena to the Drone Launch Area and launching the drone (p. 8).

### Schedule (p. 8)

| Date | Activity |
|---|---|
| 23-26 Nov 2026 | Practice arena available |
| 27 Nov 2026, 09:00-11:30 | Preliminary rounds |
| 27 Nov 2026, 13:00-14:00 | Final round, top four teams (tentative) |

---

## 2. Objectives and priorities

In priority order:

1. **Complete the run autonomously**: start to Drone Launch Area without manual intervention.
2. **Score perception tasks without false reports**: every report must be supported by sensor evidence (rule 13).
3. **Avoid major collisions.**
4. **Be fast**: time spent stopped or detouring has a cost against the completion bonus.

Engineering principles that follow:

- **Fail safe and degrade gracefully.** If a component (VLM server, a camera, the workstation) is unavailable, the robot keeps exploring and completes the run; it reports less rather than reporting wrongly.
- **Nothing layout-specific in code or config.** The layout changes on the morning of the run; everything is discovered at runtime.
- **Loose coupling.** Each section runs and is tested without the other, against recorded bags or fake messages.

---

## 3. Fixed constraints

### Robot and compute

Source: `Lite3_Robot_specs.md` unless stated.

| Item | Detail | Notes |
|---|---|---|
| Onboard computer | ASUS NUC 13 Pro, Intel Core i5-13420H, 6 GB RAM, about 18 GB free disk. Appears to be a virtual machine (`pve` disk) with CPUs 0-1 offline | No NVIDIA GPU. Integrated-GPU access from the VM UNVERIFIED |
| OS and middleware | Ubuntu 22.04, ROS 2 Humble | |
| Language | Python (`rclpy`) for nodes; `ament_cmake` for interface packages | |
| Installed packages of note | `nav2_*`, `slam_toolbox`, `fast_lio`, `livox_ros_driver2`, `orbbec_camera` | `vision_msgs` and any YOLO package not yet installed |
| Lidar | Livox, via `livox_ros_driver2`: `/livox/lidar`, `/livox/points`, `/livox/imu` | Livox Mid-360, per the team architecture deck; confirm on the robot (UNVERIFIED). Published field of view: 360 degrees horizontal, -7 to +52 degrees vertical ([Livox spec](https://www.livoxtech.com/mid-360s/specs)). |
| Front camera | Orbbec Gemini 335 (RGB + stereo depth): `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/points` | 90 deg horizontal FOV (team figure). Aligned-depth option UNVERIFIED |
| Side cameras | At least two global-shutter cameras, left and right, 110 deg horizontal FOV | Purchased; models, drivers and topics TODO(perception) |
| USB webcam | UGREEN, `/image_raw` | Spare |
| ToF sensor | ST VL53L7CX: 8 x 8 distance zones, 60 x 60 degree field of view, range up to 3.5 m. Mounted on the front of the robot, angled downward. Read by an ESP32 dev kit over I2C; the ESP32 connects to the onboard computer by USB | Planned. Owner: mission_nav. Driver node, topic name and exact mount TODO(mission_nav) |
| Robot topics | `/leg_odom`, `/leg_odom2`, `/imu/data`, `/joint_states`, `/us_publisher/ultrasound_distance`, `/tf`, `/tf_static` | Message types and frames UNVERIFIED |
| Motion command interface | DEEP Robotics Lite 3 ROS bridge over UDP, per the team architecture deck. Assumed to provide a built-in stair-climbing gait that can be selected by command. Both UNVERIFIED; mission_nav checks them on the robot. | |
| Extra compute | Lab workstation, about 4 GB RAM and 4 GB GPU VRAM, same ROS 2 domain over RI_network | Depends on the network; development use and emergency offload only |

### Network and services

- **RI_network**: internet access; assumed reliable on the day. Required for the scene-understanding server and scoring (p. 9, still TBC).
- **Scene-understanding (VLM) server**: `http://192.168.10.141:8000`, model gpt-6.1-terra (Session 6 lab handout). One query at a time per group; images at most 1024 x 768; about 3-4 s per query in the lab. Only the perception `scene_query` node may use the group's server credentials during a run.
- **ROS_DOMAIN_ID**: TODO(both). Other teams share RI_network, so pick a non-default value and use it on the robot, workstation and laptop.
- **Judges' display**: Anton's laptop subscribes to `/reports` and the report markers over RI_network and shows them in RViz.

### Arena (team observations and assumptions)

- Wooden construction; walls about 0.35-0.5 m tall, so people outside the arena are visible over them.
- Staircase of steel checker plate. Uneven-terrain cells and hanging curtains present.
- Daytime indoor lighting at SUTD Campus Centre.
- Final arena dimensions TBC by organisers (p. 9).

---

## 4. Repository layout and ownership

The repository root is the colcon workspace.

```
lite3_ws/
  AGENTS.md                             shared   agent onboarding
  CLAUDE.md                             shared   imports AGENTS.md
  README.md                             shared   human setup
  .gitignore                            shared
  .gitattributes                        shared   LF endings for hooks
  .githooks/pre-commit                  shared   ownership guard
  .githooks/commit-msg                  shared   strips AI attribution
  docs/
    SPEC.md                             shared   this file
    perception/SPEC_PERCEPTION.md       perception
    perception/HISTORY_PERCEPTION.md    perception
    perception/plans/                   perception   phase plans (AGENTS.md section 4)
    mission_nav/SPEC_MISSION_NAV.md     mission_nav
    mission_nav/HISTORY_MISSION_NAV.md  mission_nav
    mission_nav/plans/                  mission_nav  phase plans
  src/
    lite3_interfaces/                   shared   cross-section msgs (section 7)
    lite3_bringup/                      shared   URDF/xacro, top-level launch, mission YAML
    perception/                         perception
      CLAUDE.md
      lite3_perception/                 ament_python: perception nodes
      lite3_perception_interfaces/      ament_cmake: perception-internal msgs and actions
    mission_nav/                        mission_nav
      CLAUDE.md
      TODO(mission_nav): packages
```

| Section | Paths | Owner |
|---|---|---|
| perception | `src/perception/`, `docs/perception/` | Anton |
| mission_nav | `src/mission_nav/`, `docs/mission_nav/` | Luke |
| shared | everything else | both |

- Interface types used by only one section live in that section's own interface package, so changing them never touches shared paths. Only types that cross the boundary go in `lite3_interfaces`.
- Ownership is enforced locally by `.githooks/pre-commit`: commits touching the other section are rejected, and commits touching shared paths need an explicit override. Setup is in `README.md`; agent rules are in `AGENTS.md`.

---

## 5. Architecture

### Ownership principle

Perception decides **what something is and whether to report it**. Mission_nav decides **where the robot goes and when**. Each side runs on its own; they meet only at the interfaces in section 7.

| Perception | Mission_nav |
|---|---|
| Object detection on the front and side cameras | Localisation and mapping (SLAM) |
| Locating detections in `map` using lidar | Exploration: choosing where to go next |
| Deciding when to query the VLM, and validating its answers | Path planning and motion control (Nav2 or equivalent) |
| QR decoding; linking QR codes to survivors; clue handling | Stairs, uneven terrain and curtain push-through behaviours |
| De-duplicating and publishing reports | Deciding which perception requests to act on |
| | Ending the mission: exit and drone launch (TODO(both): drone owner) |

### Data flow

```
 cameras + lidar ──> [perception] ──> /reports, /reports/markers ──> laptop (RViz)
                         │  ^
       /perception/hints │  │ /mission/state
   /perception/attention v  │
                     [mission_nav] ──> robot motion commands
                         ^
 lidar + leg odom + IMU ─┘   SLAM publishes map->odom TF, used by perception
```

Node-level design is in each section spec.

---

## 6. Frames and TF

Conventions follow REP 103 (units, axes) and REP 105 (coordinate frames).

| Frame | Meaning | Published by |
|---|---|---|
| `map` | SLAM map frame; origin at the robot's start pose. All reports use this frame | mission_nav (SLAM) |
| `odom` | Continuous odometry frame | TODO(mission_nav): `fast_lio` or leg odometry |
| `base_link` | Robot body | URDF via `robot_state_publisher` |
| lidar frame | Livox frame | TODO(mission_nav): name, UNVERIFIED |
| `tof_link` (name to be confirmed) | ToF sensor, front of the robot, angled down | URDF in `lite3_bringup`; mount supplied by mission_nav |
| front camera frames | Orbbec driver frames, incl. colour optical frame | `orbbec_camera` driver; names UNVERIFIED |
| `left_camera_optical_frame`, `right_camera_optical_frame` | Side cameras, optical convention (z forward, x right, y down) | URDF in `lite3_bringup` |

- **One source of static TF**: a single URDF/xacro in `lite3_bringup`. Perception supplies the camera mounts (from CAD, refined by calibration); mission_nav supplies the rest.
- The Lite 3 already publishes `/tf` and `/tf_static`. TODO(mission_nav): record its existing tree (`ros2 run tf2_tools view_frames`) so the URDF does not duplicate frames.
- Floor reference: `map` starts at the lidar's initial pose, not the floor (UNVERIFIED). Heights above the floor are computed from `base_link` plus the known mounting height. TODO(both): agree a floor-level frame (e.g. `base_footprint`) if one is needed.

---

## 7. Interface contract

Everything in this section is a shared commitment. Change it only by agreement, in a commit that touches only shared files, and log the change in section 10.

### 7.1 Topics

| Topic | Type | Publisher | Subscribers | QoS |
|---|---|---|---|---|
| `/reports` | `lite3_interfaces/Report` | perception | laptop, mission_nav | reliable, transient local, keep last 100 |
| `/reports/markers` | `visualization_msgs/MarkerArray` | perception | laptop (RViz) | reliable, transient local, keep last 1 |
| `/perception/hints` | `lite3_interfaces/Hint` | perception | mission_nav | reliable, volatile, keep last 10 |
| `/perception/attention` | `lite3_interfaces/AttentionRequest` | perception | mission_nav | reliable, transient local, keep last 20 |
| `/mission/state` | `lite3_interfaces/MissionState` | mission_nav | perception | reliable, transient local, keep last 1 |

Transient local lets a late or reconnecting subscriber (the laptop, a restarted node) receive the latest state and all past reports.

### 7.2 Messages

`Report.msg` (one confirmed finding; a later report with the same `id` updates it):

```
std_msgs/Header header        # frame_id "map"; stamp = time of the supporting observation
uint8 KIND_UNKNOWN=0
uint8 KIND_ROOM=1
uint8 KIND_SURVIVOR=2
uint8 KIND_QR=3
uint8 KIND_HAZARD=4
uint8 KIND_OBJECT=5
uint8 kind
uint32 id                     # unique per finding; reused for updates
uint32 linked_id              # e.g. QR report -> survivor id; 0 = none
string label                  # room type, hazard symbol, QR text, object name
geometry_msgs/Point position  # in map
float32 confidence            # 0..1
string evidence               # short human-readable justification
```

`Hint.msg` (navigation-relevant detection; not a report):

```
std_msgs/Header header        # frame_id "map"
uint8 KIND_UNKNOWN=0
uint8 KIND_CURTAIN=1
uint8 KIND_STAIRS=2
uint8 KIND_UNEVEN_TERRAIN=3
uint8 kind
geometry_msgs/Point position
float32 confidence            # 0..1
```

`AttentionRequest.msg` (perception asks mission_nav to move the robot; mission_nav may decline):

```
std_msgs/Header header
uint32 request_id
uint8 TYPE_UNKNOWN=0
uint8 TYPE_APPROACH=1         # e.g. QR code too far to decode
uint8 TYPE_SECOND_VIEW=2      # VLM unsure; view the target from another position
uint8 type
bool cancel                   # true: withdraw request_id
bool has_target
geometry_msgs/Point target    # in map, valid if has_target
string room_type              # optional context
uint8 priority                # higher = more important
builtin_interfaces/Time expires
string reason                 # human-readable, for logs
```

`MissionState.msg` (lets perception adapt its rates and ignore unusable frames):

```
std_msgs/Header header
uint8 STATE_UNKNOWN=0
uint8 STATE_EXPLORING=1
uint8 STATE_APPROACHING=2
uint8 STATE_ON_STAIRS=3
uint8 STATE_ON_TERRAIN=4
uint8 STATE_PUSHING_CURTAIN=5
uint8 STATE_FINISHING=6
uint8 STATE_PAUSED=7       # stopped: waiting to start, marshal stop (rule 12), or safety stop
uint8 STATE_MANUAL=8       # under manual teleoperation (rule 3)
uint8 state
```

### 7.3 Behavioural agreements

Starting values; tune in the practice arena.

| Item | Agreement |
|---|---|
| Request priority | APPROACH above SECOND_VIEW. Mission_nav may decline either |
| Request lifetime | Requests expire 30-60 s after issue; perception cancels requests it no longer needs |
| Detour budget | About 20 s per detour, total about a quarter of the expected run time; no detours on stairs or terrain |
| Room coverage | A room counts as explored only once the robot has entered it and the cameras have covered it (e.g. a turn on the spot inside). Mission_nav finds rooms itself by splitting its 2D map along the grid of walls. Perception does not need to send room boundaries for this. |
| Curtain hints | Mission_nav acts only on a hint under about 1 s old and only after its own geometric check |
| Stairs hints | Mission_nav stores each stairs hint as a candidate location, whatever its age, since stairs do not move. It approaches the candidate and starts crossing only after its own check with the ToF sensor and depth camera. While crossing, the mission state is ON_STAIRS: the robot tilts and shakes and SLAM mapping is paused, so camera frames and map positions are less reliable |
| Mission state | Published on every state change |

### 7.4 Mission YAML

`src/lite3_bringup/config/mission.yaml`, written once the tasks are released (at least 24 h before the run, assumed). Both sections read it; neither hard-codes task content.

```yaml
room_types: [kitchen, bedroom, living_room, bathroom, office, clinic]  # fixed list for prompts and parsing
hazard_symbols: [electrical, fire, toxic, radiation]                  # list given with the task
tasks:
  - id: first_aid
    text: "Find a location where first-aid equipment may be available"  # raw task text
    kind: room                  # room | survivor | hazard | object
    target_room_type: null      # if the task names one
    target_objects: [first_aid_kit, medical_station]
```

The example values are placeholders. Perception keeps its prompt templates in its own config, keyed by task `id`. TODO(mission_nav): add any fields mission_nav needs.

---

## 8. Technical conventions

These apply to both sections. Agent workflow rules (logging, commits, verification) are in `AGENTS.md`.

- **Units and axes:** SI units, REP 103. Angles in radians in messages.
- **Naming:** `snake_case` for packages, nodes, topics, parameters and files. Section topics are namespaced (`/perception/...`, `/mission/...`); the two report topics are top-level for the judges' display.
- **Parameters:** every threshold, rate, path and topic name is a ROS parameter loaded from the package's `config/` YAML. No magic numbers in node code.
- **Time:** use message header stamps for TF lookups and fusion, never the time of processing. Nodes honour `use_sim_time`.
- **QoS:** sensor subscriptions use the sensor-data profile unless there is a reason not to; contract topics use the QoS in section 7.1.
- **Failure handling:** every external dependency (VLM server, workstation, a missing camera) has a timeout and a defined fallback. A node never blocks its executor on network I/O.
- **Logging:** use the node logger; `INFO` for state changes and reports, `DEBUG` for per-frame detail.
- **Testing:** `pytest` unit tests for pure logic; behaviour tested against recorded bags and fake publishers (`ros2 topic pub`). Each section must run without the other.
- **Phases and gates:** each section's work is split into phases, defined in its section spec. A phase is done only when all its gate tests pass: AUTO tests run by the agent in a terminal, HUMAN tests run by the owner (robot, real server, visual checks). The workflow is in `AGENTS.md`.

---

## 9. Milestones

Proposed; TODO(both): agree dates. A milestone is reached when the gates of the section phases it depends on have passed.

| By | Milestone | Done when |
|---|---|---|
| 13 Nov | Skeleton | Workspace builds; `lite3_interfaces` builds; each section has a stub node exchanging the section 7 topics |
| 18 Nov | Sections work alone | Each section passes its own tests on bags or in simulation |
| 21 Nov | First integration | Full system runs end to end on the real robot in the lab |
| 23-26 Nov | Arena tuning | Practice arena: data collection, detector fine-tuning, threshold tuning, timing |
| 26 Nov | Freeze | Only bug fixes after this (cut-off time TBC by organisers) |
| 27 Nov | Competition | |

---

## 10. Open questions

| Question | Owner |
|---|---|
| Who handles the drone launch, and how is it triggered? | TODO(both) |
| Attempt duration, restart rules and allowed human intervention (TBC by organisers, p. 9) | both |
| Does a survivor inferred from a QR code (no picture detected) count under rule 13? Ask the coordinators | perception |
| Lite 3 motion command interface and posture/stairs mode access | mission_nav |
| Which source provides `odom`: `fast_lio`, leg odometry or a fusion of both | mission_nav |
| Side camera models, drivers and mounting positions | perception |
| ROS_DOMAIN_ID | both |
| How does mission_nav learn where the Drone Launch Area is? Options: (a) perception recognises it and sends a new hint kind; (b) the organisers give its location and it goes in `mission.yaml`; (c) mission_nav detects it itself. | TODO(both) |

---

## 11. Contract changelog

Newest first. One line per change to section 7: date, change, agreed by.

| Date | Change | Agreed by |
|---|---|---|
| 2026-11-14 | Items 1, 6, 7, 8 of the mission_nav proposals (MissionState PAUSED/MANUAL; room coverage; stairs hints; confirmations) | Anton; Luke |
| YYYY-MM-DD | Initial contract | Anton; Luke |
