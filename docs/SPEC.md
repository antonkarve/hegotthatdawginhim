# Lite 3 Search-and-Rescue Challenge: System Specification

Shared document. It defines what the whole system must do, the fixed constraints, who owns what, and the contract between the perception, mission_nav and launch_seq sections. Section internals live in the section specs:

- `docs/perception/SPEC_PERCEPTION.md` (owner: perception)
- `docs/mission_nav/SPEC_MISSION_NAV.md` (owner: mission_nav)
- `docs/launch_seq/SPEC_LAUNCH_SEQ.md` (owner: launch_seq)

Rules for this file:

- Where a section spec conflicts with this file on anything in the Interface contract (section 7), this file wins.
- Changes to this file are agreed by all owners before they are committed. Agents never edit it on their own initiative; they propose the change to their owner instead.
- `TODO(mission_nav)` and `TODO(launch_seq)` mark content that section's owner still has to supply. `TODO(both)` marks a decision still to be made jointly by the owners concerned. `UNVERIFIED` marks a fact not yet checked against hardware or official documentation.

---

## 1. Challenge summary

Source: `SUTD_Legged_Robot_Challenge_Booklet_2026_v5.1.pdf` (course booklet; page numbers in brackets), plus clarifications from the course coordinators marked **(coord.)**.

A DEEP Robotics Lite 3 quadruped starts in a Start Area inside a ground robot arena representing an earthquake-damaged shopping mall. It must explore autonomously, complete five scene-understanding mission tasks, traverse uneven terrain, stairs and curtains, and reach the final cell, which is also the Drone Launch Area. A drone is then launched towards a distant target (pp. 2-8).

### Arena

- A grid of cells. Adjacent cell centres are about 1.02 m apart (1.00 m wall sections plus 0.02 m posts) (p. 13).
- The layout need not fill a rectangle of the grid. Some grid positions may be left out; they are not part of the arena and cannot be entered (team, Anton, 17 Nov).
- Props in a scene cell (for example furniture) may leave no room for the robot at the cell centre (team, Anton, 17 Nov).
- One scene per cell, and each scene occupies exactly one cell. There are no multi-cell rooms **(coord., written, 15 Nov: "max one scene per cell / 1 cell per scene")**. The booklet still says "room" (pp. 3, 13; M03); we read a room as one cell.
- Props may be miniature or toy objects, printed graphics or simulated features, to be interpreted as the real-world object (p. 3).
- Curtains hang from about 1 m (p. 5) and sit on the interface between two cells **(coord.)**.
- Stairs are a one-cell obstacle; they never span two cells (team, Anton, 16 Nov).
- QR codes are 10 x 10 cm to 15 x 15 cm, on the left or right walls of rooms that contain survivors, never on generic walls such as corridors (p. 7).
- Hazard symbols come from a fixed list matching the hazard labels in section 1.3, with no distractor symbols **(coord., written, 15 Nov: "fixed hazard symbols, there will be a fixed list with fixed labels. we will update along the way but the current fixed list are in the 'label' key values in the reporting part of the booklet")**. The 10 example symbols on p. 6 are therefore not all in use.
- Two mirrored arenas run concurrently (p. 4). The layout changes on the morning of 27 Nov. Pre-mapping is not allowed (pp. 3, 15).

### Run

- About 6 minutes per run including the drone launch (tentative). Restarts are allowed but the timer keeps running (p. 4).
- The ground run is complete, and the time recorded, when the robot reaches the final cell (p. 8).
- During the run the team may only emergency-stop, take over manually, or manually stop the robot in the final cell. No parameters may be changed **(coord.)**.
- Mission tasks are given before the run. Teams may interpret and encode them in any way before the run; the raw text need not be used by the robot **(coord.)**. The tasks are fixed during the week of 16 Nov, and M01-M05 may still change **(coord.)**.

### 1.3 Task reporting (pp. 9-13)

Results go to the organisers' scoring server as HTTP POST requests with a JSON body, one request per task result.

- URL: `http://192.168.10.141:8001/task_report`, header `Content-Type: application/json`. Live since 16 Nov **(coord.)**.
- Group ID `group##_XXXX`, registered with the organisers and also used for every request to the course VLM server.
- Body keys: `group_id`, `task_id`, `task_type`, `scene_type`, `label`, `pos` (`[x, y]` or `null`), `message`. Unused strings are `""` and an unused `pos` is `null`.
- Response: JSON with `status` `accepted` or `rejected` (rejections carry a `reason`).
- **Practice mode (coord.):** assumed to end on 26 Nov, the day before the competition, with all practice submissions cleared before the competition. Until then the response says whether each evaluated field is true or false, checked against the example missions in the current booklet (p. 12), not against any arena layout. During the competition this feedback is not given. Exact field names UNVERIFIED.
- Only the latest valid submission per task counts. A valid submission is correctly formatted with permitted values, whether or not it is correct. Submissions after the run ends are ignored.

Fixed vocabularies (p. 11):

| Key | Values |
|---|---|
| `task_type` | object, hazard, survivor, qr |
| `scene_type` | kitchen, market, workshop, clinic, cleaning_room |
| `label` (objects) | medical_kit, hand_tools, food, water, utensils |
| `label` (hazards) | high_voltage, radioactive, chemical, biological, flammable |

The split of `label` into object and hazard lists is our reading of the booklet, which gives one list.

Tasks (example texts on p. 12; final texts TBC):

| Task | `task_type` | Evaluated fields | Points |
|---|---|---|---|
| M01 | object | label, scene_type, pos | 10 |
| M02 | hazard | label, scene_type, pos | 10 |
| M03 | survivor (first) | scene_type, pos | 10 |
| M04 | qr | message | 5 |
| M05 | survivor (second) | scene_type, pos | 10 |

For M01, M02, M03 and M05: 5 points for the correct identification, and 5 for the location, which only counts if the identification is correct (p. 13).

### 1.4 Arena coordinates (pp. 13-14)

- Origin (0, 0) at the centre of the robot's start cell. +X along the robot's designated initial forward direction, +Y to its left.
- `pos` is the centre of the cell containing the scene, object, hazard or survivor.
- A position is correct if it lies within 0.5 m of the true cell centre on both X and Y.
- Both arenas use the same start-pose convention although their layouts are mirrored.

### Rules that constrain the design (p. 15)

| Rule | Requirement |
|---|---|
| 3 | Manual teleoperation past an obstacle is allowed, but that obstacle scores nothing. Switching needs the Captain and the Marshal |
| 6 | Pre-mapping is not allowed; autonomous exploration during the attempt is compulsory |
| 9-10 | Stay in the arena; avoid striking walls, props, people or equipment. Major collisions are penalised |
| 11-12 | Safe gait selection, stop and recovery behaviour on difficult terrain; stop immediately on marshal instruction |
| 13 | Report a room, object, survivor or hazard only when sensor observations support it |
| 14 | Recover gracefully if the scene-understanding service is slow or returns an unusable answer |

Design guidance (p. 17): trigger scene-understanding queries from sensor data, not every frame; treat their outputs as uncertain and cross-check them; expect retries and timeouts.

### Scoring (p. 16, marked TBC by the organisers)

| Task | Points | Section |
|---|---|---|
| Uneven-terrain cell, each (4) | 5 (20 total) | mission_nav (perception supplies hints) |
| Cross the stairs | 20 | mission_nav (perception supplies hints) |
| Pass through the movable obstacle | 15 | mission_nav (perception supplies curtain hints) |
| M01-M05 | 45 total | perception |
| Autonomously stop within the final cell | 10 | mission_nav |
| Drone component | 50 | launch_seq aligns the robot; the drone is flown remotely by the team |
| Fastest / 2nd / 3rd completion | +20 / +10 / +5 | both |
| Autonomous repositioning and orientation with successful launch | +10 | launch_seq (mission_nav stops in and faces out of the final cell first) |
| Drone kept mounted until launch | +10 | mission_nav |
| Drone bullseye (TBC) | +20 | launch_seq (alignment); team (remote flight) |
| Each manual recovery or major collision | -10 | mission_nav |

### Schedule (p. 17)

| Date | Activity |
|---|---|
| 23-26 Nov 2026 | Practice arena and preparation area available |
| 27 Nov 2026, 09:00-11:30 | Preliminary rounds |
| 27 Nov 2026, 13:00-14:00 | Final round, top four teams (tentative) |

---

## 2. Objectives and priorities

In priority order:

1. **Complete the run autonomously**: start to final cell without manual intervention.
2. **Score M01-M05 without wrong submissions**: every submission supported by sensor evidence (rule 13).
3. **Avoid major collisions.**
4. **Be fast**: time spent stopped or detouring costs against the completion bonus.

Engineering principles that follow:

- **Fail safe and degrade gracefully.** If a component (a VLM backend, a camera, the workstation) is unavailable, the robot keeps exploring and completes the run; it submits less rather than submitting wrongly.
- **Submit early, update later.** Only the latest valid submission per task counts and late ones are ignored, so a result goes out as soon as it is good enough and is replaced only on stronger evidence.
- **Nothing layout-specific in code or config.** The layout changes on the morning of the run; everything is discovered at runtime.
- **Competition data in YAML.** Vocabularies, task targets and server addresses are configuration, so organiser changes are edits, not code changes.
- **Loose coupling.** Each section runs and is tested without the others, against recorded bags or fake messages.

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
| Lidar | Livox, via `livox_ros_driver2`: `/livox/lidar` (`livox_ros_driver2/CustomMsg`), `/livox/points` (`sensor_msgs/PointCloud2`, fields x y z t intensity tag line, about 19 900 points at about 10 Hz), `/livox/imu` (`sensor_msgs/Imu`, about 190 Hz live on the NUC, verified P1 H2 2026-11-18; about 26 Hz in the 2026-11-11 bag); all in frame `livox_frame` (verified, bag 2026-11-11) | Livox Mid-360, per the team architecture deck; confirm on the robot (UNVERIFIED). Published field of view: 360 degrees horizontal, -7 to +52 degrees vertical ([Livox spec](https://www.livoxtech.com/mid-360s/specs)). |
| Front camera | Orbbec Gemini 335 (RGB + stereo depth): `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/points`. Read-only consumers: perception, mission_nav, and launch_seq (colour only, during STATE_LAUNCH_ALIGN) | Colour HFOV 69.6 deg at 640 x 480 (from `camera_info`, bag 2026-11-11; the earlier 90 deg team figure may refer to a wider 16:9 mode, UNVERIFIED). Depth is not registered to colour by default; aligned-depth option UNVERIFIED |
| Side cameras | Two DECXIN USB 3.0 5MP global-shutter modules (OmniVision OG05B10, UVC), left and right, 110 deg horizontal FOV (team figure). In the container as `/dev/camera1` and `/dev/camera2`, mapped by physical USB port; driver `v4l2_camera` (`usb_cam` does not work in the container): `/cam_left/image_raw`, `/cam_right/image_raw` and their `camera_info` | Verified on the robot 2026-11-17. Left/right port assignment, mounts and calibration TODO(perception). Details in `docs/perception/SPEC_PERCEPTION.md` section 5 |
| USB webcam | UGREEN, `/image_raw` | Spare |
| ToF sensor | ST VL53L7CX: 8 x 8 distance zones, 60 x 60 degree field of view, range up to 3.5 m. Mounted on the front of the robot, angled downward. Read by an ESP32 dev kit over I2C; the ESP32 connects to the onboard computer by USB | Planned. Owner: mission_nav. Driver node, topic name and exact mount TODO(mission_nav) |
| Robot topics | `/leg_odom` (`geometry_msgs/PoseWithCovarianceStamped`, frame `odom`), `/leg_odom2` (`nav_msgs/Odometry`, empty `frame_id`), `/imu/data` (`sensor_msgs/Imu`, frame `base_link`), `/joint_states` (`sensor_msgs/JointState`, 12 joints, empty `frame_id`), `/us_publisher/ultrasound_distance` (`std_msgs/Float64`), `/tf`, `/tf_static` (`tf2_msgs/TFMessage`); all about 26 Hz | Types and frames verified from bag `lite3_20261111_113754` (2026-11-11). That bag was hand-carried, so `/tf` had no messages and odometry did not move; behaviour while walking is unverified |
| Motion command interface | DEEP Robotics Lite 3 ROS bridge over UDP, per the team architecture deck. Assumed to provide a built-in stair-climbing gait that can be selected by command. Both UNVERIFIED; mission_nav checks them on the robot. | |
| Extra compute | Lab workstation, about 4 GB RAM and 4 GB GPU VRAM, same ROS 2 domain over RI_network | Depends on the network; development use and emergency offload only |

### Network and services

| Service | Address | Reached via | Notes |
|---|---|---|---|
| Scoring server | `http://192.168.10.141:8001/task_report` | RI_network LAN | Live in practice mode since 16 Nov **(coord.)**. Health: `GET /health` on port 8001 (response format UNVERIFIED). Used only by the perception `scoring_client` node |
| Course VLM server | `http://192.168.10.141:8000` (health: `GET /health`) | RI_network LAN | gpt-6.1-terra; needs internet itself **(coord.)**. One query at a time per group; images at most 1024 x 768; about 3-4 s per query (Session 6 lab handout) |
| Cloud VLM | Gemini (`gemini-3.1-flash-lite`, chosen in perception P4, 2026-11-21) | Internet | Allowed again for scene detection (all owners, 2026-11-27; banned 2026-11-26 to 2026-11-27). API key from an environment variable, never committed |

- **RI_network** has internet access and carries the LAN services above. If the LAN fails, nothing can be scored.
- **ROS_DOMAIN_ID**: 9 (agreed 2026-11-17). Other teams share RI_network, so use it on the robot, workstation and laptop.
- **Debug display**: Anton's laptop subscribes to `/reports`, `/reports/markers` and `/perception/alerts` over RI_network. It is for the team only; scoring is done by the server.

### Arena (team observations and assumptions)

- Wooden construction; walls 0.55 m tall (Anton, 2026-11-24; earlier 0.35-0.5 m), so people outside the arena are visible over them.
- Staircase of steel checker plate. Uneven-terrain cells and hanging curtains present.
- Daytime indoor lighting at SUTD Campus Centre.
- Final arena dimensions TBC by organisers (p. 17).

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
    launch_seq/SPEC_LAUNCH_SEQ.md       launch_seq
    launch_seq/HISTORY_LAUNCH_SEQ.md    launch_seq
    launch_seq/plans/                   launch_seq   phase plans
  src/
    lite3_interfaces/                   shared   cross-section msgs (section 7)
    lite3_bringup/                      shared   URDF/xacro, top-level launch, config/arena.yaml
    perception/                         perception
      CLAUDE.md
      lite3_perception/                 ament_python: perception nodes, config/competition.yaml
      lite3_perception_interfaces/      ament_cmake: perception-internal msgs
    mission_nav/                        mission_nav
      CLAUDE.md
      TODO(mission_nav): packages
    launch_seq/                         launch_seq
      CLAUDE.md
      lite3_launch_seq/                 ament_python: launch alignment nodes, models/*_openvino/
```

| Section | Paths | Owner |
|---|---|---|
| perception | `src/perception/`, `docs/perception/` | Anton |
| mission_nav | `src/mission_nav/`, `docs/mission_nav/` | Luke |
| launch_seq | `src/launch_seq/`, `docs/launch_seq/` | WS |
| shared | everything else | all owners |

- Interface types used by only one section live in that section's own interface package, so changing them never touches shared paths. Only types that cross the boundary go in `lite3_interfaces`.
- Competition data (vocabularies, task targets, server addresses, group ID) lives in perception's `config/competition.yaml`, so it can be edited before the run without a shared commit. Mission_nav reads nothing from it.
- Ownership is enforced locally by `.githooks/pre-commit`: commits touching another section are rejected, and commits touching shared paths need an explicit override. Setup is in `README.md`; agent rules are in `AGENTS.md`.

---

## 5. Architecture

### Ownership principle

Perception decides **what is in each cell and what to submit**. Mission_nav decides **where the robot goes and when**, and owns the path from velocity commands to the robot. Launch_seq decides **which way the robot points for the drone launch**, once mission_nav has handed over in the final cell. Each section runs on its own; they meet only at the interfaces in section 7.

| Perception | Mission_nav | Launch_seq |
|---|---|---|
| Object detection on the front and side cameras | Localisation and mapping (SLAM) | Detecting the drone target in the front colour image |
| Locating detections in the `arena` frame and assigning them to cells | Exploration: choosing which cell to visit next | Rotating the robot on the spot (yaw only) until the target's centroid is at the image centre |
| Per-cell scene queries to the course and cloud VLMs | Path planning and motion control (Nav2 or equivalent) | Reporting that alignment is done (`/launch_seq/status`) |
| QR decoding | Stairs, uneven terrain and curtain push-through behaviours | |
| Building the per-cell map, choosing results for M01-M05 | Deciding which perception requests to act on | |
| Submitting results to the scoring server | Stopping in the final cell, facing its opening, handing over (STATE_LAUNCH_ALIGN) | |
| | Velocity mux and locomotion manager: the only path to the robot, including launch_seq's commands | |

The drone itself is launched remotely by the team, not by software in this repository.

### Data flow

```
 cameras + lidar ──> [perception] ──HTTP──> scoring server (LAN)
                       │  │  ^  └──HTTP──> course VLM (LAN), cloud VLM (internet)
                       │  │  │
                       │  │  └── /mission/state
     /perception/hints │  │
 /perception/attention v  └──> /reports, /reports/markers, /perception/alerts ──> laptop (debug)
                   [mission_nav] ──> robot motion commands (through its velocity mux)
                       ^   │    ^
 lidar + leg odom + IMU┘   │    │ /launch_seq/cmd_vel (yaw only, in STATE_LAUNCH_ALIGN)
            /mission/state │    │
                           v    │
                      [launch_seq] <── front colour camera
                        └──> /launch_seq/status ──> mission_nav, laptop

 SLAM publishes map->odom TF; map->arena is static (section 6)
```

Node-level design is in each section spec.

---

## 6. Frames and TF

Conventions follow REP 103 (units, axes) and REP 105 (coordinate frames).

| Frame | Meaning | Published by |
|---|---|---|
| `arena` | Organiser coordinate frame (section 1.4): origin at the start-cell centre on the floor, +X initial forward, +Y left, +Z up. All submissions, reports and hints use it | mission_nav: static transform `map -> arena` (section 6.1) |
| `map` | SLAM map frame; origin at the SLAM start pose | mission_nav (slam_toolbox `online_async`) |
| `odom` | Continuous odometry frame | TODO(mission_nav): `fast_lio` or leg odometry |
| `base_footprint` | Robot footprint: gravity-aligned, z = 0 at floor level; slam_toolbox's `base_frame` | mission_nav `odom_bridge` |
| `base_link` | Robot body | URDF via `robot_state_publisher` |
| `livox_frame` | Livox frame (verified, bag 2026-11-11); `base_link -> livox_frame` in `/tf_static` is [0.187, 0, 0.125] m, pitched about 15 deg down (measured or driver default: UNVERIFIED) | `/tf_static` on the robot; TODO(mission_nav): keep or move into the URDF |
| `tof_link` (name to be confirmed) | ToF sensor, front of the robot, angled down | URDF in `lite3_bringup`; mount supplied by mission_nav |
| front camera frames | Orbbec driver frames: `camera_link`, `camera_color_frame`, `camera_color_optical_frame`, `camera_depth_frame`, `camera_depth_optical_frame` (verified, bag 2026-11-11). `base_link -> camera_link` in `/tf_static` is [0.252, -0.001, 0.074] m, pitched about 20 deg down (measured or driver default: UNVERIFIED) | `orbbec_camera` driver and robot `/tf_static` |
| `cam_left`, `cam_right` | Side camera mounts (`base_link -> cam_<side>`) | perception `static_frames` node, from `lite3_perception/config/calibration/extrinsics.yaml` (section 6.3) |
| `cam_left_optical_frame`, `cam_right_optical_frame` | Side camera images, optical convention (z forward, x right, y down) | perception `static_frames` node (section 6.3) |

### 6.1 The arena frame

- Assumption: the operator places the robot on the organiser-marked start pose (start-cell centre, designated forward direction) before SLAM starts. Booklet p. 13: teams "initialize their robot's localization system using the marked starting position and orientation". Every cell index depends on this.
- Mission_nav localises with slam_toolbox `online_async`, `base_frame: base_footprint`. `base_footprint` comes from mission_nav's `odom_bridge` and is gravity-aligned with z = 0 at floor level.
- At startup, with the robot stationary, a node looks up `map -> base_footprint` once and publishes it as the static `map -> arena`, keeping yaw only: roll, pitch and z are zero, so `arena` z = 0 is the floor.
- Owner: mission_nav (agreed 2026-11-17).

### 6.2 Cells

- Shared constants in `src/lite3_bringup/config/arena.yaml`: `cell_pitch_m: 1.02`.
- Cell (i, j) has its centre at (i · 1.02, j · 1.02) in `arena`. The start cell is (0, 0).
- A point's cell is (round(x / 1.02), round(y / 1.02)). Boundaries lie at (k + 0.5) · 1.02.
- The grid is a coordinate system. A cell index says where a cell would be, not that it is part of the layout or that its centre is free (section 1).

### 6.3 Other

- **Static TF sources:**
  - **Side cameras:** perception publishes the side-camera frames (`cam_left`, `cam_right` and their optical frames) from `lite3_perception/config/calibration/extrinsics.yaml`, with its `static_frames` node, started by `side_cameras.launch.py`. No other source may publish them. (Agreed Anton, Luke, 2026-11-19; `lite3_bringup` has no URDF yet.)
  - **Robot frames:** `base_link -> livox_frame` and the Orbbec frames come from the robot's own `/tf_static`.
  - **Mission_nav's frames:** mission_nav publishes its own frames, and must not duplicate any of the above.
- The Lite 3 already publishes `/tf` and `/tf_static`. TODO(mission_nav): record its existing tree (`ros2 run tf2_tools view_frames`) so the URDF does not duplicate frames.

---

## 7. Interface contract

Everything in this section is a shared commitment. Change it only by agreement, in a commit that touches only shared files, and log the change in section 11.

### 7.1 Topics

| Topic | Type | Publisher | Subscribers | QoS |
|---|---|---|---|---|
| `/reports` | `lite3_interfaces/Report` | perception | laptop; mission_nav optional | reliable, transient local, keep last 20 |
| `/reports/markers` | `visualization_msgs/MarkerArray` | perception | laptop (RViz) | reliable, transient local, keep last 1 |
| `/perception/alerts` | `std_msgs/String` | perception | laptop | reliable, transient local, keep last 20 |
| `/perception/hints` | `lite3_interfaces/Hint` | perception | mission_nav | reliable, volatile, keep last 10 |
| `/perception/attention` | `lite3_interfaces/AttentionRequest` | perception | mission_nav | reliable, transient local, keep last 20 |
| `/mission/state` | `lite3_interfaces/MissionState` | mission_nav | perception, launch_seq | reliable, transient local, keep last 1 |
| `/mission/start` | `std_msgs/Header` | mission_nav | perception, laptop | reliable, transient local, keep last 1 |
| `/launch_seq/cmd_vel` | `geometry_msgs/Twist` | launch_seq | mission_nav (velocity mux input) | reliable, volatile, keep last 1 |
| `/launch_seq/status` | `lite3_interfaces/LaunchStatus` | launch_seq | mission_nav, laptop | reliable, transient local, keep last 1 |

Transient local lets a late or reconnecting subscriber (the laptop, a restarted node) receive the latest state.

### 7.2 Messages

`Report.msg` (the current state of one task; a newer message with the same `task_id` replaces it):

```
std_msgs/Header header        # frame_id "arena"
string task_id                # e.g. M01
string task_type              # object | hazard | survivor | qr
string scene_type             # "" if unused or unknown
string label                  # "" if unused
bool has_cell
int32 cell_x
int32 cell_y
geometry_msgs/Point position  # cell centre in arena, valid if has_cell
string message                # QR text, "" if unused
float32 score                 # evidence score of the current hypothesis
uint8 STATUS_NONE=0           # nothing found yet
uint8 STATUS_PENDING=1        # queued or being sent
uint8 STATUS_ACCEPTED=2
uint8 STATUS_REJECTED=3       # server rejected the payload
uint8 STATUS_FAILING=4        # timeouts or network errors, still retrying
uint8 STATUS_INVALID=5        # failed our own vocabulary check, not sent
uint8 STATUS_DRY_RUN=6        # logged, not sent
uint8 status
string detail                 # rejection reason or error, "" otherwise
```

`Hint.msg` (navigation-relevant detection; not a submission):

```
std_msgs/Header header        # frame_id "arena"; stamp = time of the camera frame the detection came from
uint32 hint_id                # stable per physical feature; repeated hints for the same feature reuse it
uint8 KIND_UNKNOWN=0
uint8 KIND_CURTAIN=1
uint8 KIND_STAIRS=2
uint8 KIND_UNEVEN_TERRAIN=3
uint8 KIND_SLOTS=4            # slots obstacle; cells and position as terrain
uint8 KIND_FINAL_BOUNDARY=5   # red tape across the final cell's opening
uint8 kind
int32 near_cell_x             # stairs, terrain, slots: the cell itself
int32 near_cell_y             # curtain: the cell on the robot's side; final boundary: the final cell
int32 far_cell_x              # stairs, terrain, slots: same as near
int32 far_cell_y              # curtain: the adjacent cell beyond it; final boundary: the cell outside the opening
geometry_msgs/Point position  # stairs: nearest observed point where the stairs meet the floor (approximate); terrain, slots: cell centre; curtain: shared boundary midpoint; final boundary: measured tape midpoint (not snapped to the grid)
float32 confidence            # 0..1
```

For a curtain and a final boundary, near and far always differ by exactly 1 in exactly one index. Stairs, terrain and slots occupy one cell, so for them near and far are that cell. A hint is republished while its feature is in view, but its stamp stays the time of the newest camera frame that saw the feature, so its age means what the curtain rule (section 7.3) needs.

`AttentionRequest.msg` (perception asks mission_nav to move the robot; mission_nav may decline):

```
std_msgs/Header header        # frame_id "arena"
uint32 request_id
uint8 TYPE_UNKNOWN=0
uint8 TYPE_APPROACH=1         # e.g. QR code seen but too small to decode
uint8 TYPE_SECOND_VIEW=2      # cell still unresolved; view it again
uint8 type
bool cancel                   # true: withdraw request_id
bool has_target
int32 cell_x                  # target cell, valid if has_target
int32 cell_y
bool has_point
geometry_msgs/Point point     # in arena, valid if has_point; e.g. the QR code's location on the wall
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
uint8 STATE_FINISHING=6       # heading to or in the final cell
uint8 STATE_PAUSED=7          # stopped: waiting to start, marshal stop (rule 12), or safety stop
uint8 STATE_MANUAL=8          # under manual teleoperation (rule 3)
uint8 STATE_LAUNCH_ALIGN=9    # stopped in the final cell; launch_seq controls yaw (SPEC 7.3)
uint8 state
```

`LaunchStatus.msg` (launch_seq tells mission_nav and the team when the robot is aligned for the drone launch):

```
std_msgs/Header header        # stamp: camera frame time of the latest detection, or now if none
uint8 STATUS_IDLE=0           # mission state is not LAUNCH_ALIGN; launch_seq sends no commands
uint8 STATUS_SEARCHING=1      # in LAUNCH_ALIGN, target not detected
uint8 STATUS_ALIGNING=2       # in LAUNCH_ALIGN, target detected, rotating to centre it
uint8 STATUS_ALIGNED=3        # target centred within tolerance; robot held still; ready to launch
uint8 STATUS_FAILED=4         # timeout, yaw limit reached or fault; robot held still (see reason)
uint8 status
float32 error_px              # target centroid x minus image centre x, front colour image; positive: target right of centre; NaN if no target
float32 confidence            # detector confidence of the target, 0-1; 0 if no target
string reason                 # human-readable, for logs and the laptop
```

`MissionState` and the previous `AttentionRequest` were confirmed by mission_nav on 2026-11-14. The cell-based `Hint` and `AttentionRequest` include the changes from mission_nav's review of 2026-11-16 (`hint_id`, frame-time stamps, stairs floor point, optional target point); agreed by Luke on 2026-11-17.

### 7.3 Behavioural agreements

Starting values; tune in the practice arena. Rows were confirmed by mission_nav on 2026-11-14 or proposed in its review of 2026-11-16; the 2026-11-16 changes (cell coverage, hint identity, final cell, mission state) were agreed by Luke on 2026-11-17.

| Item | Agreement |
|---|---|
| Cell coverage | Exploration visits every cell of the arena that the robot can enter, not only the cells needed for the route, including cells behind the curtain, uneven-terrain cells and cells beyond the stairs. In each cell it gets as close to the centre as free space allows: within about 0.25 m where the centre is free; otherwise the free point nearest the centre inside the cell, since props may block the centre (section 1). Not every grid position is a cell: mission_nav decides from its 2D map and the cell grid (section 6.2) which cells exist and can be entered, and never requires reaching a grid position outside the layout or a blocked centre. No turn on the spot by default: the front (about 70 deg) and side cameras (110 deg each) cover about 290 deg, and perception sends SECOND_VIEW for a cell it cannot resolve. Perception queries each cell at the robot's closest approach to its centre on a pass through the cell. Perception sends no cell or room boundaries |
| Request priority | APPROACH above SECOND_VIEW. Mission_nav may decline either |
| Request lifetime | Requests expire 30-60 s after issue; perception cancels requests it no longer needs |
| Detour budget | About 20 s per detour, total about a quarter of the expected run time; no detours on stairs or terrain. The run is about 6 minutes |
| Curtain hints | Mission_nav acts only on a hint under about 1 s old (age from its `header.stamp`, the camera frame time) and only after its own geometric check |
| Hint identity | Perception gives each physical feature (staircase, curtain, terrain cell) a stable `hint_id`, and repeated hints for that feature reuse it. Mission_nav merges hints by `hint_id` |
| Stairs hints | Mission_nav stores each stairs hint as a candidate location, whatever its age, since stairs do not move. `position` is the nearest observed point where the stairs meet the floor (approximate), for lining up on the first step. It approaches the candidate and starts crossing only after its own check with the ToF sensor and depth camera. While crossing, the mission state is ON_STAIRS: the robot tilts and shakes and SLAM mapping is paused, so camera frames and map positions are less reliable |
| Mission start | Mission control publishes one `/mission/start` at the first accepted start of the run (`/mission_nav/start`, `rr go`), its `header.stamp` the start time; `frame_id` is empty. A start after a stop or a manual takeover does not publish it again: it is the same run. A restarted mission_nav stack (a new attempt) publishes it again at its first start. Perception collects and reports nothing before it; it also starts the run clock for perception's final-submission deadline. If the message is lost, perception takes the first mission state outside UNKNOWN, PAUSED and MANUAL as the start. Owner: mission_nav |
| Mission state | Published on every state change. FINISHING is entered before the robot reaches the final cell, so perception can flush submissions while the run is still live. Depends on mission_nav knowing the final cell (section 10); otherwise FINISHING is entered on arrival |
| Slots hints | As terrain hints, with their own kind (`KIND_SLOTS`), so mission_nav may use a slots-specific gait. The mission state while crossing is ON_TERRAIN (no new state) |
| Final boundary hints | Perception publishes `KIND_FINAL_BOUNDARY` when it sees the red tape across the final cell's opening (found by colour and a line fit, not the detector). `near` is the final cell; `far` is the cell beyond the opening. `position` is the tape midpoint as measured, not snapped to the grid: it shares the robot's own pose error, so mission_nav stops a fixed distance short of it along the approach and never crosses it. The tape does not move, so mission_nav stores the hint whatever its age, as for stairs. Late in a run the map can be off by up to half a cell (walk B, 23 Nov: about 0.23 m in x and 0.47 m in y at the end), so the cells may be one off while `position` stays right relative to the robot. The first hint is expected about one cell before the tape (UNVERIFIED until a recording of the competition-format tape) |
| Final cell | Exploration ends at the final cell and does not pass through its opening (p. 8; rule 9). The final cell is the near cell of the final boundary hint; the layout changes before the run, so it is not configured. Owner: mission_nav |
| Launch handover | Mission_nav enters STATE_LAUNCH_ALIGN only on the operator command (row "Manual entry to launch alignment"), never by itself on arrival: the team has setup to do between finishing and alignment (agreed Anton, Luke, WS, 2026-11-26). After an autonomous arrival the robot stops in the final cell, turns to face the opening (or skips the turn) and waits in STATE_FINISHING with the lock set. Mission_nav keeps running in STATE_LAUNCH_ALIGN: its mux is the only path for launch_seq's commands. In that state mission_nav sends no Nav2 goals and starts no behaviours, and its velocity mux passes `/launch_seq/cmd_vel` to the robot, below teleop and the safety stop; in every other state the mux ignores that input. Mission_nav leaves the state only on teleop, a safety or marshal stop, or an operator command; launch_seq then reports STATUS_IDLE and stops publishing. Perception keeps running throughout and treats STATE_LAUNCH_ALIGN as STATE_FINISHING, since it may still be flushing submissions. Owner of the alignment: launch_seq; owner of the handover and the mux: mission_nav |
| Manual entry to launch alignment | Mission_nav provides an operator command that enters STATE_LAUNCH_ALIGN from STATE_FINISHING once the robot has stopped in the final cell (the normal path, row "Launch handover"), and from STATE_MANUAL or STATE_PAUSED, for when the robot reached the final cell by teleoperation. Refused in other states. The mechanism (service or topic) is mission_nav's choice, documented in its spec |
| Operator finish | Mission_nav provides an operator command that stops the robot where it is and enters STATE_FINISHING with the run ended (lock set), from STATE_EXPLORING, STATE_APPROACHING, STATE_FINISHING, STATE_MANUAL or STATE_PAUSED, but not during a stairs, terrain or curtain crossing nor in STATE_LAUNCH_ALIGN. It is for rule 3's "manually stop the robot in the final cell"; whether the robot is in the final cell is the team's call. Launch alignment then waits for the operator's command, as after an autonomous arrival. The mechanism is mission_nav's choice, documented in its spec |
| Launch commands | Launch_seq sets only `angular.z`; all other fields are zero, and mission_nav's mux path zeroes them anyway. It never commands translation, so the robot turns on the spot and stays inside the final cell. Starting values: `angular.z` at most 0.3 rad/s in magnitude; published at 10 Hz or more while commanding, with a mux input timeout of about 0.5 s so the robot stops if launch_seq stops; total yaw change at most 60 deg either way from the heading at entry (the robot faces the opening at entry and the target is beyond it); zero velocity whenever the target is not detected; at most 30 s in SEARCHING or ALIGNING before FAILED. Launch_seq does not switch gaits or robot modes; the locomotion manager keeps the gait the robot stopped in |
| Alignment done | Launch_seq publishes STATUS_ALIGNED once the absolute `error_px` has stayed within its tolerance for its hold time (both launch_seq parameters), then publishes zero velocity and stops commanding. It does not re-align unless the mission state leaves and re-enters STATE_LAUNCH_ALIGN. `/launch_seq/status` is published on every change and at 1 Hz or more while in STATE_LAUNCH_ALIGN. The team reads STATUS_ALIGNED on the laptop and launches the drone remotely; no software in this repository triggers the launch |

---

## 8. Technical conventions

These apply to all sections. Agent workflow rules (logging, commits, verification) are in `AGENTS.md`.

- **Units and axes:** SI units, REP 103. Angles in radians in messages.
- **Naming:** `snake_case` for packages, nodes, topics, parameters and files. Section topics are namespaced (`/perception/...`, `/mission/...`, `/launch_seq/...`); `/reports` and `/reports/markers` are top-level for the debug display.
- **Parameters:** every threshold, rate, path and topic name is a ROS parameter loaded from the package's `config/` YAML. No magic numbers in node code.
- **Time:** use message header stamps for TF lookups and fusion, never the time of processing. Nodes honour `use_sim_time`.
- **QoS:** sensor subscriptions use the sensor-data profile unless there is a reason not to; contract topics use the QoS in section 7.1.
- **Failure handling:** every external dependency (VLM backends, scoring server, workstation, a missing camera) has a timeout and a defined fallback. A node never blocks its executor on network I/O.
- **Secrets:** API keys come from environment variables, never from committed files, and are never logged.
- **Logging:** use the node logger; `INFO` for state changes and submissions, `DEBUG` for per-frame detail.
- **Testing:** `pytest` unit tests for pure logic; behaviour tested against recorded bags and fake publishers (`ros2 topic pub`). Each section must run without the others.
- **Phases and gates:** each section's work is split into phases, defined in its section spec. A phase is done only when all its gate tests pass: AUTO tests run by the agent in a terminal, HUMAN tests run by the owner (robot, real server, visual checks). The workflow is in `AGENTS.md`.

---

## 9. Milestones

Proposed; TODO(both): agree dates. A milestone is reached when the gates of the section phases it depends on have passed.

| By | Milestone | Done when |
|---|---|---|
| 17 Nov | Skeleton | Workspace builds; `lite3_interfaces` builds; each section has a stub node exchanging the section 7 topics |
| 19 Nov | Sections work alone | Each section passes its own tests on bags or in simulation |
| 21 Nov | First integration | Full system runs end to end on the real robot in the lab, including the `arena` frame |
| 23-26 Nov | Arena tuning | Practice arena: data collection, detector fine-tuning, threshold tuning, timing |
| 26 Nov | Freeze | Only bug fixes and `competition.yaml` edits after this (cut-off time TBC by organisers) |
| 27 Nov | Competition | |

---

## 10. Open questions

| Question | Owner |
|---|---|
| Do submissions close when the robot reaches the final cell, or at the end of the 6-minute run? Booklet p. 13: "Submissions received after the competition run ends will not be considered"; p. 8: the ground run "is officially completed once your robot reaches the final cell". Proposed mechanism if they close on arrival (not yet in the contract): perception publishes a latched `/perception/ready_to_finish` (`std_msgs/Bool`, true once its final submissions have been answered or have failed), and mission_nav waits for it before entering the final cell, with a timeout of about 5 s so a perception fault cannot block completion | Anton (coordinators); mechanism: both |
| Can a survivor be submitted from a QR code plus its room alone, without the picture being detected (rule 13)? | Anton (coordinators) |
| Exact response format: practice-mode true/false fields, and whether a rejection is HTTP 200 with `"status": "rejected"` or a 4xx code | Anton (test now in practice mode) |
| Group ID chosen and registered | Anton |
| May the robot turn for the launch as soon as it stops in the final cell, or only after the organisers' "reached this last cell" message (p. 8; mission_nav spec, arrival and launch)? Entry is by the operator command only (section 7.3, 2026-11-26), so the team presses it after the organisers' message if one is required | Anton (coordinators) |
| Who writes and launches the `map -> arena` node (section 6.1)? Mission_nav (agreed 2026-11-17); remove this row once the node exists | mission_nav |
| Lite 3 motion command interface and posture/stairs mode access | mission_nav |
| Which source provides `odom`: `fast_lio`, leg odometry or a fusion of both | mission_nav |
| Side camera mounting positions and left/right port assignment (models and driver settled 2026-11-17) | perception |
| What is the message the robot receives that it "has reached this last cell" (p. 8), after which the repositioning bonus applies, and how is it delivered (marshal, scoring server, other)? | Anton (coordinators) |

---

## 11. Contract changelog

Newest first. One line per change to section 7: date, change, agreed by.

| Date | Change | Agreed by |
|---|---|---|
| 2026-11-26 | Operator-finish row: an operator command stops the robot where it is and ends the run in STATE_FINISHING (lock set), not mid-crossing nor in STATE_LAUNCH_ALIGN (perception proposal 2026-11-26 section 5; built as `/mission_nav/finish`) | Anton; Luke; WS |
| 2026-11-26 | STATE_LAUNCH_ALIGN only by the operator command `/mission_nav/launch_align`, not on arrival; section 10 launch timing question updated. Manual entry to launch alignment also from STATE_FINISHING once stopped in the final cell, where the handover row has the robot wait (mission control accepts it there; launch_seq note, 2026-11-26) | Anton; Luke; WS |
| 2026-11-26 | Topic `/mission/start` (`std_msgs/Header`, latched, once per run at the first accepted start, stamp = start time; already published by mission control since 2026-11-23) and the mission-start row: perception reports nothing before it | Anton; Luke |
| 2026-11-25 | Third section, launch_seq, owns the drone-launch alignment. `MissionState` gains `STATE_LAUNCH_ALIGN`; new `LaunchStatus` message; topics `/launch_seq/cmd_vel` (yaw-only input to mission_nav's velocity mux) and `/launch_seq/status`; launch handover, manual entry, launch command and alignment-done rows. The drone is launched remotely by the team; the open question on who handles the launch is replaced by one on when the robot may turn | Anton; Luke |
| 2026-11-25 | `Hint` gains `KIND_SLOTS` and `KIND_FINAL_BOUNDARY`; slots-hint and final-boundary-hint rows; the final cell comes from the red tape (final boundary hint), replacing the open question on finding the Drone Launch Area | Anton; Luke |
| 2026-11-17 | Cell coverage: not every grid position is a cell, and props may block a cell centre. Exploration gets as close to each centre as free space allows; perception queries at the closest approach. Arena (section 1) and cells (6.2) notes added | Anton; Luke |
| 2026-11-16 | Booklet v5.1: `arena` frame and cells; `Report` becomes per-task status for the debug display; `Hint` and `AttentionRequest` use cells; `/perception/alerts` added; shared `mission.yaml` replaced by perception's `competition.yaml` and shared `arena.yaml`; cell-coverage agreement replaces room coverage. After mission_nav's review: `Hint` gains `hint_id`, frame-time stamps and the stairs floor point; `AttentionRequest` gains an optional point; `MissionState` comments only; detour cap kept; task-progress row removed; hint-identity and final-cell rows added; `map -> arena` from `base_footprint`, owned by mission_nav. Facts from bag `lite3_20261111_113754`: robot and Livox topic types, `livox_frame`, Orbbec frame names, front HFOV. Side cameras: models, driver, topics and frame names `cam_left`/`cam_right` | Anton; Luke |
| 2026-11-14 | Items 1, 6, 7, 8 of the mission_nav proposals (MissionState PAUSED/MANUAL; room coverage; stairs hints; confirmations) | Anton; Luke |
| YYYY-MM-DD | Initial contract | Anton; Luke |
