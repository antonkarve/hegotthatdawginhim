# Plan P2: Calibration, lidar fusion and cells

Branch: `perception/p2-fusion`, from `origin/main` `8f58297` (P1 merged).

Status: **approved by Anton, 2026-11-19** (decisions below).

## Goal and scope

From `SPEC_PERCEPTION.md` section 15, P2:

> Intrinsics, extrinsics in the URDF, lidar_fusion, height check, `cells.py` (bias, snapping, curtain boundaries), terrain floor ray.

Behaviour is set by spec 6.2 (lidar_fusion), 8 (cells and positions), 9 (locating detections with the lidar) and `docs/SPEC.md` section 6 (frames, cells).

In scope:

- Camera models and projection, ROS-free: pinhole with distortion, and fisheye for the 110 deg side cameras if it fits better.
- Intrinsic calibration of both side cameras; the front camera keeps the Orbbec's factory intrinsics.
- Side-camera mount transforms (`base_link -> cam_<side>`, `cam_<side> -> cam_<side>_optical_frame`), from tape measurements refined on lidar overlays (Q2, Q4).
- The `lidar_fusion` node:
  - position, camera position and range per detection;
  - the survivor height check;
  - the floor ray for uneven terrain and the stairs floor point;
  - a debug overlay of lidar points on each camera.
- `core/cells.py`: margin bias, snapping, curtain boundary pairs, corner ambiguity, stairs cell.
- `core/tracking.py`: detection persistence and stable IDs. G3 needs it, and the reporter uses it in P6.
- A stand-in `map -> arena` publisher for tests, until mission_nav's exists (Q1).

Out of scope:

- Hints, votes and the cell map: the reporter, P6. P2 provides the cells and positions they use.
- Detector classes other than `survivor`: the stock COCO model only maps `person`. Curtain, stairs, terrain and QR positions are tested on synthetic geometry now and on real detections in P8.
- The ray-cast and depth fallbacks (spec 9.4). They are added only if G3 or H2 show too many detections without lidar points.
- `direct_visual_lidar_calibration` (Q4).

## Facts this plan relies on

Checked on 2026-11-19:

- **Clocks:** `/livox/points` and all three cameras are stamped on the host clock. In `walk_cells_provisional_20261117`, lidar stamps are 0.14-0.19 s before bag time, cameras 0.02-0.06 s. Only `/imu/data` runs on the robot's clock, and P2 does not use it.
- **TF:** `lite3_launcher` publishes `map -> odom -> base_link` in `lite3_manual` (P1 H2). `base_link -> livox_frame` and the Orbbec frames come from the robot's `/tf_static`.
- **Missing pieces:**
  - nothing publishes `arena` yet: mission_nav's `map -> arena` node does not exist on `main`;
  - `lite3_bringup` has no URDF (its `urdf/` folder is empty), so there is nowhere yet for the side-camera mounts.
- **Libraries:** `scipy` 1.8.0 (KD-tree clustering), `cv2` 4.5.4 with `cv2.fisheye`, `image_geometry`, `tf2_ros` and `sensor_msgs_py` are installed. `camera_calibration` and `xacro` are not.
- **Bags:** the dev machine's workspace has `lite3_20261111_113754` (front camera and Livox, hand-carried), `walk_cells_provisional_20261117` (old side mounts, no `/tf`) and `p1_h3_debug_2026-11-19` (debug images only). None has `/tf`, the current side mounts, or `arena`.

## Tasks

The geometry comes first (tasks 1-4, all AUTO-testable on the dev machine). It runs in parallel with the robot-side work Anton can start at once: measuring the mounts and recording the calibration bag (task 5).

1. **`core/projection.py`** (ROS-free).
   - `CameraModel` from a `camera_info`-like dict, supporting the `plumb_bob`, `rational_polynomial` and `equidistant` (fisheye) distortion models. It provides `project(points_cam) -> (uv, in_front)` and `pixel_ray(u, v) -> unit vector` in the optical frame.
   - Rigid transforms as 4 x 4 `numpy` arrays: compose, invert, apply.
   - `floor_hit(origin, direction)`: intersection with z = 0 in `arena`, or `None` if the ray does not point down.
   - `height_at_range(origin, direction, range_m)`: z where the ray's horizontal distance equals `range_m`.
   - pytest on synthetic cameras and points with known answers, for each distortion model: round trips pixel -> ray -> point -> pixel, points behind the camera, rays parallel to the floor.
2. **`core/geometry.py`** (ROS-free).
   - `points_in_box(uv, box, shrink)`.
   - Euclidean clustering (`scipy.spatial.cKDTree`, `cluster_tolerance_m`).
   - `nearest_cluster(points, min_points)`, returning the centroid, and the horizontal range.
   - `survivor_top_height(...)` and the reject rule (`survivor_max_top_height_m`).
   - pytest: a wall behind a print, two clusters at different ranges, too few points, an empty box, and a person behind a 0.4 m wall rejected while a print on the wall is accepted.
3. **`core/cells.py`**, extending the existing module.
   - `snap(p)`, `margin_bias(p, camera_xy, threshold, bias)` per axis, and `point_target_cell` (bias, then snap).
   - `stairs_cell` (snap, no bias).
   - `curtain_pair(p, camera_xy, corner_ambiguity_m)`, returning the near and far cells and the boundary midpoint.
   - `terrain_cell` (snap the floor hit).
   - pytest covering every case the spec names: both axes, both sides of a boundary, a wall point 0.51 m from the centre ending in the right cell, near and far pairs on all four sides, and corner ambiguity.
4. **`core/cloud.py`** and **`core/tracking.py`** (ROS-free).
   - `CloudBuffer`: scans kept with their stamps, already transformed into the fixed frame (`fixed_frame`, `odom` by default) at their own stamp. It returns the points of the last `cloud_accumulation_s` before an image stamp. Motion within one 0.1 s scan is ignored: at 0.5 m/s that is 5 cm.
   - `Tracker`, per camera: associates detections of the same class across frames by IoU (`track_iou` 0.3). A track is persistent after `persist_frames` (3) within `persist_window_s` (2). Each track has a stable ID, which the reporter will use for `hint_id` in P6.
   - pytest for both.
5. **Robot-side preparation** (HUMAN, Anton; procedures in this plan once approved):
   1. Tape-measure both side-camera mounts relative to `base_link`: position in cm, and the yaw and pitch of the lens axis. `base_link` is the body origin used by the robot's `/tf_static`; the Livox at [0.187, 0, 0.125] m is a reference point to measure from.
   2. Measure the height of `base_link` above the floor with the robot **standing** (Q1).
   3. Check that `/cam_<side>/image_raw/compressed` publishes with `yuv422_yuy2` (spec 15, Bags).
   4. Record `calib_sides_<date>`: a checkerboard moved through each side camera's whole field of view, near and far, tilted. Images only.
6. **Intrinsics** (Q3).
   - `tools/calibrate_intrinsics.py <bag> --camera left|right --board 7x9 --square 0.020` runs on the dev machine. It picks sharp, well-spread checkerboard views, then fits `plumb_bob`, `rational_polynomial` and `equidistant`, and prints the reprojection error of each. It writes `config/calibration/cam_<side>.yaml` in `camera_info` format with the chosen model.
   - The choice of model is recorded in the history.
   - pytest on synthetic checkerboard images rendered from a known camera: the recovered focal length is within 1% of the true one.
7. **Side-camera mount transforms** (Q2, Q4).
   - The tape measurements from task 5 go into `config/calibration/extrinsics.yaml`.
   - `nodes/static_frames_node.py` publishes `base_link -> cam_<side>` and `cam_<side> -> cam_<side>_optical_frame` from that file with one `StaticTransformBroadcaster`, and is started by `side_cameras.launch.py` (Q2). The YAML parsing is in `core/` with pytest, and `test_side_cameras_launch.py` gains the new node.
   - `tools/overlay.py <bag> --camera <name> [--extrinsics <yaml>]` draws accumulated lidar points, coloured by range, on camera frames from a bag. Its interactive mode adjusts the six mount values with keys and writes them back. It runs on the dev machine.
   - The same overlay is a debug topic of `lidar_fusion` (`publish_overlay`, off by default), for the check before each session (spec 9.1, step 3).
8. **Stand-in `map -> arena`** (Q1).
   - `tools/arena_frame.py`. With the robot standing still on the start pose, it looks up `map -> base_link` once and publishes the static `map -> arena`. It keeps yaw only, and places z = 0 at `base_height_m` below `base_link`.
   - It is for tests and bags only: it is not in `perception.launch.py`, and mission_nav's node (`docs/SPEC.md` 6.1) replaces it.
9. **`lidar_fusion` node.** It replaces the P0 stub.
   - **Inputs:** detections from all three cameras, `camera_info` (or the calibration file, if the driver's message is uncalibrated), `cloud_topic` and TF.
   - **TF waits without blocking:** a detection whose TF at the image stamp is not available yet waits in a small queue for up to `tf_wait_s` (0.3), and is then published without a position. The executor never blocks on TF.
   - **Per detection:** the spec 9.2 steps for every class, except `uneven_terrain`, which uses the floor ray (spec 8.4). Survivors get the height check (spec 9.3). Stairs also get the floor point at the bottom-centre pixel (spec 8.3).
   - **Output:** one `LocatedDetectionArray` per input array. Rejected detections also go to `/perception/debug/rejected`.
   - **Stats line** every `stats_log_period_s`: detections in, positions found, rejected, and TF misses.
   - **New parameters:** `fixed_frame`, `tf_wait_s`, `publish_overlay`, `overlay_max_width`, `stats_log_period_s`.
   - **Interface change** (internal, spec 4): `LocatedDetection` gains `bool has_floor_position` and `geometry_msgs/Point floor_position`, for the stairs floor point and the terrain floor hit (Q5).
   - **Tests:** a `launch_testing` test with a synthetic cloud, a synthetic `camera_info`, static TFs and one detection checks the published position and the height-check reject. Its expected values come from tasks 1-2.
10. **Bag-replay test** `test/test_bag_located.py` (G3).
    - It plays `walk_cells` with `--clock` and runs the detector, `lidar_fusion` and `tools/arena_frame.py`.
    - It tracks detections per camera with `core/tracking.py`, then counts persistent tracks and how many of their detections have a position. It passes when at least 80% do (Q5 defines "persistent").
    - It skips with a clear message if the bag or model is missing; a skip does not pass the gate.
11. **Docs:** spec sections 3, 4, 6.2, 9 and 16; the history per task; the gate entry.

## Files

- `src/perception/lite3_perception/lite3_perception/core/{projection,geometry,cloud,tracking}.py` (new), `core/cells.py`
- `src/perception/lite3_perception/lite3_perception/nodes/lidar_fusion_node.py`
- `src/perception/lite3_perception/config/{perception.yaml, calibration/cam_left.yaml, calibration/cam_right.yaml, calibration/extrinsics.yaml}`
- `src/perception/lite3_perception/launch/side_cameras.launch.py`, `nodes/static_frames_node.py` (new), `core/extrinsics.py` (new), `setup.py` (entry point)
- `src/perception/lite3_perception/tools/{calibrate_intrinsics,overlay,arena_frame}.py` (new)
- `src/perception/lite3_perception/test/{test_projection,test_geometry,test_cells,test_cloud,test_tracking,test_calibrate_intrinsics,test_lidar_fusion_node,test_bag_located}.py`
- `src/perception/lite3_perception_interfaces/msg/LocatedDetection.msg`
- `docs/perception/SPEC_PERCEPTION.md`, `docs/perception/HISTORY_PERCEPTION.md`, this plan
- Shared, committed by Anton: `docs/SPEC.md` section 6 (frames table and 6.3, static TF sources)

## Gate tests

G1-G3 and H1-H3 are copied from spec section 15, P2. G4-G7 are added.

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `pytest` for projection, height check and floor ray on synthetic geometry with known answers (`test_projection.py`, `test_geometry.py`) | All pass |
| G2 | AUTO | `pytest` for `cells.py`: snapping, margin bias on both axes and both sides, curtain near/far pairs, corner ambiguity (`test_cells.py`) | All pass |
| G3 | AUTO | Bag replay of `walk_cells` (`test_bag_located.py`) | >= 80% of persistent detections get a position (target) |
| G4 | AUTO (added) | P1 regression: `colcon build --packages-up-to lite3_perception`, then `colcon test --packages-select lite3_perception lite3_perception_interfaces` | Build exit 0 with no warnings; all tests pass, lint included |
| G5 | AUTO (added) | `test_lidar_fusion_node.py` | Position within 2 cm of the synthetic answer; person above the wall rejected; no position after `tf_wait_s` without TF |
| G6 | AUTO (added) | `test_cloud.py`, `test_tracking.py` | All pass |
| G7 | AUTO (added) | `test_calibrate_intrinsics.py` | Focal length within 1% on synthetic boards |
| H1 | HUMAN | Overlay of projected lidar points on each camera | Points line up with edges of props and walls |
| H2 | HUMAN | Printed survivors on the walls of marked cells in the lab, robot at several cells | Every survivor assigned to the correct cell (target) |
| H3 | HUMAN | `people_outside` bag or live | All real people rejected; all printed survivors at 0.5-3 m accepted |

AUTO tests run with `ROS_LOCALHOST_ONLY=1` and a domain other than 9.

H1-H3 procedures are written once the plan is approved, in the P1 style: one log folder per run and machine, `ROS_DOMAIN_ID` 9, the robot in `lite3_manual` with `lite3_launcher` running. H3 also covers the 2-3 m prints left open by P1 H3.

## Bags needed

All recorded on the NUC, with the camera image topics (spec 15, Bags):

| Bag | For | Contents |
|---|---|---|
| `calib_sides_<date>` | Task 6 | Side-camera images and `camera_info`, with a checkerboard moved through each camera's view |
| `walk_cells` | G3, H1 tuning, P6 | All cameras, `/livox/points`, `/tf`, `/tf_static` and `map -> arena` from `tools/arena_frame.py`, recorded while walking through marked cells with printed survivors on walls and props. Starts with the robot standing still on the start pose |
| `people_outside` | H3 | Real people behind low walls at 1-8 m, printed survivors at 0.5, 1, 2 and 3 m |

## Facts to verify

- Whether the robot's `/tf_static` mount of the Orbbec (`base_link -> camera_link`, [0.252, -0.001, 0.074] m, 20 deg down) is accurate enough. H1 shows this. If it is not, the front camera needs a correction published by perception, and that is a new decision.
- The Livox's close-range blind zone (spec 9.5): which near props and prints get no points. G3 and H2 show it.
- Whether 110 deg side images fit `plumb_bob` or need `equidistant` (task 6).
- Whether `lite3_launcher`'s `odom` drifts enough within 0.3 s of accumulation to smear the clouds. Expected not: Fast-LIO at 10 Hz.
- `image_transport` compression of `yuv422_yuy2` output (task 5).

## Risks

- **Schedule.** Eight days to 27 Nov, with P3-P9 still to come. P2 can lose time to calibration and to robot access. The geometry and node (tasks 1-4, 9) do not need the robot, and are done first.
- The robot's `base_link` height differs between standing and sitting, so the stand-in arena frame is only right if started while standing.
- Survivors at 0.5 m below the Livox's field of view get no points. Spec 9.4's fallbacks stay out unless G3 or H2 need them.
- Mission_nav's frames will differ (`base_footprint`, its own `odom`). Everything in P2 is parameterised by frame name, but the HUMAN results hold for `lite3_launcher`, not mission_nav's stack.

## Decisions (Anton, 2026-11-19)

- Q1: agreed. Anton measures the standing `base_link` height.
- Q2: option (b), agreed by Anton and Luke. One perception node, `static_frames`, started by `side_cameras.launch.py`, publishes the four side-camera transforms from `config/calibration/extrinsics.yaml`. `docs/SPEC.md` 6.3 now says so, and that no other source may publish those frames (shared commit by Anton).
- Q3: agreed. Checkerboard: 8 x 10 squares, so **7 x 9 inner corners** (from Anton's PDF), 20 mm squares printed 1:1 on A4 (160 x 200 mm). The squares are measured after printing, and the sheet is fixed to a rigid flat backing.
- Q4: agreed.
- Q5: agreed.
- Q6: the practice arena is available for the lab session.

## Questions for Anton (original text)

- **Q1. Stand-in `arena` frame.** Mission_nav owns `map -> arena` (`docs/SPEC.md` 6.1), but it does not exist yet, and G3, H2 and H3 need it. Proposal: `tools/arena_frame.py`, for tests only. It takes yaw from `map -> base_link` at start-up, and puts the floor at a measured `base_height_m` below `base_link` (robot standing). It is not launched by `perception.launch.py`. Agree? And will you measure the standing `base_link` height?
- **Q2. Where the side-camera mounts are published.** `docs/SPEC.md` 6.3 says one source of static TF, the URDF in `lite3_bringup`, but no URDF exists yet.
  - **(a) Recommended:** a minimal shared URDF (`base_link`, `cam_left`, `cam_right` and their optical frames) and a `robot_state_publisher` launch file in `lite3_bringup`. Mission_nav adds its sensors later. This needs Luke's agreement, a shared commit by you, and `xacro`, which is not installed (an `apt` install, or plain URDF without xacro).
  - **(b)** Static transform publishers in perception's `side_cameras.launch.py`, read from `extrinsics.yaml`, moved to the URDF later. Faster and inside our section, but it breaks SPEC 6.3 for now, so Luke must agree to that too.
- **Q3. Intrinsic calibration tool.** The spec names ROS `camera_calibration`. It is not installed, and its GUI needs a display on the NUC. Proposal: record a checkerboard bag on the NUC and calibrate offline on the dev machine with our own OpenCV script (task 6), which also compares the fisheye model. Agree? What checkerboard do you have: inner corners (columns x rows) and square size?
- **Q4. Extrinsic method.** The spec suggests refining with `direct_visual_lidar_calibration`. Proposal: defer it, because it is built from source with heavy dependencies and is not packaged for Humble. Start from tape measurements and refine by eye on lidar overlays (task 7). If H1 shows the overlay cannot be made to line up, we revisit. Agree?
- **Q5. Two definitions:**
  - "Persistent" in G3: per camera, in image space; same class, IoU >= 0.3, at least 3 frames within 2 s (the spec's `persist_frames` and `persist_window_s`).
  - `LocatedDetection` gains `has_floor_position` and `floor_position` (an internal interface; spec 4 is updated).

  Agree to both?
- **Q6. Robot time.** Task 5 (mounts, base height, compression check, calibration bag) and the `walk_cells` bag need a lab session with marked cells: tape lines at 1.02 m spacing, a start pose, and printed survivors on the cell walls. When can that happen? Task 5 is the first thing that blocks progress.
