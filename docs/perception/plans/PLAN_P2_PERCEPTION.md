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
   1. Tape-measure both side-camera mounts relative to the Livox, whose mount on `base_link` is known from `/tf_static`.
   2. Record a floor bag with the robot standing. The standing `base_link` height comes from a floor-plane fit in the Livox frame (Q1), cross-checked by tape.
   3. Check that `/cam_<side>/image_raw/compressed` publishes with `yuv422_yuy2` (spec 15, Bags).
   4. Record the checkerboard bags `p2_calib_<side>_<date>`: a checkerboard moved through each side camera's whole field of view, near and far, tilted.
   5. Record a static overlay bag `p2_overlay_<date>`, for tuning the mounts offline (task 7).

   The procedure is "Session A" under Procedures below.
6. **Intrinsics** (Q3).
   - `tools/calibrate_intrinsics.py <bag> --camera left|right --board 7x9 --square 0.020` runs on the dev machine. It picks sharp, well-spread checkerboard views, then fits `plumb_bob`, `rational_polynomial` and `equidistant`, and prints the reprojection error of each. It writes `config/calibration/cam_<side>.yaml` in `camera_info` format with the chosen model.
   - The choice of model is recorded in the history.
   - pytest on synthetic checkerboard images rendered from a known camera: the recovered focal length is within 1% of the true one.
7. **Side-camera mount transforms** (Q2, Q4).
   - The tape measurements from task 5 go into `config/calibration/extrinsics.yaml`.
   - `nodes/static_frames_node.py` publishes `base_link -> cam_<side>` and `cam_<side> -> cam_<side>_optical_frame` from that file with one `StaticTransformBroadcaster`, and is started by `side_cameras.launch.py` (Q2). The YAML parsing is in `core/` with pytest, and `test_side_cameras_launch.py` gains the new node.
   - `tools/overlay.py <bag> --camera <name> [--extrinsics <yaml>]` draws accumulated lidar points, coloured by range, on camera frames from a bag. Its interactive mode adjusts the six mount values with keys and writes them back. It runs on the dev machine.
   - Added 2026-11-20: `overlay.py --fit --times <still frames> [--fit-translation] [--write]` fits the mount without a display, by aligning lidar depth edges with image edges (`core/mount_fit.py`). It prints a fit for each frame alone as a consistency check, and writes `extrinsics.yaml` without losing its comments.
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
12. **Bag ground truth and the H2/H3 tests** (added 2026-11-20, bag-first testing).
    - `core/truth.py` loads `truth.yaml` (format in spec section 15) and checks it against `competition.yaml`: known scenes and labels, cells in range, and segments in order and within the bag.
    - `test/test_bag_cells.py` (H2) and `test/test_bag_people.py` (H3), with the pass criteria in the gate table. Both use `core/tracking.py`, like G3.
    - pytest for `truth.py` on a fixture file.
13. **Before session A:** add `zxing-cpp==3.1.1` to `requirements.txt` (spec 6.3), the same version the early install uses. Push the branch and name the commit to use.
14. **Before session B:**
    - Done 2026-11-20: `tools/bag_throttle.py`: republishes a topic at a lower rate under `/bag/<topic>`, gated on header stamps, for recording only (session B, "Disk").
    - Done 2026-11-20: `tools/make_qr_sheet.py` (with `core/qr_sheet.py`): prints QR codes with given texts at 10 cm and 15 cm on A4, as PDF, with zxing-cpp's writer. The texts come from the layout plan in session B.
    - Process the session A bags: intrinsics (task 6), mounts refined on the overlay bag with Anton (task 7, interactive mode, needs a display), the standing base height `<H>` from `floor_height.py` checked against the tape (0.35 m). Commit, push, and name the commit for session B.

15. **Blind-zone fallback for survivors** (added 2026-11-21, asked by Anton after the walk A run; spec 9.4).
    - A survivor with no lidar cluster, whose box-bottom ray meets the floor within `blind_zone_max_range_m` (1.2), is placed on the first `/map` wall along its box-centre bearing, searched up to that floor bound plus `blind_zone_range_margin_m` (0.15), and backed off `blind_zone_wall_backoff_m` (0.1) towards the camera. The height check uses the wall range. No wall in reach, or no map: no position, as before.
    - Tested first on walk A: the right-camera p1 at 53-66 s (no lidar points) gets 40 positions, all in its true cell (1, 1) with the margin bias, all valid; no other detection is placed by it.

## Files

- `src/perception/lite3_perception/lite3_perception/core/{projection,geometry,cloud,tracking,fusion,intrinsics,tf_tree,overlay,mount_fit}.py` (new), `core/cells.py`
- `src/perception/lite3_perception/lite3_perception/nodes/lidar_fusion_node.py`
- `src/perception/lite3_perception/config/{perception.yaml, calibration/cam_left.yaml, calibration/cam_right.yaml, calibration/extrinsics.yaml}`
- `src/perception/lite3_perception/launch/side_cameras.launch.py`, `nodes/static_frames_node.py` (new), `core/extrinsics.py` (new), `setup.py` (entry point)
- `src/perception/lite3_perception/tools/{calibrate_intrinsics,overlay,arena_frame,floor_height,located_report}.py` (new)
- `src/perception/lite3_perception/test/{test_projection,test_geometry,test_cells,test_cloud,test_tracking,test_fusion,test_intrinsics,test_extrinsics,test_mount_fit,test_overlay,test_tf_tree,test_lidar_fusion_node,test_bag_located}.py`
- `src/perception/lite3_perception_interfaces/msg/LocatedDetection.msg`
- `docs/perception/SPEC_PERCEPTION.md`, `docs/perception/HISTORY_PERCEPTION.md`, this plan
- Shared, committed by Anton: `docs/SPEC.md` section 6 (frames table and 6.3, static TF sources)

## Gate tests

G1-G3 and H1-H3 are copied from spec section 15, P2. G4-G7 are added.

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `pytest` for projection, height check and floor ray on synthetic geometry with known answers (`test_projection.py`, `test_geometry.py`) | All pass |
| G2 | AUTO | `pytest` for `cells.py`: snapping, margin bias on both axes and both sides, curtain near/far pairs, corner ambiguity (`test_cells.py`) | All pass |
| G3 | AUTO | Bag replay of `walk_cells_B` (`test_bag_located.py`) | >= 80% of persistent detections get a position (target) |
| G4 | AUTO (added) | P1 regression: `colcon build --packages-up-to lite3_perception`, then `colcon test --packages-select lite3_perception lite3_perception_interfaces` | Build exit 0 with no warnings; all tests pass, lint included |
| G5 | AUTO (added) | `test_lidar_fusion_node.py` | Position within 2 cm of the synthetic answer; person above the wall rejected; no position after `tf_wait_s` without TF |
| G6 | AUTO (added) | `test_cloud.py`, `test_tracking.py` | All pass |
| G7 | AUTO (added) | `test_intrinsics.py` | Focal length within 1% on synthetic boards |
| H1 | REVIEW | Overlays of projected lidar points on each camera at the overlay stops of `walk_cells_B` | Anton judges that points line up with edges of props and walls |
| H2 | AUTO | Survivor cells: `test_bag_cells.py` on `walk_cells_B` against `truth.yaml` | Every print in the survivor stops has a valid persistent track assigned to its true cell (target); at least 6 prints over at least 4 cells |
| H3 | AUTO | People outside: `test_bag_people.py` on `walk_cells_B` against `truth.yaml` | Every valid survivor track matches a print in view (same camera, range within 0.3 m of its true distance); every print at 0.5-3 m has a valid track |

AUTO tests run with `ROS_LOCALHOST_ONLY=1` and a domain other than 9.

H1-H3 were re-tagged on 2026-11-20 (spec section 15, bag-first testing): H1 is REVIEW, and H2 and H3 are AUTO against the bag's `truth.yaml`. Their IDs are kept. All of them, and G3, run on `walk_cells_B`, recorded in session B (spec section 15, Bags). The procedures are "Session A" and "Session B" under Procedures below. They replace the earlier "Task 5" and "Session 2" procedures. H3 also covers the 2-3 m prints left open by P1 H3.

New code for H2 and H3: `core/truth.py`, `test/test_bag_cells.py`, `test/test_bag_people.py`.

## Procedures

### Early: zxing-cpp on the robot, the workstation and the dev machine (P3 H2)

Run this as soon as possible, on each machine, before session A if you can. It does not need the branch, nothing else depends on it, and nothing moves. It needs internet and `pip` on each machine (UNVERIFIED on the robot). `--user` installs into `~/.local` without `sudo` and shadows no system module. The version matches the pin in `requirements.txt` (task 13).

On each machine, from any directory:

```bash
LOG=~/perception_logs/$(date +%F)_zxing_$(hostname) && mkdir -p $LOG
python3 -m pip install --user zxing-cpp==3.1.1 2>&1 | tee $LOG/pip_install.txt
python3 -m pip show zxing-cpp 2>&1 | tee $LOG/zxing_show.txt          # expect Version: 3.1.1
python3 -c "import zxingcpp, numpy, cv2; print('zxingcpp ok, numpy', numpy.__version__, 'cv2', cv2.__version__)" 2>&1 | tee $LOG/zxing_import.txt
```

Pass, on each machine:
- `Version: 3.1.1`;
- the import line prints `zxingcpp ok`, with the system numpy 1.21.5 and cv2 4.5.4, so nothing was shadowed.

On the robot, this is the P3 H2 gate test (ROBOT, no motion). If `pip` or the internet is missing there, note the error and tell me; the other machines can go ahead.

**The workstation also needs the detector runtime** for the compute fallback (spec 6.8). Once the branch is pulled there, install the whole file:

```bash
cd ~/hegotthatdawginhim && python3 -m pip install --user -r src/perception/lite3_perception/requirements.txt
```

**Report back:** copy each `$LOG` folder into `docs/perception/logs/<date>_zxing/<machine>/`, or paste the three outputs.

### Session A: lab preparation (task 5)

About 30 minutes, in the lab. No arena or marked cells needed. This session needs:
- the branch `perception/p2-fusion` at the commit the agent names (task 13);
- the side-camera launch and the measurement tools.

Nothing commands motion. The robot stays in `lite3_manual`, standing or sitting as each step says, and is moved by hand or with the handheld remote.

Bring:

- the printed checkerboard (7 x 9 inner corners), fixed flat to cardboard or a clipboard;
- a tape measure and a ruler;
- a phone for photos.

First, measure the printed squares with the ruler: 8 squares along the short side should be 160 mm. Write down the true square size if it differs.

**Logs.** Everything on the NUC goes into one folder:

```bash
LOG=~/perception_logs/$(date +%F)_P2_sessionA && mkdir -p $LOG ~/bags && echo $LOG
```

Your notes and photos go into a folder of the same name on your laptop.

Every NUC terminal starts with:

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
LOG=~/perception_logs/$(date +%F)_P2_sessionA && mkdir -p $LOG ~/bags
```

**Setup**, once, in a NUC terminal:

```bash
git fetch --prune origin && git checkout perception/p2-fusion && git pull --ff-only
git rev-parse --short HEAD | tee $LOG/commit.txt     # must be the commit the agent named
colcon build --symlink-install --packages-up-to lite3_perception && source install/setup.bash
df -h ~ | tee $LOG/disk_before.txt
```

Start the robot's drivers (Orbbec, Livox, robot bridge) as usual.

#### A.1 Side-camera mounts (tape)

Done on 2026-11-19 (tentative values in `extrinsics.yaml`). Re-measure only if a camera has been moved since then. If so, measure as follows. For **each** side camera, measure the centre of the lens **relative to the Livox**, along the robot's body axes. The robot must be level, standing on a flat floor.

- `x`: forward, in cm (positive if the lens is in front of the Livox's centre);
- `y`: left, in cm (positive to the robot's left);
- `z`: up, in cm (positive if the lens is above the Livox's centre);
- `yaw`: where the lens points, in degrees from straight ahead, positive to the left (the left camera should be near +90, the right near -90);
- `pitch`: degrees below horizontal, positive pointing down;
- `roll`: degrees, if the camera is visibly tilted, else 0.

For the Livox's centre, use the middle of its round body, at the height of the middle of its window band. Take one photo of each camera from the side and one from the front, with the tape visible, and write the numbers in `notes.md` on your laptop.

#### A.2 Floor bag for the base height

Robot **standing**, still, on flat floor, with nothing within 1 m of it. In a NUC terminal:

```bash
ros2 bag record -o ~/bags/p2_floor_$(date +%F) --duration 15 /livox/points /tf_static
```

From this bag I fit the floor plane in the Livox's frame, which gives the standing `base_link` height that `tools/arena_frame.py` needs. The tape gave 0.35 m (2026-11-19); the fit cross-checks it.

#### A.3 Compressed side images

Terminal 1:

```bash
ros2 launch lite3_perception side_cameras.launch.py 2>&1 | tee $LOG/side_cameras.log
```

Terminal 2:

```bash
python3 src/perception/lite3_perception/tools/topic_rate.py /cam_left/image_raw/compressed /cam_right/image_raw/compressed --duration 10 2>&1 | tee $LOG/check_compressed.txt
grep -c 'receive: n=[1-9]' $LOG/check_compressed.txt
```

- If the count is `2`, both compressed streams work with `yuv422_yuy2`: use **variant C** below and in session B.
- If it is `0` or `1`, check `$LOG/side_cameras.log` for conversion errors. Then restart terminal 1 with `rgb8` output, which compressed correctly in `walk_cells_provisional_20261117`, and repeat the check. If it now gives `2`, use **variant C-rgb8** for the rest of this session and in session B:

  ```bash
  sed 's/output_encoding: yuv422_yuy2/output_encoding: rgb8/' \
    $(ros2 pkg prefix lite3_perception)/share/lite3_perception/config/side_cameras.yaml > $LOG/side_cameras_rgb8.yaml
  ros2 launch lite3_perception side_cameras.launch.py config:=$LOG/side_cameras_rgb8.yaml 2>&1 | tee $LOG/side_cameras.log
  ```

  `rgb8` costs about 115% of one core for both drivers. That is acceptable while recording, with no detector running.
- If neither works, use **variant R** (raw) for A.4 and A.5 only, and tell me before session B: raw side images do not fit on the disk for the session B walks.

Leave terminal 1 running for A.4 and A.5.

#### A.4 Checkerboard bags (intrinsics)

Robot sitting or standing still. One camera at a time: first left, then right. Each recording lasts about 90 s.

How to move the board:

- hold it **0.3-1.0 m** from the lens, with all corners in the image;
- sweep it across the **whole image**, including all four corners and edges: a 110 deg lens distorts most there;
- tilt it up to about 45 deg in different directions, and turn it;
- **stop for about 1 s** at each pose; the tool picks still, sharp frames;
- avoid glare on the paper, and keep your fingers off the squares.

Variant C or C-rgb8, in terminal 2 (repeat with `right`):

```bash
SIDE=left
ros2 bag record -o ~/bags/p2_calib_${SIDE}_$(date +%F) /cam_${SIDE}/image_raw/compressed /cam_${SIDE}/camera_info
```

Variant R (raw, about 55 MB/s, so about 5 GB per camera; check `df -h ~` first):

```bash
SIDE=left
ros2 bag record -o ~/bags/p2_calib_${SIDE}_$(date +%F) /cam_${SIDE}/image_raw /cam_${SIDE}/camera_info
```

Stop each recording with Ctrl-C.

#### A.5 Static overlay bag (extrinsics)

Robot **standing** still, at 4 poses, about 15 s each. At each pose, each side camera and the front camera should see walls, boxes or props with sharp vertical edges, 1-3 m away. Room corners and props at different distances are best. Move the robot between poses with the remote, and wait until it is still before the next pose's 15 s starts.

Record the whole sequence in one bag, in terminal 2. Variant C or C-rgb8:

```bash
ros2 bag record -o ~/bags/p2_overlay_$(date +%F) \
  /camera/color/image_raw/compressed /camera/color/camera_info \
  /cam_left/image_raw/compressed /cam_left/camera_info \
  /cam_right/image_raw/compressed /cam_right/camera_info \
  /livox/points /tf_static
```

Variant R: the same command with `/cam_left/image_raw` and `/cam_right/image_raw` in place of the compressed side topics (about 110 MB/s, so keep the whole recording under about 90 s).

Note the time of each pose (from a stopwatch started with the recording) in `notes.md`, with what each camera sees.

#### A.6 zxing-cpp on the robot

If the robot install in "Early: zxing-cpp" above has not been done yet, do it now, in a NUC terminal, with the commands given there.

#### A.7 Wrap up

Stop terminal 1. In a NUC terminal:

```bash
for b in ~/bags/p2_*_$(date +%F); do ros2 bag info $b | grep -E 'Duration|Bag size|Messages|Topic' ; done 2>&1 | tee $LOG/bag_info.txt
du -sh ~/bags/p2_*_$(date +%F) | tee -a $LOG/bag_info.txt
df -h ~ | tee $LOG/disk_after.txt
```

**Report back:**

- Copy the bags to the dev machine's workspace `bags/` folder, the same way as before (through the workstation). Once they are copied and checked, delete them from the NUC to free disk for session B.
- Copy `$LOG` into `docs/perception/logs/<date>_P2_sessionA/nuc/`, and your `notes.md` and photos into `.../laptop/`.
- Tell me the variant you used (C, C-rgb8 or R) and the true square size.

### Session B: walk_cells_A and walk_cells_B (practice arena)

The two bags that the P2-P6 gates run on (spec section 15, Bags). About 1.5 hours:
- layout A: setup about 20 minutes, walk about 10;
- rearranging to layout B: about 20 minutes, then its walk, about 10;
- wrap up.

People: Anton driving, one helper with a stopwatch and the notes, and one or two people who stand outside the arena for the people stops (about 5 minutes per walk).

**Before the session (agent, task 14):**
- the session A bags are processed: `cam_left.yaml` and `cam_right.yaml`, the mounts refined on the overlay bag, and the base height `<H>`;
- `tools/bag_throttle.py` exists;
- the QR sheets are printed;
- the branch is pushed, and I name the commit;
- mission_nav's topics: `EXTRA_TOPICS` below is proposed from Luke's branch `mission_nav/p3-exploration` (2026-11-19), pending his confirmation (see "Topics for mission_nav" below).

No step commands motion. The robot stays in `lite3_manual` throughout and is walked only with the handheld remote. Send no Nav2 goals and do not touch the gamepad's LB button.

**Bring:**
- masking tape and a tape measure;
- at least 10 printed survivors (6 for the walls, 4 for the people stops);
- the QR sheets: one 10 cm and one 15 cm code per layout, with the texts from the layout plan below;
- props for all five scenes, all five object labels and all five hazard signs (`competition.yaml` vocab);
- a phone with a stopwatch;
- the laptop, with `truth_A.yaml` and `truth_B.yaml` started from the template in spec section 15.

#### B.1 Layout plan

Each layout uses the cells the arena has. A 3 x 3 grid or larger is enough. Draw each layout on paper before placing anything, and photograph the drawing.

Each layout must have:

- **All five scenes**, one per cell (`kitchen`, `market`, `workshop`, `clinic`, `cleaning_room`), in different cells in A and B. At least one more cell has no scene (`none`, a corridor).
- **Objects and hazard signs** in the scene cells: every object label and every hazard label at least once over the two layouts, so each can be checked.
- **The tasks in `competition.yaml` solvable**, so the P6 mission replay can check them:
  - M01: a `medical_kit` in one scene cell;
  - M02: a `high_voltage` sign in one scene cell;
  - M03: a survivor print in the `kitchen`;
  - M04: a QR code on a side wall of the kitchen;
  - M05: the kitchen's QR text names a scene, for example "Another survivor is in the clinic", and that cell has a survivor print.

  The second QR code goes on a side wall of another cell with a survivor, with a text that names a scene too. QR codes go only on side walls of cells with survivors (`docs/SPEC.md` 1). One code is 10 cm and the other 15 cm.
- **Survivor prints:** at least 6 on walls, over at least 4 cells. Put some low on the walls (0.35 m when written; 0.55 m from 2026-11-24) and some on taller panels, and put some on walls between cells, since those test the margin bias.
- **One cell with its centre blocked** by props, so the robot cannot get within 0.25 m of it.
- **Stairs, a terrain cell and a curtain**, where the arena has them. They stay where they are between layouts.
- **People stops:** two places from which a low outer wall is in view, with prints set at 0.5, 1, 2 and 3 m from where the robot will stand.

Between A and B, move every scene, object, hazard sign, print and QR code to a different cell, and change the QR texts (print both sets in advance).

#### B.2 Ground truth

While setting up each layout, the helper fills `truth_<layout>.yaml` on the laptop:
- `cells`: every cell used, with its scene, objects, hazards, survivor prints and QR text;
- `prints`: each print's cell, wall and height;
- `tasks`: the expected answer for M01-M05.

Photograph each cell from above or from its entrance, and each print and QR code in place. The time fields are filled during the walk from the stopwatch. They need to be right to about 5 s, since I refine the stops from the robot's odometry.

#### B.3 Logs and terminals

One folder on the NUC for the session:

```bash
LOG=~/perception_logs/$(date +%F)_P2_sessionB && mkdir -p $LOG ~/bags && echo $LOG
```

Every NUC terminal starts with:

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
LOG=~/perception_logs/$(date +%F)_P2_sessionB && mkdir -p $LOG ~/bags
```

**Setup on the NUC**, once:

```bash
git fetch --prune origin && git checkout perception/p2-fusion && git pull --ff-only
git rev-parse --short HEAD | tee $LOG/commit.txt     # must be the commit the agent named
colcon build --symlink-install --packages-up-to lite3_perception && source install/setup.bash
df -h ~ | tee $LOG/disk_before.txt                   # need at least 14 GB free
```

**Disk.** `walk_cells_provisional_20261117` was 4.5 GB for 158 s, about 28 MB/s, mostly the side cameras at 30-50 Hz. At that rate two 10-minute walks would need about 34 GB, and the NUC has about 18 GB free. So the side images are recorded through `tools/bag_throttle.py` at 10 Hz, which is enough for every use: the detector runs at 3 Hz, the QR scan at 3 Hz, and frame selection uses a 0.5 s window. Estimate: about 11 MB/s, so about 7 GB per walk (UNVERIFIED; check the size of walk A before walk B).

#### B.4 Each walk (repeat for A, then B)

Set `LAYOUT=A` (then `B`) in every terminal.

**Start**, with the robot **standing still on the start cell (0, 0), facing +x**. The SLAM origin and the arena frame both come from this pose, so do not move the robot until the recording has started and the first 20 s have passed.

1. Start the robot's drivers as usual. Immediately before step 3, check that both side-camera devices open read-write, as `v4l2_camera` opens them (a read-only open can succeed when the driver's open fails):

   ```bash
   ls -l /dev/camera1 /dev/camera2
   for c in 1 2; do python3 -c "import os; os.close(os.open('/dev/camera$c', os.O_RDWR)); print('camera$c opens read-write')"; done
   ```

   - **Pass:** both show `crw-rw-rw-` and both print `opens read-write`.
   - **Dead node:** if one shows `c---------`, relaunching will not help. Turn off the whole robot (not just the NUC) and wait; then turn the robot on, and wait before turning on the NUC. Then check again. Details: `notes/2026-11-17_side_camera_integration.md` section 2.
   - **Launch fails after a pass:** if step 3 still logs `Permission denied` on opening a device, run the `ls -l` line again at once, before restarting anything, and save its output to `$LOG/camera_nodes_$LAYOUT.txt`. A device that is `c---------` again dropped off the bus between the check and the launch.
   - Stop any single-camera test node (Ctrl-C) before step 3, or the device is busy.
2. T1, the navigation stack (this publishes `/tf`):

   ```bash
   ros2 launch lite3_launcher lite3.launch.py slam:=True 2>&1 | tee $LOG/lite3_launcher_$LAYOUT.log
   ```

3. T2, the side cameras and their frames, with **variant C-rgb8** (decided 2026-11-20). Variant C records greyscale side images; C-rgb8 records colour. Make the config once per session:

   ```bash
   sed 's/output_encoding: yuv422_yuy2/output_encoding: rgb8/' \
     $(ros2 pkg prefix lite3_perception)/share/lite3_perception/config/side_cameras.yaml > $LOG/side_cameras_rgb8.yaml
   ros2 launch lite3_perception side_cameras.launch.py config:=$LOG/side_cameras_rgb8.yaml 2>&1 | tee $LOG/side_cameras_$LAYOUT.log
   ```

   Look for:
   - `static_frames: 4 transforms ... measured: left, right`;
   - no `Unable to open camera calibration file` line;
   - `performing possibly slow conversion: yuv422_yuy2 => rgb8` for each camera, which is expected with C-rgb8.

   Once the recording (**Record**, below) is running, take one CPU reading in a spare terminal for the history. The 2026-11-20 test measured the drivers without any compressed subscriber, about 40% of a core each:

   ```bash
   top -b -n 3 -d 2 | grep -E "v4l2|%Cpu" | tee $LOG/top_recording_$LAYOUT.txt
   ```
4. T3, the stand-in arena frame. Wait 20 s after T1, then run it with the standing base height, 0.34 m (floor bag, 2026-11-20):

   ```bash
   python3 src/perception/lite3_perception/tools/arena_frame.py --base-height 0.34 2>&1 | tee $LOG/arena_frame_$LAYOUT.log
   ```

   Look for: `published map -> arena`. Keep it running.
5. T4, the throttles for the side images. Keep them running:

   ```bash
   python3 src/perception/lite3_perception/tools/bag_throttle.py /cam_left/image_raw/compressed /cam_right/image_raw/compressed --rate 10 2>&1 | tee $LOG/throttle_$LAYOUT.log
   ```

6. T5, a check of everything before recording. Perception runs only for this check, then stops, so its CPU does not compete with the recording:

   ```bash
   ros2 launch lite3_perception perception.launch.py > $LOG/perception_check_$LAYOUT.log 2>&1 &
   sleep 40
   python3 src/perception/lite3_perception/tools/topic_rate.py /perception/located /tf /map /bag/cam_left/image_raw/compressed /bag/cam_right/image_raw/compressed /camera/color/image_raw/compressed /livox/points /imu/data --duration 10 2>&1 | tee $LOG/check_rates_$LAYOUT.txt
   grep 'lidar_fusion:' $LOG/perception_check_$LAYOUT.log | tail -n 2 | tee -a $LOG/check_rates_$LAYOUT.txt
   kill %1; wait
   ros2 topic list -t > $LOG/topic_list_$LAYOUT.txt     # for Luke: App topic names (MANUAL detection)
   python3 src/perception/lite3_perception/tools/topic_rate.py /leg_odom2 /livox/imu /joint_states --duration 5 2>&1 | tee -a $LOG/check_rates_$LAYOUT.txt
   ```

   Look for:
   - `/perception/located` at about 16 Hz;
   - `/tf` at about 60 Hz;
   - `/map` publishing at all (its rate is low);
   - both `/bag/...` side topics at about 10 Hz;
   - a `lidar_fusion:` line with `no_arena_tf 0` and `no_camera_info 0`.

   If any check fails, stop and tell me before recording.

**Record**, in T5. The helper starts the stopwatch when the recording starts:

```bash
EXTRA_TOPICS="/leg_odom2 /livox/imu /joint_states"   # mission_nav, proposed; add /mission_nav/tof if Luke's ToF node runs
ros2 bag record -o ~/bags/walk_cells_${LAYOUT}_$(date +%F) \
  /camera/color/image_raw/compressed /camera/color/camera_info \
  /bag/cam_left/image_raw/compressed /cam_left/camera_info \
  /bag/cam_right/image_raw/compressed /cam_right/camera_info \
  /livox/points /tf /tf_static /imu/data /map /fastlio/odometry /leg_odom $EXTRA_TOPICS
```

**The walk**, about 10 minutes, in this order. The helper writes the stopwatch time at the start and end of each item into the `segments` of `truth_<layout>.yaml` (or on paper, copied in afterwards):

1. **Start:** 20 s still on the start pose.
2. **Overlay stops:** 3 stops of 10 s, where walls and props with clear edges are 1-3 m away on the front and both sides.
3. **Survivor stops:** for each cell with prints on its walls, stand still near the centre for 5 s, turned so the prints are in view. Note the cell, and which camera sees which print if it is clear.
4. **QR stops:** in each of the two QR cells:
   1. stand at the centre with the code's wall on the robot's left for 5 s;
   2. turn on the spot until the wall is on the right, and wait 5 s;
   3. move about 0.4 m off centre, along the wall, and repeat both sides.
   Note cell, camera side, code size and offset for each stop.
5. **Scene cells:** walk through every scene cell, passing as close to its centre as the props allow, at normal speed, without stopping. Include the blocked-centre cell.
6. **People stops:** at each of the two places, 60 s still, while the people stand behind the low wall at 1-8 m. Note which camera sees the people and which prints.
7. **Features**, where the arena has them:
   - **Stairs:** approach them head on and cross them, if you can do that safely with the remote; otherwise approach to the first step and back off.
   - **Terrain:** cross the terrain cell slowly.
   - **Curtain:** approach the curtain from one side, then from the other.

   Note the start and end time of each crossing. On replay, `/mission/state` is injected from these times.
8. **The rest:** about a minute of normal walking through the remaining cells, passing near each centre.
9. Stand still, then stop the recording (Ctrl-C).

**After each walk:** stop T4, T3, T2 and T1, in that order. Then:

```bash
ros2 bag info ~/bags/walk_cells_${LAYOUT}_$(date +%F) | tee $LOG/bag_info_$LAYOUT.txt
df -h ~ | tee -a $LOG/bag_info_$LAYOUT.txt
```

Before walk B, check that the free disk is at least 1.5 times the size of walk A. If it is not, copy walk A off the NUC first, or shorten walk B's "rest" item.

Then rearrange to layout B (B.1), fill `truth_B.yaml` (B.2), put the robot back on the start pose, and repeat B.4 with `LAYOUT=B`. SLAM and the arena frame restart from the start pose, so each bag starts on its own.

#### B.5 Report back

- Copy both bags to the dev machine's `bags/` folder.
- Copy `$LOG` into `docs/perception/logs/<date>_P2_sessionB/nuc/`.
- Put `truth_A.yaml`, `truth_B.yaml`, the layout drawings and the photos into `.../laptop/`.

Then I:
- check both truth files with `core/truth.py`, and refine the segment times from the odometry;
- tune on `walk_cells_A`;
- run G3, H2 and H3 on `walk_cells_B`, and export the H1 overlays from its overlay stops for your judgement;
- report each result.

The same bags then serve the P3-P6 gates, P8 training (A) and evaluation (B), and Luke's P7 test on bags.

#### Topics for mission_nav (proposed 2026-11-20, pending Luke)

Proposed from Luke's branch `mission_nav/p3-exploration` (2026-11-19: `remappings.yaml`, `mission_nav.yaml`, spec sections 2 and 7), because Luke could not be asked before the session. His stack rebuilds everything it publishes (`/mission_nav/scan`, `/mission_nav/odom`, its own `/map`, `odom` and `map` frames) from these inputs:

| Topic | Used by mission_nav for | In the record list |
|---|---|---|
| `/livox/points` | Height slice to `/mission_nav/scan`, then SLAM | Already |
| `/imu/data` | `odom_bridge`: body roll and pitch | Already |
| `/tf_static` | `base_link -> livox_frame` and the camera frames | Already |
| `/leg_odom2` | `odom_bridge`: leg odometry (his code uses `/leg_odom2`, not `/leg_odom`) | `EXTRA_TOPICS` |
| `/livox/imu` | Read in his code (tilt and clock work) | `EXTRA_TOPICS` |
| `/joint_states` | Not used yet; cheap, and the only record of leg state | `EXTRA_TOPICS` |
| `/mission_nav/tof` | Stairs line-up and checks (his P4) | Add to `EXTRA_TOPICS` only if his ToF node runs by the session; it was a stub on 2026-11-19 |

Also for Luke:
- `topic_list_<layout>.txt` in the session log, for the App topic names his P3 plan needs (MANUAL detection).
- Not recorded: front depth. His stairs check and optional depth costmap may want it, but raw depth is most of a bag's size. If he asks for it, it would go through `bag_throttle.py` at 5 Hz as `/camera/depth/image_raw/compressedDepth` with `/camera/depth/camera_info`. Whether the robot publishes `compressedDepth` is UNVERIFIED.
- **Replaying with his stack:** the recorded `/tf` holds `lite3_launcher`'s `map -> odom` and `odom -> base_link`, which his stack publishes itself. He replays with `--remap /tf:=/tf_launcher`, so there is only one source of each transform. Perception's replays use `/tf` as recorded.


## Bags needed

All recorded on the NUC, with the camera image topics (spec 15, Bags):

| Bag | For | Contents |
|---|---|---|
| `p2_calib_left_<date>`, `p2_calib_right_<date>` | Task 6 (session A) | Side-camera images and `camera_info`, with a checkerboard moved through each camera's view |
| `p2_floor_<date>` | Base height (session A) | `/livox/points` and `/tf_static`, robot standing still |
| `p2_overlay_<date>` | Task 7 (session A) | All cameras, `/livox/points`, `/tf_static`, at 4 still poses |
| `walk_cells_A_<date>` | Tuning; P8 training (session B) | The comprehensive walk, layout A, with `truth_A.yaml` (spec 15) |
| `walk_cells_B_<date>` | G3, H1-H3; later P3-P6 gates and P8 evaluation (session B) | The same walk, layout B, with `truth_B.yaml`. Held out: never tuned or trained on |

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
