# Perception Section Specification

Owner: Anton. Scope: everything under `src/perception/` and `docs/perception/`.

Read `docs/SPEC.md` first. It holds the challenge summary, the task reporting rules, constraints, frames, cells and the interface contract with mission_nav (its section 7). This file never redefines that contract; where they disagree, `docs/SPEC.md` wins.

Markers: `TODO(perception)` is an open item in this section. `UNVERIFIED` is a fact not yet checked on hardware or in official documentation; check it before building on it, and update this file when it is checked.

---

## 1. Responsibilities

In scope:

- Detecting survivors (printed pictures of people), QR codes, curtains, stairs and uneven terrain in the front and side cameras.
- Locating detections in the `arena` frame and assigning them to cells.
- Querying the course VLM once per cell (the only VLM allowed for scene understanding, rule update 2026-11-26), and building a per-cell map of scenes, objects, hazards and survivors.
- Decoding QR codes.
- Choosing a result for each of M01-M05 and submitting it to the scoring server.
- Publishing the debug display (`/reports`, `/reports/markers`, `/perception/alerts`), navigation hints (`/perception/hints`) and movement requests (`/perception/attention`).
- Camera intrinsic calibration, camera-lidar extrinsic calibration and the camera frames in the shared URDF.

Out of scope (mission_nav): SLAM, exploration, path planning, motion, stairs and curtain behaviours, deciding whether to act on a request, stopping in the final cell.

---

## 2. Pipeline

```
 cameras ──> detector ──> /perception/detections/<camera>
                              │
 lidar cloud, TF ──> lidar_fusion ──> /perception/located ─────────┐
                              │                                     │
 cameras ──> qr_reader ──> /perception/qr ────────────────────────┤
                                                                    v
 TF (arena -> base_link), /mission/state ──────────────────────> reporter
                                                         │   ^         │   ^
                              /perception/scene_requests v   │         │   │ /perception/task_status
                                                    scene_query         v   │
                                       course VLM <──┘   └──> cloud VLM     scoring_client ──> scoring server
                                                                        /perception/task_submissions
 reporter ──> /reports, /reports/markers, /perception/alerts, /perception/hints, /perception/attention
```

Two evidence paths feed one per-cell map:

1. **Local, always on.** The detector and lidar fusion place survivors, QR codes, curtains, stairs and terrain in cells. QR codes are found and decoded with zxing-cpp (6.3).
2. **VLM, per cell.** When the robot first passes near a cell's centre, the reporter sends one request built from the cameras' views of that cell. `scene_query` sends it to the course VLM; each answer is a set of votes for that cell.

The reporter turns the per-cell map into results for M01-M05 (section 11) and hands them to `scoring_client`, which delivers them (section 13).

---

## 3. Packages and code layout

```
src/perception/
  CLAUDE.md
  lite3_perception/                 ament_python
    package.xml  setup.py  setup.cfg  resource/
    requirements.txt                pip dependencies (pinned; zxing-cpp from P3)
    lite3_perception/
      nodes/                        thin ROS 2 wrappers, one file per node
        detector_node.py
        lidar_fusion_node.py
        qr_reader_node.py
        scene_query_node.py
        reporter_node.py
        scoring_client_node.py
        static_frames_node.py       side-camera mount frames (docs/SPEC.md 6.3)
        side_camera_supervisor_node.py  runs the side-camera drivers, restarts a silent one (5)
        image_relay_node.py         rate-gated JPEG frames for a workstation detector (6.7)
      core/                         ROS-free logic, unit-tested with pytest
        competition.py              load and validate competition.yaml
        projection.py               camera models (pinhole, fisheye), transforms, pixel and floor rays
        extrinsics.py               side-camera mounts from calibration/extrinsics.yaml
        intrinsics.py               checkerboard calibration and model choice
        tf_tree.py                  static TF tree for tools reading bags
        overlay.py                  lidar points drawn on images by depth
        cloud.py                    recent lidar scans in the fixed frame
        fusion.py                   locating one frame's detections (spec 9)
        geometry.py                 points in boxes, clustering, height check
        cells.py                    cell indices, margin bias, boundary snapping
        side_cameras.py             side-camera driver settings (side_cameras.yaml)
        camera_supervision.py       when to start, stop and restart a side-camera driver (5)
        camera_health.py            lost cameras and the front camera's fallback rate (6.1, 6.3)
        images.py                   image decoding to BGR (raw encodings, JPEG)
        detection.py                class map, letterbox, YOLO post-processing, rate gate, frame slots
        openvino_model.py           OpenVINO model directory loading and inference
        rate_stats.py               rate statistics, header stamps from serialized messages
        proc_stats.py               CPU and memory of processes (/proc)
        tracking.py                 detection persistence and association
        frames.py                   ring buffers, sharpness, mosaics, open-view check
        cell_map.py                 per-cell votes and scene resolution
        tasks.py                    task candidates, assignment, submit and overwrite rules
        qr_decode.py                decoder wrapper (zxing-cpp)
        qr_text.py                  scene names from QR messages
        vlm_backends.py             course backend, prompts, circuit breaker
        vlm_bench.py                course VLM benchmark analysis (12.5)
        validation.py               VLM reply validation
        scoring.py                  payload building, pre-send validation, response parsing
        truth.py                    bag ground truth (truth.yaml) for bag-replay gate tests (15)
        qr_sheet.py                 QR codes for printed test sheets (tools/make_qr_sheet.py)
    config/
      competition.yaml              group ID, servers, vocabularies, task targets
      perception.yaml               node parameters
      cameras.yaml                  camera names, topics, rates, FOVs
      side_cameras.yaml             side-camera driver settings (v4l2_camera)
      side_camera_supervisor.yaml   supervisor timeouts and backoff
      calibration/                  cam_left.yaml, cam_right.yaml, extrinsics.yaml (P2)
      classes.yaml                  model class -> our class mapping
      prompts.yaml                  VLM prompt templates
    launch/
      perception.launch.py          all perception nodes; compute:=onboard|workstation (6.8)
      perception_workstation.launch.py  the detector alone, on the workstation (6.8)
      side_cameras.launch.py        both side-camera drivers, under the supervisor (supervise:=false: directly)
      perception_bag.launch.py      same, with use_sim_time for bag replay
    models/                         exported OpenVINO models (*_openvino/, committed); .pt gitignored
    tools/                          export, measurement, dataset and training scripts
                                    (export_detector.py, check_parity.py, models.yaml,
                                    topic_rate.py, proc_monitor.py, side_check.py, bag_rates.py,
                                    detect_bag.py; P2: calibrate_intrinsics.py, overlay.py,
                                    arena_frame.py, floor_height.py, located_report.py;
                                    bag_throttle.py, make_qr_sheet.py; P4: vlm_eval.py)
    test/
  lite3_perception_interfaces/      ament_cmake; perception-internal types
    msg/LocatedDetection.msg
    msg/LocatedDetectionArray.msg
    msg/QrDecode.msg
    msg/SceneRequest.msg
    msg/SceneResult.msg
    msg/TaskSubmission.msg
    msg/TaskStatus.msg
```

Rules:

- **Logic goes in `core/`, not in nodes.** `core/` imports nothing from `rclpy` or ROS message packages, so it is testable with plain `pytest`. Nodes convert messages to plain Python types, call `core/`, and convert back.
- **Every number is a parameter** in `config/`. Defaults below are starting values to tune.
- **Competition data is configuration.** Vocabularies, task targets, server addresses and the group ID live only in `competition.yaml`; code never hard-codes a scene, label or task ID.
- **Only exported models are committed.** Exported OpenVINO model directories (`models/*_openvino/`) are committed, so the robot gets them with `git pull`; the dev machine cannot reach the robot's network (decided 2026-11-17; shared rule in `AGENTS.md` 8.1). Each is listed in `tools/models.yaml` with its export command and sha256 sums, and checked against them after a pull. Source weights (`.pt`) and training outputs stay gitignored. Commit only models that are deployed, not every experiment: each FP32 export adds about 11 MB to the history for good. `colcon build` installs every directory in `models/` with the package; the model path is a parameter.
- **Secrets are not committed.** No API key is used on the robot since the cloud VLM was removed (2026-11-26); the offline labelling tools read theirs from the environment and never log it.

---

## 4. Internal interfaces

These live in `lite3_perception_interfaces` and may change without involving mission_nav. Log changes in `docs/perception/HISTORY_PERCEPTION.md`.

`LocatedDetection.msg`:

```
std_msgs/Header header              # frame_id "arena"; stamp = image stamp
string camera                       # front | left | right
string class_name                   # our class (classes.yaml), not the model's
float32 score
vision_msgs/BoundingBox2D bbox      # pixels, in the source image
bool has_position
geometry_msgs/Point position        # arena
geometry_msgs/Point camera_position # arena; used by the margin bias
float32 range_m                     # horizontal distance camera -> target
float32 top_height_m                # height of box top above floor; NaN if not computed
bool has_floor_position
geometry_msgs/Point floor_position   # arena, z = 0: floor-ray hit of the box's bottom centre (stairs, uneven_terrain); final_tape: the floor line's midpoint
float32 floor_yaw                   # arena yaw of a floor line (final_tape: the line's direction), radians; NaN otherwise
bool valid                          # false if rejected (e.g. survivor top too high)
string reject_reason
```

`LocatedDetectionArray.msg`: `std_msgs/Header header`, `LocatedDetection[] detections`.

`QrDecode.msg`:

```
std_msgs/Header header              # stamp = image stamp, frame_id = camera optical frame
string camera
string text
vision_msgs/BoundingBox2D bbox      # pixels
```

`SceneRequest.msg` (one cell view):

```
std_msgs/Header header              # stamp = image stamp
uint32 request_id
int32 cell_x
int32 cell_y
string[] cameras                    # views included, in mosaic order
sensor_msgs/CompressedImage image   # mosaic, already within 1024 x 768
```

`SceneResult.msg` (one backend's answer):

```
std_msgs/Header header
uint32 request_id
string backend                      # course (cloud until 2026-11-26)
int32 cell_x
int32 cell_y
bool success
string error                        # empty on success
string scene_type                   # one of scene_types, or "none"
string[] object_labels              # subset of object_labels
string[] hazard_labels              # subset of hazard_labels
bool printed_person_visible
bool qr_visible
float32 confidence                  # 0..1
string evidence
float32 latency_s
string raw_json
```

`TaskSubmission.msg` (reporter to scoring_client):

```
std_msgs/Header header
string task_id
string task_type
string scene_type                   # "" if unused
string label                        # "" if unused
bool has_pos
float32 pos_x                       # arena, cell centre
float32 pos_y
string message                      # "" if unused
float32 score
bool provisional                    # scene from one query only (spec 11.3); diagnostics, not sent
```

`TaskStatus.msg` (scoring_client to reporter): `std_msgs/Header header`, `string task_id`, `uint8 status` (same constants as `lite3_interfaces/Report`), `string detail`, `uint32 attempts`, `string payload_json`.

Topics inside the section:

| Topic | Type | From | To |
|---|---|---|---|
| `/perception/detections/<camera>` | `vision_msgs/Detection2DArray` | detector | lidar_fusion, qr_reader, reporter (loss alert) |
| `/perception/relay/<camera>/compressed` | `sensor_msgs/CompressedImage` (JPEG) | image_relay (`compute:=workstation` only) | detector on the workstation |
| `/perception/located` | `LocatedDetectionArray` | lidar_fusion | reporter |
| `/perception/qr` | `QrDecode` | qr_reader | reporter |
| `/perception/scene_requests` | `SceneRequest` | reporter | scene_query |
| `/perception/scene_results` | `SceneResult` | scene_query | reporter |
| `/perception/task_submissions` | `TaskSubmission` | reporter | scoring_client |
| `/perception/task_status` | `TaskStatus` | scoring_client | reporter |
| `/perception/debug/rejected` | `LocatedDetectionArray` | lidar_fusion | debugging only |
| `/perception/debug/<camera>/image` | `sensor_msgs/Image` (bgr8, downscaled) | detector (if enabled) | debugging only |
| `/perception/debug/<camera>/image/compressed` | `sensor_msgs/CompressedImage` (JPEG) | detector (only while subscribed, at most `debug_image_rate_hz`) | laptop dashboard over Wi-Fi |
| `/perception/debug/cell_map` | `visualization_msgs/MarkerArray` | reporter | debugging only |

Internal topics use reliable QoS; `task_submissions` and `task_status` also use transient local, keep last 20. The exception is the relay topics: best effort, keep last 1, so a slow link drops frames instead of stalling.

**Publishing mode** (2026-11-26): `perception.launch.py` and `perception_workstation.launch.py` set `RMW_FASTRTPS_PUBLICATION_MODE` for every node they start, from the launch argument `publication_mode`: `SYNCHRONOUS` (the default, and Humble's own), `ASYNCHRONOUS` or `AUTO`. Synchronous has the lowest per-message latency, but a send that blocks on a slow reader over Wi-Fi (the laptop, the workstation) stalls the publishing callback. Asynchronous queues the sample and a per-process Fast DDS thread sends it, so a callback cannot stall; each node is its own process, so one node's slow send never delays another's. Both modes keep order within one publisher, and neither orders messages across topics. The full perception and dashboard suites pass in both modes. Asynchronous stays opt-in (owner, 2026-11-26) until a robot test shows it reduces lag (UNVERIFIED; with mission_nav's H5). Only perception's nodes are affected: CLI tools, the side-camera drivers and the other sections' processes keep their own setting.

Contract topics (`/reports`, `/reports/markers`, `/perception/alerts`, `/perception/hints`, `/perception/attention`, `/mission/state`) are defined in `docs/SPEC.md` section 7.

---

## 5. Cameras

Configured in `config/cameras.yaml`. The Orbbec driver runs on the robot as installed. The side-camera drivers are launched from this package (`launch/side_cameras.launch.py`, `config/side_cameras.yaml`, from P1), so they need no shared change; `lite3_bringup` may include that launch file later.

| Name | Driver | Image topic | Info topic | Optical frame | HFOV | Detector rate |
|---|---|---|---|---|---|---|
| front | `orbbec_camera` | `/camera/color/image_raw` (recorded as `/compressed` only) | `/camera/color/camera_info` | `camera_color_optical_frame` (verified, bag 2026-11-11) | 85.7 deg at 1280 x 720, fx 690.1 (from `camera_info`, verified in every bag from 2026-11-23 on; 69.6 deg at 640 x 480 in the bags of 2026-11-11 to 2026-11-20) | 10 Hz |
| left | `v4l2_camera` | `/cam_left/image_raw` | `/cam_left/camera_info` | `cam_left_optical_frame` | 96 deg at 1280 x 720 (calibrated, 2026-11-20, from the left camera's full-coverage bag; the right camera uses the same calibration). The 110 deg team figure is UNVERIFIED: it may be a wider sensor mode | 2-5 Hz |
| right | `v4l2_camera` | `/cam_right/image_raw` | `/cam_right/camera_info` | `cam_right_optical_frame` | 96 deg at 1280 x 720 (calibrated, 2026-11-20, from the left camera's full-coverage bag; the right camera uses the same calibration). The 110 deg team figure is UNVERIFIED: it may be a wider sensor mode | 2-5 Hz |

- **Side cameras** (verified on the robot 2026-11-17 unless marked; details and test commands in `notes/2026-11-17_side_camera_integration.md`):
  - **Hardware:** two DECXIN USB 3.0 5MP global-shutter modules (OmniVision OG05B10), standard UVC (`uvcvideo`, USB ID `0bda:5883`). Both report the same serial number (`20000001`), so a camera is never identified by serial.
  - **USB:** both are plugged directly into the NUC's USB 3 ports 1 and 3 (Bus 004, controller `0000:00:14.0`, 5000M). They share one 10 Gbps root hub with the Orbbec (port 2), and stay plugged in, with cables secured against gait vibration.
  - **Devices:** ROS runs in an LXC container with no `/dev/videoN`. Staff pass the cameras in as `/dev/camera1` (port 1) and `/dev/camera2` (port 3), mapped by physical port. Rules:
    - always open `/dev/camera1` and `/dev/camera2` explicitly;
    - never use `/dev/videoN`, `/dev/v4l/by-*`, or scanning of `/dev/video*` or `/sys/class/video4linux`;
    - re-plugging a camera while the container runs leaves stale nodes, and only a container restart by staff fixes it;
    - a cold boot with both cameras plugged in works without manual steps.
  - **Supervision** (added 2026-11-23; spotty side-camera connection, suspected USB re-enumeration under gait vibration, UNVERIFIED). `side_cameras.launch.py` starts `side_camera_supervisor_node`, which runs one `v4l2_camera_node` per side as a child process with the settings from `side_cameras.yaml` (`supervise:=false` launches the drivers directly, as before). `v4l2_camera` 0.6.2 does not exit when its device goes away: it logs "Error dequeueing buffer" and publishes nothing (from its strings; the live behaviour is UNVERIFIED). The supervisor therefore watches each side's `camera_info`, which the driver publishes with every image (1:1 in the 2026-11-20 bags):
    - no `camera_info` for `stale_s` (3 s), or none `startup_s` (10 s) after a start: SIGINT, then SIGKILL after `kill_timeout_s` (3 s), then a restart after `backoff_s` (2, 5, 10, 30 s; reset by frames);
    - a device that does not open read-write (a dead container node, mode 000) starts no driver and is checked every `device_retry_s` (2 s); the driver starts when it opens;
    - every change goes to the log and `/perception/alerts` (`side_cameras: <side> (<device>): ...`); the other side is never touched; drivers die with the supervisor (`PR_SET_PDEATHSIG`).

    A restart helps only if the container's device node works again: a hang of the driver, or a re-enumeration that gets the old device number back. A re-enumeration onto a new number still needs the node recreated on the host by staff (UNVERIFIED which happens). The rest of the pipeline degrades per camera: the front camera takes the compute of lost side cameras (6.1, 6.3) and the reporter asks for the sides they would have seen (10.7).
  - **Driver:** `v4l2_camera` (`ros-humble-v4l2-camera`), which opens the given path directly. `usb_cam` was rejected: it builds its device list from `/dev/videoN`, so it rejects `/dev/camera1` in the container. `v4l2_camera` is an exec dependency of `lite3_perception` from P1.
  - **Names:** namespaces `/cam_left` and `/cam_right`. Mount frames `cam_left` and `cam_right`; images are stamped with the optical frames `cam_left_optical_frame` and `cam_right_optical_frame` (`camera_frame_id`), which lidar projection and the height check (section 9) need. Code says left and right, never camera1 or camera2. Port 1 (`/dev/camera1`) is left and port 3 (`/dev/camera2`) is right (verified P1 H1, 2026-11-17).
  - **Modes:** identical on both cameras:

    | Format | Resolutions | Max fps |
    |---|---|---|
    | MJPG | 2592x1944 down to 640x480 (9 sizes) | 60 |
    | YUYV | 2592x1944 | 25 |
    | YUYV | 2560x1440, 2048x1536, 1600x1200 | 30 |
    | YUYV | 1920x1080 | 50 |
    | YUYV | 1280x720 and below | 60 |

    Measured:
    - `v4l2-ctl` at MJPG 2592x1944, requesting 30 fps: about 28.7 fps per camera.
    - `v4l2_camera` at YUYV 1280x720, one camera: 33-47 Hz, with gaps up to 0.435 s. `ros2 topic hz` under-reads large images, so this is a lower bound.
    - Both cameras at YUYV 1280x720 through `side_cameras.launch.py`, measured with `tools/topic_rate.py` for 60 s (P1 H1, 2026-11-17):

      | `output_encoding` | Left | Right | Driver CPU (both) | Driver PSS (both) |
      |---|---|---|---|---|
      | `rgb8` | 25.7 Hz, max gap 0.52 s | 35.9 Hz, max gap 0.30 s | 115% of one core | 108 MB |
      | `yuv422_yuy2` | 51.9 Hz, max gap 0.13 s | 33.2 Hz, max gap 0.52 s | 22% | 90 MB |

      The single Python probe receiving about 150 MB/s of raw images may itself drop frames, so the left/right difference and the gaps are not attributed to the cameras.

    The installed `v4l2_camera` has no frame-rate parameter, so the mode's default rate is used. **MJPG is not supported** by the installed `v4l2_camera`: it logs "Current pixel format is not supported yet: MJPG" and crashes with a `cv_bridge` exception (verified P1 H1); the cameras work again on the next YUYV start. Bandwidth: MJPG at any size, or YUYV up to 1280x720, fits on both cameras alongside the Orbbec; full-resolution YUYV on both does not (estimate).
  - **Exposure:** must be node parameters, because the node resets `gain` to 16 and `auto_exposure` to 3 (auto) at start-up, overriding `v4l2-ctl`. `auto_exposure` 1 = manual, 3 = auto. `exposure_time_absolute` is in units of 100 us. Provisional values (validate under site lighting): `auto_exposure: 1`, `exposure_time_absolute: 100` (10 ms), `gain: 32`, `exposure_dynamic_framerate: false` (a boolean parameter, verified P1 H1; so exposure cannot lower the frame rate). The "Permission denied" warning for control 10092545 (`0x9A0001`) is a control-class header and is harmless.
  - **Encoding:** `output_encoding: yuv422_yuy2` (decided 2026-11-17 after P1 H1). `rgb8`, the driver default, converts every frame and cost 115% of one core for both drivers, against 22%; with `yuv422_yuy2` our nodes convert only the frames they process (`core/images.py`). `image_transport` publishes `/cam_<side>/image_raw/compressed` (also `compressedDepth` and `theora`); whether it can compress `yuv422_yuy2` output is UNVERIFIED.
  - **Calibration:** one `camera_info_url` per camera, pointing at `package://lite3_perception/config/calibration/cam_<side>.yaml`. The driver's default URL is the same for both cameras, so it must be overridden. Checkerboard calibration (section 9.1) is not yet done; until then the driver logs an error and a warning that the file is missing and runs uncalibrated (verified P1 H1).
  - **Mounts:** the provisional left mount gave an upside-down image (bag `walk_cells_provisional_20261117`); it is fixed before further bags are recorded (Anton, 2026-11-17), and the detector assumes upright images. `base_link -> cam_left` and `base_link -> cam_right` go in the shared URDF (`docs/SPEC.md` 6.3) once measured: TODO(perception).
- Front camera facts from bag `lite3_20261111_113754` (verified 2026-11-16):
  - **Colour:** 640 x 480 at about 23.5 Hz in the bag, 30 Hz live on the NUC (P1 H2), plumb_bob, fx 460.08, fy 460.24, cx 317.83, cy 237.43.
  - **Depth:** `/camera/depth/image_raw`, 16UC1 (mm), 640 x 480 at about 23 Hz, frame `camera_depth_optical_frame`, fx = fy 373.96 (about 81 deg HFOV). Depth is **not registered to colour** by default: different intrinsics and frames. The section 9.4 depth fallback needs registration, either through the static TF `camera_depth_frame -> camera_color_frame` or through the driver's aligned-depth option (which one: TODO(perception)). Raw depth is most of the bag's size; record it compressed or at a lower rate if it is only a fallback.
  - **Mount (`/tf_static`):** `base_link -> camera_link` is [0.252, -0.001, 0.074] m, pitched about 20 deg down. Whether this is a measured value or a driver default is UNVERIFIED; calibration (9.1) replaces it.
- Subscribe through `image_transport` with compressed images where available, so the detector can move to the workstation unchanged.
- Fix exposure and white balance for the arena lighting; test at the time of day of the run (glare on printed graphics is a known risk).

---

## 6. Node specifications

### 6.1 detector

- **Purpose:** closed-set object detection on all three cameras.
- **Subscribes:** camera images per `cameras.yaml`; `/mission/state`.
- **Publishes:** `/perception/detections/<camera>` (`vision_msgs/Detection2DArray`, class ids are our class names), one message per processed frame, empty ones included. `header` is the image header; boxes are in source-image pixels; `id` is empty.
- **Box scale:** boxes are in the pixels of the camera's `camera_info` resolution. If a received image is smaller than that (a downscaled relay frame, 6.7), the boxes are scaled up to it, so lidar_fusion and qr_reader never see the difference.
- **Behaviour:**
  - Each camera is processed at its own rate, gated on image stamps (`RateGate`, phase-locked, so live and bag replay behave the same). Frames are dropped, never queued: each camera has one pending-frame slot, newest wins.
  - One worker thread decodes, runs inference and publishes, taking the oldest pending frame first; the executor thread only gates frames.
  - Detections below `score_threshold` are dropped. Each anchor takes its best model class; unmapped classes (`classes.yaml`) are dropped; NMS runs per our class.
  - A missing or unusable model, a class map that does not fit the model, or an `imgsz` mismatch gives one FATAL line and exit code 1.
- **Debug images** (2026-11-25, for the laptop dashboard): annotated, downscaled to `debug_image_max_width`, on `/perception/debug/<camera>/image` and `.../compressed`. Built only while that topic has a subscriber (each form only for its own subscribers), at most `debug_image_rate_hz` per camera in stamp time (`DebugImageGate`; 0 = every processed frame). Without a viewer they cost nothing, so they stay enabled in competition runs (Anton). A ROS subscriber cannot throttle a publisher, so this is where the camera stream to the laptop is limited.
- **Mission state:** on `ON_STAIRS` and `ON_TERRAIN`, the cameras in `reduced_rate_cameras` drop to `side_rate_reduced_hz` (default 1 Hz) to free CPU for navigation.
- **Lost cameras** (added 2026-11-23): a camera in `fallback_watch_cameras` (`[left, right]`) with no image for `camera_lost_s` (3 s), or none `camera_startup_s` (20 s) after start, is lost. With n lost, `fallback_camera` (`front`; `""` = off) runs at `fallback_rate_hz[n - 1]` (13, 16 Hz: 3 Hz more per lost side, so the total frame rate stays the same; provisional), and back at its own rate when they send again. Logged at each change. The fallback camera must not be watched or in `reduced_rate_cameras`.
- **Parameters:** `model_path` (a model directory; relative paths are under the package's `models/`), `class_map`, `device` (`CPU`), `num_threads` (2), `imgsz` (416), `score_threshold` (0.35), `nms_iou` (0.5), `max_detections` (50), per-camera rates, `reduced_rate_cameras` (`[left, right]`), `side_rate_reduced_hz`, `fallback_camera`, `fallback_watch_cameras`, `fallback_rate_hz`, `camera_lost_s`, `camera_startup_s`, `publish_debug_image` (true since 2026-11-25; also a launch argument), `debug_image_rate_hz` (1.0), `debug_image_max_width` (640), `debug_jpeg_quality` (80), `stats_log_period_s` (30).

### 6.2 lidar_fusion

- **Purpose:** give each detection an `arena` position, camera position, range and (survivors) top height.
- **Subscribes:** `/perception/detections/<camera>`, `/perception/scene_boxes/<camera>` (10.9), `/perception/qr_boxes/<camera>` (decoded QR codes, 6.3), camera `camera_info`, the lidar cloud, TF.
- **Publishes:** `/perception/located`, `/perception/debug/rejected`.
- **Per-class rules** (height check, floor ray, floor point, blind-zone fallback) use the part of the class before the first `:`, so a decode `qr:<text>` follows the `qr` rules: placed like a print (blind-zone fallback, no height check), its text kept in the class name (added 2026-11-24).
- **Algorithm:** section 9. Uneven-terrain detections use the floor ray instead (section 8.4).
- **Built in-house**, using `ultralytics_ros`'s `tracker_with_cloud_node` as a reference only.
- **Parameters:**
  - `cloud_topic`, `arena_frame`, and `fixed_frame` (`odom`; scans are accumulated in it);
  - `cloud_accumulation_s` (0.3), `cloud_lookahead_s` (0.1) and `cloud_max_age_s` (1.0; 2.0 with `compute:=workstation`, so detections that arrive late over the network still find their scans, 6.8);
  - `tf_wait_s` (0.3) and `process_period_s` (0.05);
  - `box_shrink` (0.1; the box's width and height are scaled by 1 - `box_shrink`), `cluster_tolerance_m` (0.1) and `min_cluster_points` (5);
  - `survivor_max_top_height_m` (0.6);
  - the per-class rules `height_check_classes` (`[survivor]`), `floor_ray_classes` (`[uneven_terrain]`) and `floor_point_classes` (`[stairs]`);
  - `stats_log_period_s` (30).
- **Waiting for data:** a detection waits for the TF at its image stamp, and for a scan stamped at least `cloud_lookahead_s` after it, for up to `tf_wait_s`. It is then published without a position. The executor never blocks on TF. One `LocatedDetectionArray` is published per input array, empty ones included.

### 6.3 qr_reader

- **Purpose:** find and decode QR codes.
- **Subscribes:** camera images at full resolution, `/perception/detections/<camera>`, `/mission/state`.
- **Publishes:** `/perception/qr`; each decode also as a `vision_msgs/Detection2DArray` on `qr_boxes_topic_prefix`/`<camera>` (`/perception/qr_boxes`), class `qr_class_prefix` + text (`qr:<text>`), with the image header and the decode's box, for lidar_fusion to place (added 2026-11-24: booklet v6.4 tells M03 from M05 by the QR code's cell, 11.2).
- **Two paths** (decided 2026-11-20). **zxing-cpp** both finds and decodes codes in a whole frame, so reading codes does not depend on the detector:
  1. **Full-frame scan (main path).** Each camera in `scan_cameras` is gated on image stamps at its rate in `scan_rate_hz`, with the detector's `RateGate`, so live and bag replay behave the same. Each gated frame is decoded whole, in grayscale, at 1x. Defaults: left and right 3 Hz, front 1 Hz. QR codes are on the side walls of rooms (`docs/SPEC.md` 1), which the side cameras face from inside the cell.
  2. **Crop path (small codes, from P8).** When a `qr_code` detection arrives, its box (with `crop_margin`) is cropped from the matching full-resolution frame and decoded at 1x. If that fails, the crop is upscaled `crop_upscale` times (2, cubic) and decoded once more. This reads codes too small to decode in the whole frame. A detection's frame is not scanned whole again if the scan already decoded it. The COCO model has no `qr_code` class, so this path is idle until the P8 model.

  The bbox of a scan decode is the axis-aligned box of zxing-cpp's corner points, in source-image pixels. Publish each successful decode from either path; repeats are allowed.
- **Threads:** decoding runs on one worker thread, never on the executor. Each camera has one pending-frame slot for the scan, newest wins, and the crop path has a short queue (`crop_queue` 4, oldest dropped). Crops are taken first, because they come from a detection that saw a code.
- **Mission state:** the scan pauses during `ON_STAIRS` and `ON_TERRAIN`, to free CPU, and because frames taken while the body pitches are unusable. Crops continue.
- **Lost cameras** (added 2026-11-23): lost as in 6.1, judged from qr_reader's own image arrivals. With n of `fallback_watch_cameras` lost, `fallback_camera` (`front`) scans at `fallback_scan_rate_hz[n - 1]` (3, 5 Hz; provisional: a side frame has 3x the pixels of a front frame), and its image buffer follows `detector_fallback_rate_hz` (must match the detector's `fallback_rate_hz`).
- **Image buffer:** full-resolution frames are kept in a ring buffer per camera for `image_buffer_s` (2.0) and matched to a detection by its header stamp, never by arrival order. Detections can arrive hundreds of milliseconds after their frame, especially from a workstation detector (6.8). A detection whose frame has left the buffer is dropped and counted in the stats log. **Only the frames the detector will process are kept** (P3): qr_reader runs the detector's `RateGate` at the same rates (`cameras.yaml`, and the reduced side rate from `detector_reduced_rate_cameras` and `detector_side_rate_reduced_hz`, which must match the detector's) on the same stamps, so about 6 frames per side camera are held instead of every raw frame (about 1.8 MB each at 1280 x 720). A frame received by one node and not the other shows up as a detection without a frame, counted.
- **APPROACH before P8:** without a `qr_code` class there is no box to call too small, so no APPROACH request (10.7). zxing-cpp 3.1.1's `read_barcodes(..., return_errors=True)` **does report codes too small to decode** (verified P3, walk A 2026-11-21: the 10 cm code with a 27-character message gave 160 undecoded finds at 55-65 s and 87 at 134-140 s on the left camera, with positions, and no decode). qr_reader counts them in its stats (`count_undecoded`). Feeding them to APPROACH before P8 is a later decision, not part of P3.
- **Cost:** on the dev machine (P3 Q5, walk A replay, 2026-11-21): 2.8-2.9 ms per 1280 x 720 side frame and 1.3 ms per 640 x 480 front frame, decode only; 1.9% of one core at the defaults. The 2026-11-17 estimate (25 ms per side frame, 16%) was pessimistic. The NUC is measured in P7; lower `scan_rate_hz` if needed.
- **Reading range (P3, walk A):** a 10 cm code with a one-letter text (version 1) decoded from the stops at 79, 86-108 and 114 s on the right, front and left cameras; the same code from about 1.7 m (30.5 s) did not. A 10 cm code with a 27-character message (version 2) never decoded on the left camera from about 0.5-1 m in the bag's JPEG side frames, and no crop or upscale (x2-x4, three binarizers) read it: its modules are blurred to about 3 px. Competition messages are sentences, so expect to need the robot closer, the 15 cm size, or raw frames (the live side images are raw, not JPEG).
- **Stats:** every `stats_log_period_s`, per camera and path: frames decoded, decodes, ms per frame, frames dropped.
- **Decoder:** zxing-cpp (`zxingcpp.read_barcodes`), pinned in `requirements.txt` as `zxing-cpp==3.1.1`, behind one function in `core/qr_decode.py` so it can be swapped. OpenCV `QRCodeDetector` is not used: the Ubuntu 22.04 apt OpenCV (4.5.4) is built without QUIRC, so it finds codes but never decodes them. Pip OpenCV wheels would shadow the system `cv2` for every Python process of the user and may need a newer numpy than Humble's. Evaluation in `HISTORY_PERCEPTION.md` (2026-11-17).
- **Install on the robot, the workstation and the dev machine (owner runs it once, as early as possible; procedure "Early: zxing-cpp" in `PLAN_P2_PERCEPTION.md`; needs internet and `pip` on each machine, UNVERIFIED on the robot):**

  ```bash
  cd <workspace root on the robot>          # after pulling the branch that adds the pin
  python3 -m pip install --user -r src/perception/lite3_perception/requirements.txt
  python3 -m pip show zxing-cpp             # expect Version: 3.1.1
  python3 -c "import zxingcpp"              # must not error
  ```

  `--user` installs into `~/.local` without `sudo` and adds no module that shadows a system one. Dev machines run the same command.
- **Parameters:** `scan_cameras` (`[front, left, right]`), `scan_rate_hz` (one per scan camera: 1.0, 3.0, 3.0), `qr_class` (`qr_code`), `crop_margin` (0.2), `crop_upscale` (2.0), `crop_queue` (4), `min_box_px` (40; below this the reporter may request APPROACH), `image_buffer_s` (2.0), `detector_reduced_rate_cameras` and `detector_side_rate_reduced_hz` (the detector's values), `fallback_camera`, `fallback_watch_cameras`, `fallback_scan_rate_hz`, `detector_fallback_rate_hz`, `camera_lost_s`, `camera_startup_s`, `count_undecoded` (true), `stats_log_period_s` (30).
- QR codes are 10-15 cm. Reading them from inside the cell, near its centre, is expected to work; revisit if testing shows otherwise.

### 6.4 scene_query

- **Purpose:** the only client of the VLM backends.
- **Subscribes:** `/perception/scene_requests`. **Publishes:** `/perception/scene_results`.
- **Behaviour:** every request goes to each backend in `backends` (`[course]`, the only one allowed since 2026-11-26; any other name stops the node at start-up) (section 12). Each backend has its own worker thread, its own queue (`max_queue` 3, oldest dropped first) and its own circuit breaker, and has one request in flight at a time. Each backend publishes its own result as soon as it has one. HTTP calls never run on the executor thread. Failure warnings are throttled per backend. A stats line every `stats_log_period_s` (30) gives each backend's successes and failures by cause, and the cloud tokens and estimated cost (`cloud_price_in_per_m`, `cloud_price_out_per_m`), with the cloud total since start. Live requests pass the group gate (12.4).
- **Replay backend (bag tests only):** with `backend_mode: replay` and `replay_path` (a reply file saved by `tools/vlm_eval.py`), each backend answers from the recorded replies for the request's cell, in order (the n-th request for a cell gets the n-th recorded reply, the last one repeated), after the recorded latency. A cell with no recorded reply gets `success=false`. It is set only by test launch arguments, never in `perception.yaml`, and the node logs it at `WARN` at startup.

### 6.5 reporter

- **Purpose:** the decision-maker of the section. Holds the per-cell map and the state of every task.
- **Subscribes:** `/perception/located`, `/perception/qr`, `/perception/scene_results`, `/perception/task_status`, camera images (frame buffers), `/imu/data` (sharpness), `/mission/state`, TF.
- **Publishes:** `/perception/scene_requests`, `/perception/task_submissions`, `/reports`, `/reports/markers`, `/perception/alerts`, `/perception/hints`, `/perception/attention`, `/perception/debug/cell_map`.
- **Logic:** sections 10 and 11.
- **Detection-loss alert:** if no message arrives on `/perception/detections/<camera>` for `detections_timeout_s` (3) per camera, raise one alert on `/perception/alerts` and log it at `ERROR`; raise one more when messages resume. A camera with no message at all within `detections_startup_s` (20) of the reporter's start raises the same alert. Empty arrays count as messages, so this means the detector, or the link to it (6.8), has stopped. It applies in both compute modes.
- **As built (P6, 2026-11-21):**
  - Logic in `core/cell_map.py` (votes, resolution), `core/tasks.py` (candidates, submit and overwrite rules, final submissions), `core/cell_trigger.py` (passes and query moments), `core/hints.py` (hints with stable ids, attention requests), `core/frames.py` (frame ring, frame choice, open-view ray cast, mosaics); the node only wires topics and TF.
  - **Frame ring memory:** each camera's frames are kept at `frame_buffer_hz` (4) for `frame_buffer_s` (5), so about 20 frames per camera instead of every raw frame (raw side frames are 1.8 MB).
  - **Map:** `map_topic` `/map` (`nav_msgs/OccupancyGrid`, latched, as slam_toolbox publishes it in the walk A bag); the open-view ray is cast in the map's frame from the camera's optical-frame pose at the frame stamp. With no map the view is kept. The topic is UNVERIFIED for mission_nav's final stack.
  - **Mission state history:** queries are blocked by the state at the frame time (node clock), so TF stamps and the node clock must agree (true on the robot, and in bag replay with sim time).
  - **A submitted hypothesis that no longer exists** (its cell's scene was re-resolved) counts as 0 support, so the changed version replaces it once it has `overwrite_margin` of support (11.3 rule 3).
  - **SECOND_VIEW** is asked when the robot's pass ends, for cells holding votes but no resolved scene (not the robot's current cell), and cancelled when the cell resolves.

### 6.6 scoring_client

- **Purpose:** deliver task results to the scoring server. Transport only: it decides how to deliver, never what.
- **Subscribes:** `/perception/task_submissions`. **Publishes:** `/perception/task_status`.
- **Logic:** section 13.

### 6.7 image_relay

Built 2026-11-24 (`nodes/image_relay_node.py`, `launch/perception_workstation.launch.py`, `compute` and `detector_model` launch arguments, `build_info.py`); AUTO test `test_bag_compute_fallback.py`.

- **Purpose:** send the workstation detector only the frames it will process, compressed, so the side cameras' raw images (about 55 MB/s each) never cross Wi-Fi. Runs on the NUC, only with `compute:=workstation` (6.8).
- **Subscribes:** camera images per `cameras.yaml` (the same topics and transports the onboard detector uses); `/mission/state`.
- **Publishes:** `/perception/relay/<camera>/compressed` (`sensor_msgs/CompressedImage`, JPEG), header copied from the source image (stamp and optical frame unchanged). QoS best effort, keep last 1.
- **Behaviour:**
  - Gates each camera with the detector's `RateGate` and per-camera rates, including the reduced side rate on `ON_STAIRS` and `ON_TERRAIN`, so it sends what the detector would process and nothing more.
  - Decodes (`core/images.py`), optionally downscales to `relay_max_width`, and encodes JPEG at `relay_jpeg_quality`. The front camera's existing JPEG is forwarded as is when no downscale is needed.
  - One worker thread, one pending-frame slot per camera, newest wins (as the detector).
  - Logs rates, bytes per second and encode time every `stats_log_period_s`.
- **Parameters:** per-camera rates (the detector's, from the same YAML block), `relay_max_width` (0 = full resolution; 832 is the first fallback if the link is congested), `relay_jpeg_quality` (80), `stats_log_period_s` (30).
- **Expected load (estimate, UNVERIFIED):** front 10 Hz at about 40 KB, sides 3 Hz at about 150 KB each at full resolution: about 1.3 MB/s in total; encoding about 10% of one NUC core.

### 6.8 Compute placement

The detector is the main CPU load (146% of one core of about 300% for perception, P1 H2). If the NUC cannot also run navigation, the detector moves to the workstation, which is on RI_network and in the same ROS domain. Only the detector moves:

| Node | Where with `compute:=workstation` | Why |
|---|---|---|
| detector | workstation | The main CPU load; its input is cut to about 1.3 MB/s by image_relay |
| image_relay | NUC (new) | Rate-gates and compresses frames before they cross Wi-Fi |
| lidar_fusion | NUC | Would need `/livox/points` (about 5 MB/s) and TF over Wi-Fi |
| qr_reader | NUC | Needs full-resolution frames; matches remote detections by stamp (6.3) |
| reporter | NUC | Needs camera frame buffers for mosaics |
| scene_query, scoring_client | NUC | I/O only; keep working if the workstation fails |
| static_frames, side-camera drivers | NUC | Unchanged |

**Launch.** One argument chooses the mode, before the run (no parameters change during a run):

```bash
# NUC: everything except the detector, plus image_relay
ros2 launch lite3_perception perception.launch.py compute:=workstation
# Workstation: the detector alone, reading /perception/relay/<camera>/compressed
ros2 launch lite3_perception perception_workstation.launch.py
```

- `compute:=onboard` is the default and is today's behaviour.
- `compute:=workstation` on the NUC drops the detector and starts image_relay, and sets lidar_fusion's `cloud_max_age_s` to 2.0 (6.2).
- `perception_workstation.launch.py` starts the detector with the relay topics as its inputs (compressed transport) and the same `perception.yaml`.
- On the robot, `tools/bringup.sh up --workstation` (added 2026-11-26) adds `compute:=workstation`. Before anything starts, it checks that `/detector` is on the network and that its `build_commit` equals the NUC's HEAD; after start-up, it checks `/perception/detections/front` has a rate. `bringup.sh workstation` on the workstation runs `perception_workstation.launch.py` in the foreground and warns if `ROS_DOMAIN_ID` is not 9 or `ROS_LOCALHOST_ONLY` is 1. Owner decision 2026-11-26: competition runs use the workstation detector, after run2 (2026-11-25) showed load average 18 on the NUC with both stacks. UNVERIFIED on the robot: relay bandwidth and detection latency over Wi-Fi, and the NUC's CPU saving.
- `detector_model:=<dir under models/>` (both launch files) overrides `model_path`. The ladder, cheapest first: onboard FP32; onboard INT8 (`detector_model:=yolo11n_coco_416_int8_openvino`; 17 ms and 83% CPU against 35 ms and 146%, P1 H2, accuracy to be checked on the bags); workstation.
- When `lite3_bringup` includes `perception.launch.py`, it must pass `compute` and `detector_model` through (a shared change, proposed when that include is written).

**Rules and checks:**

- **Same commit on both machines.** Both launch files log `git rev-parse --short HEAD`. The detector publishes its commit as a read-only parameter `build_commit`; image_relay reads it at startup and raises an alert on `/perception/alerts` on a mismatch or if it cannot read it within 10 s.
- **Latency** is measured on the NUC: the arrival time of a detection minus its image stamp, both on the NUC's clock, so no clock sync is needed. lidar_fusion and qr_reader log its median and p95. (`core/latency.py`, in their stats lines; built 2026-11-24.) Everything else uses image stamps, so correctness does not depend on the workstation's clock.
- **Link loss:** detections stop, so local survivor votes, hints and the QR crop path stop. The VLM path and the QR full-frame scan (6.3), which reads most codes, continue, and the reporter's detection-loss alert (6.5) fires. A local standby detector with automatic failover is deferred (section 17).
- **Hint age:** mission_nav acts only on curtain hints under about 1 s old (`docs/SPEC.md` 7.3). The offload latency comes out of that budget; mission_nav is told when this mode is used.
- **DDS over Wi-Fi:** the large messages are the relay images, best effort, keep last 1. Detections are small and reliable. The interface restriction for DDS on the robot is the shared TODO in `docs/SPEC.md` section 3.
- Workstation CPU and whether OpenVINO meets the detector rates on it: UNVERIFIED; OpenVINO cannot use its NVIDIA GPU, so it runs on the CPU (benchmark before P7).

---

## 7. Detector model

### Classes

| Our class | Meaning | Used for |
|---|---|---|
| `survivor` | printed picture of a person | survivor votes (section 10.4) |
| `qr_code` | printed QR code | upscaled crops for codes too small to decode in the whole frame (6.3); APPROACH requests |
| `curtain` | hanging curtain | hint to mission_nav |
| `stairs` | staircase | hint to mission_nav |
| `uneven_terrain` | rubble-like cell | hint to mission_nav |

Scenes, objects and hazards are not detector classes; they come from the VLMs.

### Weights, in order

1. **Pretrained first.** COCO-pretrained YOLO11: `person` maps to `survivor`. COCO has no curtain, stairs, terrain or QR classes.
2. **Fine-tune our own model on the five classes.** Photos of our printed survivors, QR codes, curtains, stairs and terrain in the lab, plus practice-arena photos from 23 Nov. Auto-label on the workstation with an open-vocabulary detector (YOLO-World or Grounding DINO), check every label by hand, then train YOLO11n (or YOLO11s if the CPU budget allows). Scripts live in `tools/`.
   Done 2026-11-24 (`lite3_p8_y11n_416_openvino`, deployed; INT8 `lite3_p8_y11n_416_int8_openvino`): labelled with Gemini instead of YOLO-World or Grounding DINO (Anton, 2026-11-24), trained on the dev machine's GTX 980; `PLAN_P8_PERCEPTION.md`. `class_map: auto` picks the `classes.yaml` map that fits the model.

### Runtime

- Export to OpenVINO at the input size used with `tools/export_detector.py` (Ultralytics export, static 1 x 3 x 416 x 416 input, output 1 x 84 x 3549 for COCO); INT8 export is available with `--int8`.
- **Runtime: the OpenVINO Python runtime directly** (`openvino` in `requirements.txt`), with our own letterbox, post-processing and NMS in `core/` (decided 2026-11-17). Ultralytics is not installed on the robot: it requires PyTorch (verified: `torch` is a hard dependency), and its pip install pulls numpy 2 and `opencv-python`, which would replace the system numpy and `cv2` for every ROS Python process if installed with `--user`. Ultralytics lives only in a dev-machine venv for export and for `tools/check_parity.py`, which checks our pipeline against Ultralytics `predict` on the same model.
- Benchmark on the NUC **with SLAM and Nav2 running**. Targets: front camera 10 Hz; side cameras at least 2 Hz; perception total RAM under about 1.5 GB (target). Measured in P1 H2 (2026-11-19) against `lite3_launcher` as the SLAM and Nav2 stack, with 2 threads FP32:
  - rates: front 9.8-10.0 Hz, sides 3.0 Hz, sitting and walking;
  - inference: 35 ms per frame;
  - memory: 530 MB PSS for perception, side-camera drivers included;
  - CPU: about 300% of one core for perception, of which the detector takes 146%.
  INT8 takes 17 ms and 83% CPU, with its accuracy not yet checked. Details: `logs/2026-11-19_P1_H2/README.md`.
- Fallback: run the detector on the workstation (`compute:=workstation`, section 6.8), after INT8 on the NUC. Depends on RI_network.

---

## 8. Cells and positions

All positions are in the `arena` frame; cells and the `map -> arena` transform are defined in `docs/SPEC.md` section 6. `cell_pitch_m` is read from `lite3_bringup/config/arena.yaml`.

### 8.1 Point targets: margin bias, then snap

Used for survivors and QR codes. Prints on walls sit on cell boundaries, about 0.51 m from either cell centre, so plain rounding is unreliable. Per axis (x, then y):

1. Offset from the nearest cell centre: `d = p - round(p / pitch) * pitch`.
2. If `|d| > pitch / 2 - cell_margin_threshold_m`, the point is near a boundary on this axis: shift it towards the camera's coordinate on the same axis by `cell_bias_m`.
3. Snap: cell index `round(p / pitch)`.

Defaults: `cell_margin_threshold_m` 0.15, `cell_bias_m` 0.3. A wall point 0.51 m from the correct centre ends 0.21 m from it.

A wall print always faces into the cell the camera is in, so biasing towards the camera is correct for prints. The only failure is a free-standing object near an open boundary viewed from the neighbouring cell.

### 8.2 Items from the VLM

Objects, hazards, scenes and the VLM's survivor flag belong to the cell the request was taken in. The open-view check (section 10.2) keeps neighbouring cells out of the images.

### 8.3 Stairs

Stairs are a one-cell obstacle, so near and far in the hint are both the stairs cell.

- **Cell:** lidar position (section 9), moved `stairs_depth_bias_m` (0.25) away from the camera, then snapped to the nearest cell centre. The nearest lidar cluster is the first step's front edge, on the boundary with the cell the robot stands in, so without the move a head-on view from the cell before snaps to that cell (walk B: 3 of 107 front detections in the stairs cell; with it 90 of 107). Changed 2026-11-24 (Anton); was "No bias: stairs fill the cell".
- **Cameras:** only `stairs_hint_cameras` (`[front]`). The stairs hint is for switching gaits one cell before the stairs (and back one cell after), which needs the head-on front view; side views placed the stairs in neighbouring cells (Anton, 2026-11-24).
- **Hint `position`:** the nearest observed point where the stairs meet the floor (approximate), from the floor ray at the bottom-centre pixel of the box (as in 8.4, without snapping). Mission_nav uses it to line up on the first step.

### 8.4 Uneven terrain

Lidar is unreliable for low rubble, which often sits in the lidar's near blind zone. Instead:

1. Turn the bottom-centre pixel of the box into a ray (`projectPixelTo3dRay`).
2. Transform it into `arena` at the image stamp.
3. Intersect it with the floor plane z = 0 and snap the intersection to a cell centre.

### 8.5 Curtains

Curtains hang on the boundary between two cells.

1. Locate the curtain with lidar (section 9). Whether the fabric returns enough points is UNVERIFIED.
2. Find the nearest boundary line: vertical lines x = (k + 0.5) · pitch and horizontal lines y = (k + 0.5) · pitch.
3. The two cells either side of that boundary are the pair; the one on the camera's side is `near`, the other `far`.
4. Near a corner, where the point is within `corner_ambiguity_m` (0.15) of both a vertical and a horizontal boundary, choose the boundary the camera is looking across: the axis with the larger camera-to-curtain distance.
5. `position` in the hint is the midpoint of the shared boundary.

---

## 9. Locating detections with the lidar

### 9.1 Setup, once per camera

1. **Intrinsics:** checkerboard calibration with ROS 2 `camera_calibration` (not yet installed). The Orbbec publishes factory intrinsics.
2. **Camera-lidar extrinsics:** start from the CAD mounts; refine with `direct_visual_lidar_calibration` (ROS 2, has a Livox example). Publish as fixed joints in the shared URDF.
3. **Check** before every session and run: overlay projected lidar points on each camera image (a debug mode of lidar_fusion).

### 9.2 Per detection

1. Take the lidar cloud around the image stamp: accumulate `cloud_accumulation_s` of scans, or use `fast_lio`'s registered cloud (denser, motion-corrected; topic UNVERIFIED).
2. Transform it into the camera optical frame with tf2 at the image stamp.
3. Project with the intrinsics (`image_geometry.PinholeCameraModel`); keep points in front of the camera.
4. Keep points inside the box shrunk by `box_shrink`; cluster (Euclidean, `cluster_tolerance_m`); take the nearest cluster with at least `min_cluster_points`.
5. Transform its centroid into `arena`: `position`. Also record `camera_position` and `range_m` (horizontal distance from the camera).

Printed survivors on walls return wall points, which give the right cell after the margin bias.

### 9.3 Survivor height check

The arena walls are 0.55 m tall (Anton, 2026-11-24; earlier 0.35-0.5 m), just above the side cameras (about 0.43 m), so the upper bodies of spectators, marshals and teammates outside the arena are visible and a person detector fires on them. Lidar position alone does not filter them: a person behind a wall may be placed *on* the wall, the nearest cluster in the box.

For every `survivor` detection:

1. Turn the top-centre pixel of the box into a ray (`projectPixelTo3dRay`).
2. Transform the ray into `arena` with tf2 at the image stamp (the TF tree includes body pitch and roll).
3. Extend the ray until its horizontal distance equals `range_m`; its z there is the box-top height above the floor (`arena` z = 0 is the floor).
4. If it exceeds `survivor_max_top_height_m` (0.6), set `valid=false`, publish on the debug topic, and give no survivor vote.
5. If the box's top edge is within `survivor_top_edge_px` (8) of the image top, the box is cut off and step 3 measured only its visible part (the legs of a person standing close: walk A 2026-11-23, 60-64 s): set `valid=false` with reason `survivor top cut off` (added 2026-11-24, Anton). 0 turns it off.
6. If fewer than `survivor_near_min_share` (0.35) of the lidar points in the box lie within `survivor_near_margin_m` (0.25) of the target's range, the box shows mostly something farther away: the person is seen through a gap and the nearest cluster is a post or panel edge in front (walk A 2026-11-23, 89-91 s: a person seated outside the arena between two panels, 8-10% of the box's points near the placed range). Set `valid=false` with reason `survivor seen through a gap` (added 2026-11-24). Only with at least `survivor_near_min_points` (30) points in the box and a range of at least `survivor_near_min_range_m` (0.45; the lidar sees little closer), and not for blind-zone positions (9.4). 0 turns it off. Tuned on 29 detections of walk A: rejects the seated person, keeps all 24 of p1's.
7. If the box's bottom edge, at the target's range, is higher than `survivor_max_bottom_height_m` (0.45), the box shows something above or behind a wall, not a print on it: prints hang on the 0.55 m walls and are at least about 0.1 m tall. Set `valid=false` with reason `survivor above the wall top` (added 2026-11-24, after walk B showed a head over a panel 0.4 m from the robot, placed on the panel with a top of 0.57-0.60 m; checked on walk A only, since B is the held-out bag). 0 turns it off.

Range is essential: angle alone cannot separate a far spectator from a near print. The remaining gap (a person far back, located on a wall in front of them) is reduced by the VLM's `printed_person_visible`. A depth-consistency test is deferred; add it only if testing shows false survivors getting through.

### 9.4 Fallbacks

- **Ray-cast on the 2D map (blind zone, as built 2026-11-21):** for a `blind_zone_classes` detection (survivor; decoded QR codes `qr`, added 2026-11-24) with no lidar cluster:
  1. The box-bottom-centre ray's floor hit bounds the target's horizontal distance, since the box bottom is at or above the floor. Beyond `blind_zone_max_range_m` (1.2) the fallback is not used.
  2. Cast a ray from the camera along the box-centre bearing across `/map`, up to that bound plus `blind_zone_range_margin_m` (0.15), and take the first occupied cell (value at least `map_occupied_threshold`) as the wall the print is on.
  3. Position: that wall point backed off `blind_zone_wall_backoff_m` (0.1) towards the camera, so the margin bias keeps it on the camera's side. The height check (9.3) uses the wall range.
  4. No wall within reach, no map, or no `map -> arena` TF: no position, as without the fallback.
  5. Maps larger than `map_max_cells` (4,000,000; a SLAM failure) are dropped, in lidar_fusion and the reporter: the fallback and the open-view check are off until a smaller map arrives. Maps are held as one byte per cell.

  A person behind a wall with hidden feet has a box bottom at the wall top, whose floor hit is far beyond the bound, so the fallback does not place them. The lidar fusion stats line counts the fallback's positions (`blind_zone`).
- **Front depth camera:** for detections with no lidar points in the front camera, use the Orbbec depth inside the box.

### 9.5 Caveat

The Livox's vertical field of view and mount height leave a blind zone low and close to the robot, so a nearby 0.5 m prop may get no points.

Measured on walk A (2026-11-21, start stop, Livox 0.465 m above the floor and pitched down 15 deg): the lowest beam is at about -21 deg straight ahead (floor first seen about 1.2 m away), -12 to -18 deg at 30-90 deg off the front, and about -2 deg to +8 deg to the sides and rear. The side cameras therefore get no lidar points on anything low near the robot, such as a print low on the wall of the robot's own cell; section 9.4 places these.

---

## 10. Cell queries and the cell map

### 10.1 When a cell is queried

- The reporter tracks the robot's cell from TF (`arena -> base_link`) at `pose_rate_hz` (5).
- **Pose-jump guard** (`core/pose_guard.py`, as built 2026-11-21): a pose step of at least `pose_jump_min_m` (0.4) faster than `pose_max_speed_mps` (2.0; walking peaks at 1.4 m/s on walk A) marks the pose untrusted. The pass in progress is dropped, and there are no queries, survivor votes or hints until `pose_hold_s` (10) pass without another such step. Both changes raise an alert. Walk A's SLAM failure at 76.6 s triggers it.
- Not every grid position is a cell, and props may block a cell's centre (`docs/SPEC.md` sections 1, 6.2 and 7.3). The robot may never get close to the centre of a scene cell, so the query does not depend on reaching it.
- A **pass** through a cell lasts while `base_link` is inside the cell and at least `query_min_inside_m` (0.05; 0.15 until 2026-11-24) from each of its boundaries. Leaving that inner region ends the pass.
- On each pass the cell is queried once, at the first of:
  - **near the centre:** `base_link` comes within `query_centre_radius_m` (0.25) of the centre; frames from that moment;
  - **closest approach:** the pass ends, or the distance to the centre grows by `query_retreat_m` (0.1) past its minimum on this pass; frames from the moment of that minimum.

  The frame ring buffers keep `frame_buffer_s` (5) per camera, so the closest-approach frames are still there when the pass ends. If they have already left the buffer, the oldest frames are used.
- A pass is queried only if:
  - fewer than `max_queries_per_cell` (2) requests have been sent for the cell, and
  - it is the cell's first pass, or the cell is still unresolved (10.5), and
  - mission state is not `ON_STAIRS`, `ON_TERRAIN` or `PUSHING_CURTAIN` at the frame time (frames are unusable while the body pitches).
- **Neighbour pass** (added 2026-11-24, Anton; walk B passed three of its four scene cells without entering them, 0.61-0.88 m from their centres): props may fill a cell or leave free space only at its edge, so a cell the robot passes alongside is queried too. While `base_link` is within `query_neighbour_radius_m` (0.85, was 0.75 until 2026-11-25: walk B passed its blocked market cell at 0.78 m; 0 turns it off) of a cell's centre, in that cell's edge band or in a cell sharing a side with it, but not in its inner region, it is a neighbour pass of that cell. It queries once at its closest approach (the distance grows by `query_retreat_m` past its minimum, or the pass ends), with the same limits (`max_queries_per_cell`, unresolved, mission state at the frame time). Entering the cell's inner region cancels it (the cell's own pass applies), and a cell the robot was inside is not neighbour-passed again until the robot is further than `query_neighbour_radius_m` from its centre. Only cameras whose HFOV contains the cell's centre are used; the open-view check (10.2) measures the ray through the cell from outside it, with `neighbour_wall_max_range_m` (1.6) for `wall_max_range_m`; no blind-view request (10.7) is raised. The robot's own cell may show in these views; `scene_min_requests` (2) limits what one such query can resolve.
- This is a sensor-based trigger (localisation reports the cell), as the booklet requires (p. 17).

### 10.2 Building the request image

1. **Frames:** for each camera, take the frame within `frame_window_s` (0.5) of the query moment (10.1: the trigger, or the closest approach) with the lowest IMU angular rate; break ties by Laplacian variance. No pause is needed: the side cameras are global-shutter and the front camera gave usable images on the move in team tests.
2. **Open-view check:** a view that looks through an opening shows a neighbouring cell and would put its items in the wrong cell. For each camera, ray-cast from the camera's position at the frame time (TF) along its optical axis across the occupancy grid. The camera may be well off the cell centre (10.1). Only a wall of the queried cell closes a view: the ray's reach is the distance to where it leaves the queried cell plus `wall_beyond_cell_m` (0.1, wall thickness and map blur), at most `wall_max_range_m` (0.8). If no occupied cell lies within that reach, the view is open and is left out (`exclude_open_views`, default true). A prop in the next cell, seen across an open boundary, therefore does not close the view (walk A, (1, 1) request 4, 2026-11-21). Side frames are often newer than the newest `odom -> base_link` (about 10 Hz, stamps 0.02-0.26 s behind on walk A); the check then uses the newest transform if it is at most `view_tf_tolerance_s` (0.3) older, and logs and keeps the view if there is none. Walls are now 0.55 m tall (2026-11-24), above the cameras (about 0.43 m), so a camera should no longer see over a wall that closes its ray; with the earlier 0.35-0.5 m walls it could (walk A 2026-11-20, (0, 0) left view shows the market sign), which the 2D map cannot tell. Map topic TODO(mission_nav). Whether the walls appear reliably in the map is UNVERIFIED.
3. **Mosaic:** tile the remaining views into one image within 1024 x 768, keeping aspect ratio (`mosaic_layout`: `grid` or `per_camera`, which sends one request per view). Choose the layout in P4 by testing whether objects stay recognisable at mosaic resolution.
4. If no view remains, the cell is not queried on this pass.

### 10.3 What each backend answers

The prompt (`prompts.yaml`) states that the images show one cell of an arena, taken from inside that cell (not necessarily at its centre), that props are miniatures or printed stand-ins to be read as the real thing, and that answers must come from the given lists. It asks for JSON only:

```json
{
  "scene_type": "one of scene_types, or none",
  "object_labels": ["subset of object_labels"],
  "hazard_labels": ["subset of hazard_labels"],
  "printed_person_visible": false,
  "qr_visible": false,
  "confidence": 0.0,
  "evidence": "short observation"
}
```

The lists are inserted from `competition.yaml` at startup, so a vocabulary change needs no prompt edit.

### 10.4 Votes

Each cell keeps scores for every hypothesis. Sources and weights:

| Evidence | Votes for | Weight |
|---|---|---|
| Successful `SceneResult` with confidence >= `vlm_min_conf` (0.5) | its `scene_type`; each object and hazard label; survivor if `printed_person_visible` | `w_course` (1.0) (`w_cloud` removed 2026-11-26; results from any other backend carry no weight) |
| Persistent, valid `survivor` detection placed in the cell (persistent: `persist_frames` 3 within `persist_window_s` 2) | survivor | `w_local_survivor` (1.0) |

- Votes count once per backend per request, and local survivor votes once per pass (a new pass needs the robot to leave the cell and return, or move at least `min_viewpoint_change_m` 0.4).
- Repeat answers to the same request do not count twice.

### 10.5 Resolving a cell's scene

- A cell's scene is resolved when its top scene score is at least `scene_min_score` (1.0), strictly above the second, and its votes come from at least `scene_min_requests` (2) different queries. Both backends answering one mosaic count as one query, since they see the same views: a neighbour's scene seen over a low wall or through an opening can fill one query (walk A, cell (1, 1)). A cell with votes but no resolved scene gets a SECOND_VIEW request. A scene that leads but lacks only the query count is provisional: it can be submitted, but a confirmed one replaces it (11.3).
- A resolved scene changes only if a challenger leads it by `overwrite_margin` (1.0).
- `none` is a valid answer (corridor or empty cell); cells resolved to `none` are not used for tasks.
- One scene per cell: a cell never holds two scenes.

### 10.6 Hints

- Persistent `curtain`, `stairs` and `uneven_terrain` detections are published on `/perception/hints` with cells from section 8, at up to `hint_rate_hz` (2) per hint. `header.stamp` is the time of the newest camera frame that saw the feature, never the publish time, so mission_nav's freshness rule for curtains measures how old the observation is.
- Each physical feature keeps a stable `hint_id` across republishes, assigned by the persistence tracking in `core/tracking.py`.
- A feature is hinted once `hint_persist_frames` (4) of its sightings, from any camera, fall within `persist_window_s` (2), each from a persistent track (3 within 2 s, as survivors). Tuned on walks B and A (2026-11-24): 3 gave 15 and 7 hint ids matching no feature, 4 with the terrain threshold below gives 7 and 4, every feature still hinted, first hints at most 1.0 s later (5 gives 5 and 4 but up to 2.6 s later).
- Curtain hints need score >= `curtain_hint_min_score` (0.6); terrain hints need score >= `terrain_hint_min_score` (0.55).

### 10.7 Attention requests

- APPROACH: a `qr_code` detection whose box stays below `min_box_px` after `qr_approach_after` (3) attempts; target = its cell, plus `point` = the QR code's lidar position (when it has one), so mission_nav can face the wall at decoding distance.
- SECOND_VIEW: a cell that holds survivor, object or hazard votes but whose scene is unresolved after the robot has left it; target = that cell.
- SECOND_VIEW for a lost camera's side (added 2026-11-23, `blind_view_requests`): when a cell is queried while a camera in `blind_view_cameras` (`[left, right]`) is lost (the detection-loss watchdog, 6.5), target = that cell, `point` = where that camera's optical axis would leave the cell at the query moment (no point without its TF). None if that view would look out of the cell (the next cell has its own query). A later query of the cell cancels it when one of its views has the point within its HFOV (without a point: when the camera is back); then that side of that cell is not asked for again. Priority `blind_view_priority` (1). With `blind_view_until_scene` (true; added 2026-11-26, owner decision after run2 of 2026-11-25, which spent 22 s on side views of a cell already seen as a clinic) no request is raised for a cell whose scene is known, and a live one is cancelled when its scene becomes known: the resolved scene, the assigned box scene (at least `box_min_frames` votes, before confirmation), or any counted VLM answer naming a scene other than none (`CellMap.scene_known`). Such a request is not raised again for that side of that cell. Whether mission_nav turns towards `point` is for mission_nav (the coverage agreement has no turn on the spot by default); without that, the request only gets the cell passed again.
- Each request has a unique id, an expiry of `request_ttl_s` (45) and a priority (APPROACH above SECOND_VIEW). Cancel a request once satisfied or no longer needed. Never resend an expired request for the same target more than once.

### 10.8 Mission state

| State | Perception behaviour |
|---|---|
| EXPLORING, APPROACHING | Normal |
| ON_STAIRS, ON_TERRAIN | Side cameras at reduced rate; no cell queries; hints continue |
| PUSHING_CURTAIN | No cell queries |
| FINISHING | Final submissions (11.4) |
| PAUSED | Normal (robot stationary) once the run has started; before GO nothing is collected (10.10) |
| MANUAL | Normal once the run has started. Booklet v6.4 (p. 18): a mission reached under manual control scores up to 8 points instead of 10, so it is still reported. While the robot is carried, the operator turns reporting off (10.10) |
| UNKNOWN (or no message yet) | Normal once the run has started (10.10) |

A cell query needs both the state at its frames' time and the state when it would be sent to allow it (2026-11-24: walk B sent a query 0.2 s into ON_STAIRS with frames from just before).

### 10.10 Reporting gate (added 2026-11-26)

The reporter collects evidence only during the run and while the operator allows it (Anton, 2026-11-26: before GO the operators set the robot up in front of the cameras; during a run the robot may be carried by hand to a cell, and the carriers must not become survivors). Logic in `core/reporting_gate.py`.

- **Closed until GO.** It opens on mission control's `/mission/start` (`mission_start_topic`, `std_msgs/Header`, latched, published once at the first `/mission_nav/start`; contract topic, `docs/SPEC.md` 7.1 and the 7.3 mission-start row, agreed 2026-11-26), from the message's stamp. Fallback for a lost start message (`start_on_mission_state`, true): the first mission state only an autonomous run reaches, i.e. not UNKNOWN, PAUSED or MANUAL.
- **Operator switch.** `reporting_service` (`/perception/set_reporting`, `std_srvs/SetBool`; `bringup.sh reporting on|off`, the dashboard's Reporter OFF / ON buttons) turns it off or on at any time. ON before GO opens it (a run driven entirely by hand). An OFF set before GO is cleared by GO (a switch left off by habit would lose the run); an OFF set after GO stays until ON, also across a second `rr go` after a carry.
- **What it gates.** While closed: no located detection (survivors, QR placements, stairs, terrain, curtain, slots and tape hints, scene boxes), QR decode or scene result is counted; no cell query, scene box request, SECOND_VIEW or lost-camera request is sent; a pass in progress is dropped when it closes. Evidence counts only if its stamp is at or after the latest opening, so frames from a carry that arrive after ON are dropped as well. Already published hints keep their republishing; final submissions (11.4: FINISHING, LAUNCH_ALIGN, the operator's finish, the deadline) still run from what was collected.
- **Status.** `reporting_topic` (`/perception/reporting`, `std_msgs/String`, latched): `waiting for GO`, `on` or `off (operator)`; each change also goes to `/perception/alerts`. The dashboard shows it in the status bar.
- **Bag replays** have no GO: `report_before_start` (launch argument; true in `perception_bag.launch.py`, false in `perception.launch.py`) opens the gate from the start.

### 10.9 Scene boxes (added 2026-11-24)

Scenes from boxes placed by lidar, so a scene cell the robot only sees from a neighbour, or never enters, still gets its scene (Anton, 2026-11-24: mission_nav may stop visiting every cell). `scene_source` selects where scenes come from: `boxes` or `cells` (the cell queries, 10.5).

**On the course server since 2026-11-27.** The boxes came from Gemini until the rule update (12.2). Course experiment 2 (`docs/perception/logs/2026-11-26_COURSE_SPARSE/`, walks A and B): front camera only, one box query every 2-8 s, `box_min_frames` 1: walk B 3 of 4 scene cells on every start offset, walk A 1-2, no wrong scene and no false cell; coverage-selected side views (the owner's line-of-sight method) did worse (B 2, A 1). So: `scene_box_cameras` `[front]`, `scene_box_rate_hz` 0.5 with scene_query keeping only the newest request (`box_max_queue` 1), so boxes go as fast as the server answers (about one every 6 s); `box_min_frames` 1, `box_confirm_frames` 2 (the 4 and 15 below were tuned at 1 Hz x 3 cameras); `w_box` stays 0.5 (Anton, 2026-11-27: at one front frame about every 6 s most true items still get 2-4 frames on walks A and B, and a single stray box must not reach the submit threshold; one-frame items still count at `finishing_min_score`); pixel-coordinate prompt (`box_format` `xyxy_px`); no request from a frame with the body tilted more than `scene_box_max_tilt_deg` (5; `tilt_frame` base_footprint to `base_frame` at the frame stamp, the newest transform within `view_tf_tolerance_s` if none yet; none: kept). The values in the bullets below are the 2026-11-24 ones and their reasons.

- **Requests.** At each multiple of 1 / `scene_box_rate_hz` (1.0) s of image time, once frames up to half a period (at most `frame_window_s`) past it are in, the reporter sends each camera in `scene_box_cameras` its best frame within that half period of it (lowest IMU rate, then sharpness, 10.2) as a `SceneBoxRequest`; frames are picked and encoded on a worker thread, not the executor. The fixed grid lets a replay ask about the same frames as the recording (replay answers with the nearest recorded frame within `box_replay_tolerance_s`, 0.3 s: under playback load the pick can move to a neighbouring frame, and about 15% of frames still find no reply): the image header, the camera, the camera_info size, the frame within `scene_box_max_width_px` x `scene_box_max_height_px` (1280 x 720). Not while the pose is untrusted, not in the states that stop cell queries (10.8), not after FINISHING.
- **Prompt.** `scene_query` sends it to `box_backends` (`[course]`) with the box prompt (`core/scene_boxes.py`): a box (`box_2d`, 0-1000) around every item that shows what a room is set up as, every hazard sign and every printed person, each with a label (object, hazard, `printed_person` or `scene_prop`) and the scene type it suggests. `box_workers` (1), `box_max_queue` (1), `box_timeout_s` (35), no retry; through the group gate (12.4) ahead of cell queries. Cell queries keep their own workers.
- **Placement.** The reply's boxes go to `lidar_fusion` as detections of class `vlm:<label>:<scene>` on `/perception/scene_boxes/<camera>`, with the image header, and are placed like detector boxes (section 9). lidar_fusion subscribes to the requests and keeps the scans around each request's frame (`cloud_accumulation_s` before, `cloud_lookahead_s` after) for `scene_box_max_delay_s` (40; course answers up to 30 s), other scans `scene_box_pin_lag_s` (5); its TF cache is as long. A box whose lidar points are mostly far behind its nearest cluster is rejected as seen past a near wall (9.3, survivor rule).
- **Votes.** A valid box with a position counts for the cell it is in (8.1 margin rule), once per scene and once per label per frame. Labels add `w_box` (0.5) per frame to that cell's item scores, a printed person to its survivor score. Boxes farther than `scene_box_max_range_m` are ignored (0: none).
- **Scenes.** Each scene type is in one cell (Anton, 2026-11-24). After every box vote the scenes are assigned over the arena: (votes, cell, scene) in falling vote order, each cell and each scene used once, at least `box_min_frames` (4) votes; a tie for a scene leaves it out, unless one of the tied cells held it before (it keeps it; a replay of walk B lost its kitchen to a tie). A cell beaten on its top scene can take its next one. That assignment is each cell's leading scene; it is confirmed (resolved, 10.5) at `box_confirm_frames` (15) votes. Cell query scenes are not used with `scene_source: boxes`; their item and survivor votes still count.
- **Why these values.** On the saved replies of walks B and A (boxes alone; right / wrong / missing of 4 scene cells; cell queries: 1 / 0 / 3 and 0 / 0 / 4): leading scene per cell 3 / 1 / 0 and 2 / 0 / 2 with 14 and 5 false cells; with the assignment and 4 votes, 4 / 0 / 0 and 2 / 0 / 2 with no false cell. A 2 m range cap or two camera positions (`box_min_views`) changed nothing on B and lost A's market. Over time on B, a neighbour of the true cell led with up to 11 votes before the true cell overtook it (cells (0, 0), (3, 1)); hence 15 to confirm. Walk A's two missing cells have no box at all.
- **Cost.** None on the course server; its limits (12.4) set the rate.

---

## 11. Tasks and submission

### 11.1 Task targets

Each task's target is written into `competition.yaml` before the run (section 14). The robot never reads the task text.

| `task_type` | Target fields | Meaning |
|---|---|---|
| object | `label`, optional `scene_type` | A cell with that object label, and a resolved scene (matching, if given) |
| hazard | `label` (a hazard label or `any`), optional `scene_type` | As object, with a hazard label; with `any`, any hazard label, and the label found is submitted (v6.4: M02's hazard type varies between arenas) |
| survivor | `scene_type`: a scene name or `any`; `qr`: `with` (the survivor beside the QR code, M03) or `without` (any other survivor, M05) | A cell with survivor votes and a resolved scene matching the target, linked to the QR code or not (11.2) |
| qr | none | The decoded QR message |

The task list itself (IDs, types, targets) comes from the YAML, so changes to M01-M05 are YAML edits. A new `task_type` would need code.

### 11.2 Candidates and assignment

- **Object and hazard:** hypothesis = (label, cell, the cell's resolved scene); score = the cell's label score. The best hypothesis with score >= `item_min_score` (1.0) is the candidate.
- **Survivor:** hypothesis = (cell, the cell's resolved scene); score = the cell's survivor score. Booklet v6.4 (pp. 14-15, FAQ 7-8): exactly two survivors, at most one per cell, one with the arena's only QR code beside it (M03, M04) and one without (M05). As built 2026-11-24 (`core/tasks.py`):
  - **The code's cell:** each decode is placed by lidar_fusion (6.2, 6.3) and snapped with the margin rule (8.1); the code's cell is the cell holding most placed decodes of its text.
  - **Link:** a `qr: with` task takes the survivor in the code's cell. Only a scene cell (resolved or leading scene other than `none`) with survivor votes can hold it: walk B (2026-11-24 replay) put leaked survivor votes and most of the code's decodes in the corridor cell (1, 1). If the code's cell is not one, it takes a side neighbour that is, when more than half of the code's placed points in its cell lie within `qr_link_band_m` (0.15, the margin band) of their shared boundary: a code on the nearer half of a wall (FAQ 4) read from the neighbouring cell through the doorway is pushed out of its cell by the margin bias. The linked text is the most decoded text with a link; a submitted linked text is kept until another leads it by `overwrite_margin` decodes.
  - **`qr: without`** takes the best survivor cell other than the linked one, and other than the cell a `with` task holds (`survivor_tasks_distinct_cells`, true). Before any link it takes the best survivor cell; when the link comes and names that cell, it moves (only the latest submission counts).
  - **No link:** a `with` task submits nothing during the run. When finishing (11.4) with no link, it takes the survivor cell with the most code evidence: placed `qr_code` detections (`qr_code_class`), then VLM `qr_visible` votes. With no evidence and at least two survivor cells, it takes the best one other than the strongest, which goes to the `without` task.
  - The reporter logs each change of the code's cell (`qr cell: ...`) and of the link (`qr link: ...`).
  - A submission ruled out by the link (a `with` submission off the linked cell, a `without` one on it) scores 0 and is replaced under 11.3.
- **QR:** message = the linked text (above), exactly as decoded (no trimming or case change; booklet v6.4: "exactly as decoded"). Without a link, nothing is submitted during the run; when finishing, the most decoded text. Texts in `qr_ignore_texts` (`J`, `I`, `27199`: stray codes in the practice arenas, Anton 2026-11-21) are decoded and counted (QR tests use them) but never submitted. The earlier rule (a scene name or at least `qr_message_min_words` 3 words) was dropped on 2026-11-24: v6.4 messages need not name a scene, and a short real message ("Help!") would never have been sent. `qr_text.py` (scene names in QR text) is kept, unused by the tasks.
- **Position:** `pos` = cell centre [x, y] in `arena`, rounded to 2 decimals.

### 11.3 Submit early, overwrite only on a clear lead

Only the latest valid submission per task counts, so a wrong later submission can replace a right earlier one. A wrong valid submission scores the same as none, so an early guess costs nothing if it is replaced before the run ends.

A candidate is **confirmed** when its cell's scene is resolved (10.4, `scene_min_requests` queries agree) and **provisional** when the scene leads but lacks only the query count. QR candidates are always confirmed. With `provisional_submissions` (true), provisional candidates are submitted during the run; it was added on 2026-11-21 because nobody can yet confirm that FINISHING arrives in time or that submissions count after the final cell (`docs/SPEC.md` section 10). With it false, they are used only for final submissions (11.4). Per task:

The **preferred** candidate of a task is its best confirmed one, unless its best provisional one leads that by `overwrite_margin` (1.0). Two queries can both see a neighbour's scene over a low wall (walk A full bag: (1, 1) confirmed as market with survivor score 4, while the survivor votes put it in (0, 1) with 5 from one query), so survivor and item votes can still outweigh the query count.

1. **No submission yet:** submit the preferred candidate as soon as its score reaches `submit_threshold` (1.0).
2. **Submitted, of the other kind:** the preferred candidate replaces it as soon as it reaches `submit_threshold`. The comparison between kinds has no gap (a provisional candidate wins only by the margin, a confirmed one otherwise), so submissions cannot flip back and forth.
3. **Submitted, of the same kind:** submit a different candidate only when its score is at least the submitted one's score + `overwrite_margin` (1.0). On a tie, the submitted one stays.
4. **The submitted hypothesis itself changed** (for example, its cell's scene changed): it scores 0 and is no longer confirmed, so the changed version replaces it under rules 2 and 3. A provisional submission whose cell becomes confirmed with the same answer is kept, now confirmed, and not sent again.
5. **QR:** submit on the first linked decode (11.2); overwrite only if another linked text overtakes it by `overwrite_margin` decodes, or if the link moves to another text.

### 11.4 Final submissions

On `FINISHING`, or `run_deadline_s` (300 s) after the run starts (GO, 10.10; or the operator's first reporting ON before GO), whichever comes first, any task with no submission gets its best candidate submitted if its score is at least `finishing_min_score` (0.5); decisions after that keep this floor. The deadline is a fallback for a FINISHING that never comes or comes too late. The operator can also trigger them at any time with the reporter's `finish_service` (`/perception/finish`, `std_srvs/Trigger`; the dashboard's FINISHED button, `bringup.sh finish`), for a robot brought into the final cell by teleop or one that stopped there without FINISHING (added 2026-11-26). The script then runs mission_nav's `rr finish` (`docs/SPEC.md` 7.3 operator finish: the robot stopped, FINISHING with the lock), whatever perception answered, so the one button ends the run (Anton, 2026-11-26); the reporter's service itself does not change the mission state. 300 s is confirmed (Anton, 2026-11-21): the run clock starts when the robot is switched to autonomous mode in the start cell. Mission control's `/mission/start` marks it; if that message is lost, the first mission state outside UNKNOWN, PAUSED and MANUAL stands in (10.10; MANUAL was a start until 2026-11-26, which started the clock early when the robot was in manual before GO). `run_deadline_s` is a parameter, so bag tests can use a shorter value. A wrong valid submission scores the same as none, so a weakly supported guess is better than nothing at the end, as long as it is supported by at least one sensor observation (rule 13).

**Restarts** (booklet v6.4, p. 15 and pp. 18-19): each restart is a new attempt with zero points and cleared submissions, and the best attempt counts. Perception is relaunched for every attempt (Anton, 2026-11-24), as part of the team's predefined restart procedure (`bringup.sh reset`, below), so every task, the QR tally, the cell map and the scoring client's record of accepted payloads (13.2, "never resent") start empty, and `run_deadline_s` counts from that attempt's start.

**Reset in the start cell** (`bringup.sh reset`, the dashboard's RESET button; added 2026-11-26). The start protocol brings the stacks up outside the arena; the robot is then carried in, placed on the start cell and stood up. The reset then gives a clean slate without touching the drivers: it stops perception's nodes (`perception.launch.py`; the side-camera drivers and their frames stay up), restarts navigation (`rr restart`: new SLAM map, `map -> arena` taken where the robot now stands, new mission state), and starts perception's nodes again with the options and arguments of the last `bringup.sh up` (saved in `~/mn_logs/bringup_last_up.sh`, so a LIVE bring-up stays LIVE on the same arena). Nothing is read back from disk at start-up, so every task, vote, QR and accepted payload starts empty. The robot must stand still on the start cell (rr waits for the arena frame). It is refused once GO has been given in the running navigation stack; `bringup.sh reset --after-run` (terminal only) is the new-attempt form. Like `rr restart`, it stops a running `rr rec`. The dashboard clears its own map, trail, tasks, scenes, QR and survivor logs when the script reports the old stacks gone.

Whether submissions still count after the robot reaches the final cell is an open question (`docs/SPEC.md` section 10). Mission_nav enters `FINISHING` before arrival so this step runs while the run is still live.

### 11.5 Debug display

- `/reports`: one `Report` per task in `competition.yaml`, republished whenever its hypothesis or status changes.
- `/reports/markers`: one marker per task at its cell, coloured by status (accepted green, pending yellow, failing orange, rejected or invalid red, dry run grey).
- `/perception/debug/cell_map`: each queried cell with its resolved scene and item labels; from FINISHING, the leading scene (the one the final submissions use).
- `/perception/alerts`: one line per REJECTED or INVALID status (and per backend circuit-breaker change, detection loss or resumption per camera (6.5), and commit mismatch between NUC and workstation (6.8)), also logged at `ERROR`. A rejection means our payload or vocabulary is wrong, so it needs fixing before the next run.

---

## 12. VLM backends

### 12.1 Course server

From the Session 6 lab handout (`ROS_Lab_Session6.pdf`) and its `client.py` and `prompt.txt` (lab files zip, linked on handout p. 4), and the booklet (verified 2026-11-21; the PDFs are kept outside git, in `bags/refs/`):

- `GET /health` returns `{"status": "ok", "openai_configured": true, "model": "gpt-6.1-terra"}`.
- **Query:** `POST <url>/analyze`, multipart form: fields `group_id` and `prompt` (UTF-8 text), file field `image` (filename and MIME type, e.g. `image/jpeg`). The lab client uses a 5 s connect timeout and a 75 s read timeout.
- **Reply** (HTTP 200): `{"success": true, "group_id", "request_id", "result", "processing_time_s"}`. `result` is the model's answer as a string; with a JSON prompt it is a JSON object encoded as a string, parsed with `json.loads`. Answers can vary between identical requests.
- **Errors:** an HTTP error status with `{"success": false, "group_id", "request_id", "error": {"code", "message"}}`. Images larger than 1024 x 768 (width x height) give HTTP 413, code `image_dimensions_exceeded`. A `Retry-After` header may be present (the lab client prints it); which errors carry it is UNVERIFIED.
- One query at a time per group; about 3-4 s per query in the lab (handout: 2.9-4.1 s client-side). The group ID is the registered one used for scoring (booklet p. 9), e.g. `group01_A7K2`.
- The server needs internet access itself (coordinators).
- The lab's example prompt asks for JSON only, with a competition-context paragraph ("props may be miniature, toy, cardboard or printed; interpret them as the real objects they represent"); our prompt (10.3) reuses that paragraph.

### 12.2 Cloud backend (removed 2026-11-26)

- **Rule update** (Anton, 2026-11-26): no cloud VLM other than the course server may be used for scene detection. The Gemini backend (`gemini-3.1-flash-lite`, chosen in P4 on 2026-11-21; the evaluation is in `HISTORY_PERCEPTION.md`) is removed from `scene_query`, its parameters from `perception.yaml`, and `vlm.cloud` from `competition.yaml`. `scene_query` stops at start-up if `backends` or `box_backends` names anything but `course`. `bringup.sh` no longer loads a key.
- The scene evaluation tools (`tools/vlm_eval.py`, `tools/hazard_eval.py`, `tools/scene_boxes.py`) query the course server only.
- Gemini remains only in the offline detector-labelling tools (`tools/gemini_label.py`, `tools/relabel_terrain.py`, client in `tools/gemini_client.py`), which label training frames on a development machine and never run on the robot. Allowed: offline labelling for development is permitted; only live VLM use for scene detection is not (Anton, 2026-11-26).

### 12.3 Validation

A reply is "no answer" (`success=false`) if: not valid JSON, any field missing, `scene_type` outside the list plus `none`, any label outside its list, or `confidence` outside 0..1. A reply wrapped in one Markdown code fence is unwrapped first and the unwrap is logged (Anton, 2026-11-21). Unknown extra fields, non-boolean flags and non-string evidence are also no answer; repeated labels count once.

### 12.4 Failure handling, per backend

- Timeout `timeout_s` (35, above the server's own 30 s: an abandoned request keeps the group busy), no retry (`retries` 0), then `success=false`. A job pushed out of a full queue, or dropped while the breaker is open, gets a `success=false` result at once, so the reporter never waits for it.
- **Group gate (2026-11-27).** The course server refuses a group's request with HTTP 429 `group_busy` while another is in progress and `group_cooldown` within about 2 s (UNVERIFIED) of the previous start; the group ID counts across machines, so only the robot queries during a run. Every live request in scene_query passes one gate (`core/vlm_backends.GroupGate`): one in progress, starts `request_gap_s` (2.5) apart, scene-box requests before cell queries. A 429 is sent again through the gate, up to `cooldown_retries` (3) times, and is not a breaker failure unless the last one.
- **`backend_mode`** (launch argument `vlm_mode`): `live` for a run; `replay` with `vlm_replay_path` for bag tests; `disabled` (the default of `perception_bag.launch.py`, and set by every launch test), which answers every request with `success=false` and sends nothing, so no test waits on the course server.
- `scene_query` re-encodes a request image larger than 1024 x 768 before sending, so the course server never answers 413.
- **Circuit breaker:** after `fail_limit` (3) consecutive failures the backend is open: new requests are dropped immediately (not queued).
  - Course: probe `GET /health` every `probe_period_s` (5); close on success.
  - Scene-box workers: after `box_cooldown_s` (10), let one request through; close if it succeeds.
- The reporter never waits on a backend. If the course server is down, local evidence keeps filling the map, but without a resolved scene M01, M02, M03 and M05 cannot be submitted.

### 12.5 Course server benchmark (added 2026-11-26)

`tools/course_vlm_bench.py` measures the course server on frames from earlier bags (or a folder of images), one request at a time:

- **cell**: the production cell query (grid mosaic of the cameras at one moment, the cell prompt, validated as 12.3): latency (client, and the server's `processing_time_s`), valid replies, and with `--truth` the scene against the robot's cell.
- **box**: the scene-box query (10.9) on each camera frame, in two coordinate formats (`core/vlm_bench.py`): `box2d` (the production prompt, `box_2d` [ymin, xmin, ymax, xmax] in 0-1000, Gemini's convention) and `xyxy_px` (`box` [x_min, y_min, x_max, y_max] in pixels of the image as sent). Per format: latency, replies that are JSON with an `items` list, replies with at least one in-range box, well-formed and known-label items, the coordinate range the model actually used, and an overlay per reply for judging box placement by eye.
- `--sizes` repeats both at smaller images (latency against image size). `--concurrency K` (off by default; only when the organisers allow it) sends K requests at once to see whether the server queues or refuses them.
- Output: `frames/`, `overlays/`, `replies.jsonl`, `summary.txt`, `summary.json`. The run procedure is in `plans/PLAN_COURSE_VLM_ONLY.md`.

---

## 13. Scoring client

### 13.1 Payload

POST with header `Content-Type: application/json`, body exactly in the booklet format (p. 9): `group_id`, `task_id`, `task_type`, `scene_type`, `label`, `pos`, `message`, with `""` for unused strings and `null` for an unused `pos`. `group_id` comes from `competition.yaml`.

Before sending, the payload is checked against the vocabularies in `competition.yaml`. A payload that fails is not sent; its status is INVALID and an alert is raised.

### 13.2 Delivery

- One request in flight at a time.
- The queue holds only the latest payload per task. A newer payload for a task replaces a queued or retrying older one.
- Payloads are sent in the order they were queued.
- An identical payload that was already accepted is never resent.

### 13.3 Outcomes

| Outcome | Status | Action |
|---|---|---|
| `"status": "accepted"` | ACCEPTED | Done for this payload |
| `"status": "rejected"` | REJECTED | No retry. Alert, keep the payload for inspection. The previous valid submission still counts on the server |
| Timeout, connection error, HTTP 5xx | FAILING | Retry the same payload with backoff 1, 2, 4 s, capped at 5 s, until it succeeds or a newer payload supersedes it. Resending is safe because only the latest submission counts |
| Unparseable response | FAILING | As timeout |

**Practice-mode feedback.** Until the competition, the server also returns true or false for each evaluated field, checked against the booklet's example missions (v6.4 p. 14; p. 12 in v5.1). If present, the client parses it, logs it, and copies it into the task's `Report.detail` for the debug display (e.g. `practice: scene_type=true pos=false`). It never changes the status or any decision, and the client must work unchanged when it is absent, as it will be during the competition. Field names UNVERIFIED; parse defensively.

Response bodies (booklet p. 10, verified 2026-11-21): accepted `{"status": "accepted", "group_id": "group01", "task_id": "M01", "message": "Submission recorded"}`; rejected `{"status": "rejected", "group_id", "task_id", "reason": "Invalid scene_type"}`. The returned `group_id` omits the PIN on purpose. Which HTTP status code comes with a rejection (200 or 4xx) is UNVERIFIED; check it in P5 against the practice server. Until known, a 4xx response with a parseable `rejected` body is REJECTED, and any other 4xx is REJECTED with the HTTP code as the reason.

### 13.4 Other

- **Log:** every request and response, with timestamps and attempt number, appended to a JSON-lines file in `log_dir`. This is the evidence for any scoring dispute.
- **`dry_run`** (default false): build, validate and log payloads but send nothing; status DRY_RUN. Used for bag replay and practice runs.
- **No test submissions during a competition run:** a valid dummy result would replace a real one. Real submissions are fine while the server is in practice mode (assumed until 26 Nov; practice submissions are cleared before the competition).
- **Health probe:** at startup, and every `probe_period_s` (10) while nothing is queued, call `GET /health` on the scoring server (port 8001). This sends no submission. HTTP 200 counts as healthy (response format UNVERIFIED). The result goes to the log and to `/perception/alerts` when it changes. A failing probe never blocks or delays sending: submissions are always attempted.
- **Parameters:** `timeout_s` (3), `backoff_s` ([1, 2, 4]), `backoff_max_s` (5), `dry_run`, `arena`, `log_dir`. The URL comes from `competition.yaml`.
- **Arena endpoint** (organiser notice, 26 Nov): one endpoint per arena, chosen facing the canteen: `task_report_A` (left) and `task_report_B` (right). In competition either is evaluated against the active answers. `competition.yaml` lists both in `scoring.urls` with a default `scoring.arena`; the parameter and launch argument `arena` (`A`, `B`, or empty for the default) picks one, and an arena with no endpoint refuses to start. The start-up log line carries `arena=<X>` for the dashboard's status probe, whose LIVE bring-ups pass the arena selected in the dashboard (`arena:={arena}`). A file with a single `scoring.url` is still accepted (old truth-walk copies) and has no named arenas.
- The node refuses to start with `dry_run` false and the placeholder group ID still in place (P5).
- **Launch argument `dry_run`** (P5): `perception.launch.py` defaults to false (the run); `perception_bag.launch.py` defaults to true, and every launch test sets it, so no replay or test can submit with the registered group ID.
- **Threads** (P5): submissions on one worker thread (one request in flight), the health probe on another, so a hanging probe never delays a submission; the first probe result raises an alert only if it is unhealthy, then each change raises one.
- **Validation** (P5, `core/scoring.py`): object, hazard and survivor results need `scene_type` from `scene_types` and `pos`; object and hazard `label` from its list; survivor and qr `label` is `""`; a qr result needs a non-empty `message`, and may carry a `scene_type` (the booklet example does) and `pos` or `null`; `group_id` must match `group##_XXXX` and `competition.yaml`.
- **Practice check** (P5 S6): `tools/score_check.py --practice` sends the booklet examples and the rejection and `pos` tolerance checks, and saves every raw exchange.

---

## 14. Configuration

| File | Contents |
|---|---|
| `config/competition.yaml` | Group ID, server URLs, vocabularies, scene synonyms, task targets |
| `config/perception.yaml` | All node parameters in sections 6-13 |
| `config/cameras.yaml` | Camera names, topics, frames, FOVs, rates |
| `config/classes.yaml` | Per-model mapping from model class names to our classes |
| `config/prompts.yaml` | VLM prompt template; vocabularies are inserted at startup |
| `lite3_bringup/config/arena.yaml` | Shared: `cell_pitch_m` |

`competition.yaml`, with booklet v6.4 values and its fixed missions (p. 14; vocabularies p. 13):

```yaml
group_id: "group09_80ob"            # registered (Anton, 2026-11-21)
scoring:
  urls:                             # organiser notice, 26 Nov
    A: http://192.168.10.141:8001/task_report_A     # left arena
    B: http://192.168.10.141:8001/task_report_B     # right arena
  arena: A                          # launch argument arena:= overrides
vlm:
  course:
    url: http://192.168.10.141:8000
  # vlm.cloud was removed on 2026-11-26; old copies that still carry it load, and it is ignored

vocab:                              # booklet v6.4, p. 13
  task_types: [object, hazard, survivor, qr]
  scene_types: [clothes_shop, fitness_centre, kitchen, market, workshop,
                clinic, cleaning_room, furniture_shop]
  object_labels: [medical_equipment, hand_tools, food, water, utensils]
  hazard_labels: [high_voltage, radioactive, chemical, biological, flammable]

scene_synonyms: {...}               # scene names in QR text (qr_text.py)

tasks:                              # booklet v6.4, p. 14 (fixed)
  M01: {task_type: object, label: hand_tools}
  M02: {task_type: hazard, label: any}          # varies between arenas
  M03: {task_type: survivor, scene_type: any, qr: with}
  M04: {task_type: qr}
  M05: {task_type: survivor, scene_type: any, qr: without}
```

At startup, `core/competition.py` checks that every target value is in its vocabulary and every task type is supported; the reporter refuses to start otherwise.

---

## 15. Phases and gates

Work is split into phases. Each phase ends with a gate: a list of tests that must all pass before the phase counts as done and the next phase starts. The workflow (sub-plans, reporting, logging results) is in `AGENTS.md`; this section defines the phases and their gate tests.

Test types:

- **AUTO**: runs in a terminal with a pass/fail result (`colcon build`, `colcon test`, `pytest`, `launch_testing`, bag-replay scripts with assertions). The agent runs these itself.
- **HUMAN**: needs a person. From P2 on (decided 2026-11-20), every HUMAN test carries one of three tags, by what it needs:
  - **ROBOT**: the robot powered, or walking. The only kind that costs robot time.
  - **REVIEW**: the owner judges output the agent produced from a bag (overlays, debug images, tables). No robot.
  - **NET**: a machine on RI_network (the course VLM, the scoring server, the workstation). No robot. The dev machine cannot reach RI_network, so the owner runs these.

  All three follow `AGENTS.md` 4.3 for HUMAN tests: the agent writes the procedure, then the owner runs or judges it and reports back. P0 and P1 used the plain HUMAN tag and are kept as recorded.

**Bag-first testing (decided 2026-11-20).** Robot time is short, so from P2 to P6 perception is tested against a set of recorded bags (Bags, below), and ROBOT tests are kept to the recording sessions, a few one-off checks, and P7 and P9. Where a ground truth can be written down, a bag test is AUTO and checks against `truth.yaml`. A visual judgement is REVIEW. What bags cannot test (the closed loop with mission_nav, CPU with both sections running, the competition layout) is tested in P7 and P9.

Rules:

- Gate tests may be added to, but not removed, weakened or skipped without the owner's approval, recorded in `docs/perception/HISTORY_PERCEPTION.md`.
- Numeric pass criteria marked "(target)" are starting values; the owner may revise them after measurement.
- Bag-replay AUTO tests take the bag path as an argument and skip with a clear message if the bag is missing; a skipped test does not pass a gate.
- **Tune on layout A, gate on layout B.** Thresholds, weights and prompts are tuned, and the detector is trained, on `walk_cells_A` and other sessions only. Gate tests with a pass criterion on accuracy run on `walk_cells_B`, which is never used for tuning or training. If B has to be used for tuning (for example after a failed gate), that is logged, and a new held-out bag is needed before the gate counts.
- Test fixtures small enough for git (a few PNGs, short JSON replies) live in `test/fixtures/`. Bags do not.
- No test ever sends a non-dry-run submission to the real scoring server unless the owner runs it as a HUMAN test.

### Bags (store outside git)

Every bag records the camera images and their `camera_info` as well as what it is made for, so its frames can be reused later (Anton, 2026-11-19): `/camera/color/image_raw/compressed`, `/camera/color/camera_info`, `/cam_left/image_raw/compressed`, `/cam_left/camera_info`, `/cam_right/image_raw/compressed`, `/cam_right/camera_info`. The debug images (`/perception/debug/*`) do not replace them: they are downscaled and carry the detector's boxes. Over Wi-Fi the camera images may drop frames; record on the NUC when a bag must be complete. Whether `image_transport` can compress the side cameras' `yuv422_yuy2` output is UNVERIFIED: the compressed side images in `walk_cells_provisional_20261117` came from `rgb8`. Before each recording, check that `/cam_left/image_raw/compressed` and `/cam_right/image_raw/compressed` publish (`tools/topic_rate.py`). If they do not, record the raw side topics on the NUC instead.

| Bag | Contents |
|---|---|
| `p2_calib_<side>_<date>`, `p2_floor_<date>`, `p2_overlay_<date>` (session A) | Checkerboard per side camera, standing floor, still overlay poses: PLAN_P2 task 5 |
| `walk_cells_A_<date>` (session B) | The comprehensive walk, layout A, with its `truth.yaml` (segments below). For tuning and P8 training |
| `walk_cells_B_<date>` (session B) | The same walk with the props rearranged into layout B, with its `truth.yaml`. Held out: gates only |

**Recording sessions.** Two sessions replace the separate `walk_cells`, `people_outside` and `stairs_terrain_curtain` bags:

- **Session A** (lab, about 30 min, robot standing or sitting, no arena): the task 5 bags of `PLAN_P2_PERCEPTION.md`. The zxing-cpp install (P3 H2) is done earlier, on the robot, the workstation and the dev machine.
- **Session B** (practice arena, or the lab with marked cells, about 1.5 h): `walk_cells_A`, rearrange the props, then `walk_cells_B`. Walked by the owner with the remote in `lite3_manual`, with `lite3_launcher` running so that `/tf` is published, and `tools/arena_frame.py` for `map -> arena`. Recorded on the NUC.

**Segments of each `walk_cells` walk**, in order, with times in `truth.yaml`:

1. **Start:** 20 s standing still on the start pose (arena frame, floor height).
2. **Overlay stops:** 3 stops of 10 s with walls and props with clear edges at 1-3 m on the front and both sides (P2 H1).
3. **Survivor stops:** at least 4 cells with prints on their walls, 5 s still near each centre with the prints in view; at least 6 prints in all, some low on the walls (0.55 m tall from 2026-11-24) (P2 H2).
4. **People outside:** 2 poses of 60 s each, with one or two real people behind a low wall at 1-8 m and prints at 0.5, 1, 2 and 3 m (P2 H3).
5. **QR stops:** 10 cm and 15 cm codes on side walls of two cells, each seen by each side camera from the cell centre (5 s still), then from about 0.4 m off centre. Code texts are written in the style expected for the competition and name a scene (P3).
6. **Scene cells:** at least 5 cells set up as scenes with objects and hazard signs, all five scene types across A and B together, passed through near each centre; one cell with its centre blocked by props, passed at its closest approach (P4, P6).
7. **Features:** approach and cross the stairs and a terrain cell, and approach a curtain from both sides (hints; P6 and P8). Times of each crossing are noted so `/mission/state` can be injected on replay.
8. **The rest:** normal walking between cells, passing near each centre (G3 data).

**Topics:** the camera topics above, `/livox/points`, `/tf`, `/tf_static`, `/imu/data`, `/map`, `/fastlio/odometry`, `/leg_odom`, plus `/perception/detections/<camera>`, `/perception/located` and `/perception/debug/rejected` when perception runs during the walk, plus mission_nav's topics if Luke asks for them, so the same bags serve P7.

**`truth.yaml`**, one per `walk_cells` bag, written by the owner during setup and checked against photos of each cell. `core/truth.py` loads and validates it against `competition.yaml`:

```yaml
bag: walk_cells_B_20261123
layout: B
start_pose_note: "start cell taped, +x towards the stairs"
cells:                         # every cell used, by index (docs/SPEC.md 6.2)
  - cell: [1, 0]
    scene: kitchen             # or none
    objects: [food, utensils]
    hazards: []
    survivors: 1               # prints on this cell's walls
    qr: "Second survivor in the clinic"   # text, or null
    centre_blocked: false
prints:                        # every printed survivor, for H2 and H3
  - id: p1
    cell: [1, 0]
    wall: "+y"
    height_m: 0.35
people_stops:                  # H3 poses; prints in view with their true distances
  - t: [182.0, 242.0]          # bag seconds from the start of the recording
    people_cameras: [front]
    prints: [{id: p7, camera: front, distance_m: 0.5}, {id: p8, camera: left, distance_m: 2.0}]
segments:                      # bag seconds from the start of the recording
  start: [0.0, 20.0]
  overlay: [[25.0, 35.0], [41.0, 51.0], [60.0, 70.0]]
  survivor_stops: [{t: [80.0, 85.0], cell: [1, 0]}]
  qr_stops: [{t: [130.0, 135.0], cell: [1, 1], camera: left, size_cm: 10, offset_m: 0.0}]
  features: [{t: [300.0, 330.0], kind: stairs, cell: [2, 1], mission_state: ON_STAIRS}]
tasks:                         # expected result per task in competition.yaml, for this layout
  M01: {cell: [1, 0], scene: kitchen, label: medical_kit}
```

Session B is recorded with the mounts, intrinsics and base height from session A already processed. Perception runs only for a check before each walk, so the bags hold raw sensors, and every gate below runs perception on them. Later code is therefore tested on the same data. Side images are recorded at 10 Hz through `tools/bag_throttle.py` on `/bag/cam_<side>/image_raw/compressed`, and remapped back on replay, because full-rate side images do not fit on the NUC disk. Procedures: `PLAN_P2_PERCEPTION.md`, "Session A" and "Session B".
| `lite3_20261111_113754` (exists) | 101 s, **hand-carried** (robot not walking, `/tf` empty, odometry frozen). Front colour (compressed) and depth, Livox, IMUs, joint states, `/tf_static`; no side cameras, no cells or ground truth. Two printed survivors, one QR code, market stall, terrain blocks, stairs, people in the background. Good for P1 front-camera trials, P2 overlay and clustering in `base_link`, P3 fixtures and frame-selection trials; not for anything in `arena`. The QR code is a team-made placeholder from before booklet v5.1; its text says nothing about competition QR codes |
| `walk_cells_provisional_20261117` (exists) | 158.5 s, recorded on the workstation over RI_network: front and both side cameras (compressed), Livox, `/imu/data` (105 Hz, robot clock), `/tf_static`; `/tf` empty (`lite3_manual`, no Nav2). Cameras not in final mounts; the left image is upside down. The robot falls over at 41.2 s and is carried to another cell, set down at 86.6 s. Segments: `docs/perception/logs/2026-11-17_P1_G3/bag_segments.yaml`. Good for P1 G3 (passed), side-camera detection trials (rotate the left image), P3 fixtures; not for anything in `arena` |
| `depth_rgb_snapshots/` (exists) | 25 colour JPEGs, 640 x 480, no depth or timestamps. Image fixtures only (P1, P3, P4 prompt trials, P8) |

### P0. Skeleton

Both packages, all six nodes as stubs, launch files, config files, `competition.yaml` loading and validation.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `colcon build --packages-up-to lite3_perception` | Exit code 0, no warnings from our packages |
| AUTO | `colcon test --packages-select lite3_perception lite3_perception_interfaces` | All tests pass (lint included) |
| AUTO | `launch_testing`: start `perception.launch.py` | All six nodes alive after 10 s |
| AUTO | `ros2 interface show` for each internal type | Fields match section 4 |
| AUTO | `pytest` for `competition.py` | Valid file loads; an unknown label, scene or task type is rejected |
| HUMAN | Stub reporter publishes a fake `Report` and marker | Visible in RViz on the laptop over RI_network |

### P1. Detector

Side-camera bringup first (`v4l2_camera` launch and parameters, section 5), then the detector node with the pretrained YOLO11n OpenVINO export; class mapping; optional debug image topic.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for class mapping and pre/post-processing in `core/` | All pass |
| AUTO | Export script produces an OpenVINO model at `imgsz` 416 | Model loads and runs on a fixture image |
| AUTO | Bag replay of `walk_cells`, script measures output rates | Each camera publishes at >= 90% of its configured rate |
| HUMAN | `side_cameras.launch.py` on the robot, both cameras | `/cam_left/image_raw` and `/cam_right/image_raw` publish in the chosen mode; frame IDs are the optical frames; each camera on the correct side; record the rate (measured with a script, not `ros2 topic hz`) and CPU with both running |
| HUMAN | On the NUC with SLAM and Nav2 running | Front >= 8 Hz, sides >= 2 Hz, perception RAM < 1.5 GB (target); record CPU and RAM |
| HUMAN | Debug images in `rqt_image_view` with printed survivors | Owner judges detections usable; record misses |

### P2. Calibration, lidar fusion and cells

Intrinsics, extrinsics in the URDF, lidar_fusion, height check, `cells.py` (bias, snapping, curtain boundaries), terrain floor ray.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for projection, height check and floor ray on synthetic geometry with known answers | All pass |
| AUTO | `pytest` for `cells.py`: snapping, margin bias on both axes and both sides, curtain near/far pairs, corner ambiguity | All pass |
| AUTO | Bag replay of `walk_cells_B` (`test_bag_located.py`) | >= 80% of persistent detections get a position (target) |
| REVIEW | Overlays of projected lidar points on each camera at the overlay stops of `walk_cells_B` (`tools/overlay.py`; was HUMAN, re-tagged 2026-11-20) | Owner judges that points line up with edges of props and walls |
| AUTO | Survivor cells: replay of `walk_cells_B`, persistent survivor tracks at the survivor stops against `truth.yaml` (`test_bag_cells.py`; was HUMAN, 2026-11-20) | Every print in the survivor stops has a valid persistent track assigned to its true cell (target); at least 6 prints over at least 4 cells |
| AUTO | People outside: replay of `walk_cells_B` at the people stops against `truth.yaml` (`test_bag_people.py`; was HUMAN, 2026-11-20) | Every valid survivor track matches a print in view (same camera, range within 0.3 m of its true distance), so no real person is accepted; every print at 0.5-3 m has a valid track. A valid track is one with at least one valid, positioned detection, i.e. one that casts a survivor vote, in H2 as here (Anton, 2026-11-24; was "most detections valid") |

### P3. QR

qr_reader node (full-frame scan as the main path, crop path, stamp-matched image buffer, 6.3); QR message parsing for scene names. The crop path is tested with scripted detections, since the COCO model has no `qr_code` class.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | qr_reader on fixture images (crops and frames from the QR stops of `walk_cells_A`, plus generated codes) | All fixture codes decode to the expected text |
| AUTO | `pytest` for `qr_text.py` | Scene names and synonyms found; text with no scene returns none |
| AUTO | QR stops: replay of `walk_cells_B` through detector and qr_reader against `truth.yaml` (`test_bag_qr.py`; was HUMAN "10 cm and 15 cm codes on a side wall", 2026-11-20) | Every 10 cm code decodes to its true text on each side camera from the centre stops, by the full-frame scan alone (15 cm codes dropped from the gate, Anton 2026-11-24); off-centre results recorded; no decode gives a text that is not in `truth.yaml`. The bag's side images are JPEG while live ones are raw, so this is the harder case |
| AUTO (added) | `launch_testing` for qr_reader on frames with codes, scripted detections and scripted `/mission/state` | Scan rates per camera within 10% of `scan_rate_hz`; no scans during ON_STAIRS or ON_TERRAIN while crops still decode; a code too small for the whole frame decodes through a crop with upscaling; with detections delayed 0.5 s, crops still decode (frames matched by stamp); a detection older than `image_buffer_s` is dropped and counted |
| AUTO (added) | Scan cost on the dev machine, from the stats log of the bag replay | ms per frame recorded per camera; flagged if the scan would take more than 25% of one core at the default rates |
| ROBOT | zxing-cpp installed on the robot (procedure "Early: zxing-cpp" in `PLAN_P2_PERCEPTION.md`; no motion) | `pip show` reports 3.1.1 and `import zxingcpp` works on the robot |

### P4. Scene query

scene_query node, both backends, prompts, validation, circuit breakers, mosaic layout.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for validation with good and malformed replies (fixtures) | All pass |
| AUTO | Node against a mock course server (pytest fixtures; two mock servers until 2026-11-26) | The course backend publishes its result; any backend but `course` stops the node; timeout then one retry then failure; circuit breaker opens after 3 failures and closes on recovery; images within 1024 x 768; one request in flight. ("A slow backend does not delay the other", the cloud cooldown and the missing-key checks were removed with the cloud backend, approved by Anton 2026-11-26) |
| NET | Both real backends from a machine on RI_network, with `tools/vlm_eval.py` on per-cell mosaics built from the scene cells of `walk_cells_A` and `walk_cells_B` (was HUMAN "photos of our props", re-tagged 2026-11-20) | Valid JSON from both on >= 95% of queries; latency (median, p95) recorded over at least 10 queries each; scene, object and hazard accuracy per backend recorded on `walk_cells_B`; the cloud provider, prompt and mosaic layout chosen on `walk_cells_A` and logged; every reply saved as a fixture (the VLM cache for P6) |

### P5. Scoring client

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for payload building, `""` and `null` handling, pre-send validation | Payloads match the booklet examples exactly (v6.4 p. 14 since 2026-11-24, approved by Anton; was v5.1 p. 12) |
| AUTO | Node against a mock scoring server | Accepted, rejected, timeout, 5xx and unparseable cases give the statuses in 13.3; a newer payload supersedes a retrying one; an accepted payload is never resent; one request in flight; every exchange logged |
| AUTO | `dry_run` | Nothing sent; DRY_RUN status; log written |
| AUTO | Start-up check (13.4) | Node exits with an error when `dry_run` is false and the group ID is the placeholder; starts with `dry_run` true, or with a non-placeholder ID |
| AUTO | Health probe against the mock server | Healthy and unhealthy transitions raise one alert each; a failing probe does not delay a queued submission |
| NET | Against the real scoring server in practice mode, from the laptop, with the registered group ID. **Must run before 26 Nov**, when practice mode ends; run it as early as possible, since it fixes the response parser | `GET :8001/health` returns 200 and its body is recorded; the booklet example payloads (p. 12) are accepted and all fields come back true; a deliberately invalid `scene_type` is rejected; `pos` off by 0.4 m on one axis comes back true and off by 0.6 m false; record the exact response format, including the true/false fields and how a rejection is signalled |

### P6. Reporter

Cell triggers, frames and mosaics, open-view check, votes, scene resolution, tasks, overwrite rule, final submissions, hints, requests, debug display, detection-loss alert.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for `cell_map.py` and `tasks.py` | Votes, scene resolution and overwrite margin; survivor assignment for M03 then M05 with distinct cells; final submissions; ties keep the submitted hypothesis. Booklet v6.4 (changed 2026-11-24, approved by Anton; replaces "`from_qr` and both fallbacks"): M03 is the survivor in the QR cell; a code placed one cell outside its survivor's cell, within the band of their shared boundary, still links, and one outside the band does not; before a link M03 submits nothing and M05 takes the best survivor; a link arriving later moves M05 off the linked cell; at FINISHING with no link both survivors are submitted to different tasks (code evidence first); hazard `any` submits the label found; stray texts are never submitted; the M04 text is submitted byte for byte |
| AUTO (added 2026-11-24) | `test_competition.py` (v6.4 schema) | The v6.4 `competition.yaml` loads; `label: any` is accepted for hazard tasks and rejected for object tasks; `qr` is required on survivor tasks and allowed only there; `from_qr` and `fallback` are rejected |
| AUTO (added 2026-11-24) | `test_fusion.py`, `test_qr_reader_node.py` (QR placement) | A decode is published as a `qr:<text>` detection with its image header and box; it is placed with the `qr` rules, including the blind-zone fallback low on a wall, and is never height-checked |
| AUTO | `pytest` for the cell-query trigger (10.1) on synthetic pose tracks | A pass through the centre queries at the 0.25 m point; a pass that never comes within 0.25 m (blocked centre) queries once at its closest approach, with frames from that moment; one query per pass; no query outside the inner region; `max_queries_per_cell` respected; (added 2026-11-24) a cell passed alongside and never entered is queried once at its closest approach (neighbour pass), a cell walked into or just left gets no neighbour query |
| AUTO | `launch_testing` with scripted inputs, mock backends and `dry_run` scoring | Expected `TaskSubmission` sequence; no queries in ON_STAIRS; FINISHING submits remaining tasks; `run_deadline_s` submits them without FINISHING; a one-query scene is submitted provisionally and a confirmed candidate replaces it (added 2026-11-21); requests issued and cancelled; scripted hints published with stable `hint_id`; detection-loss alert raised after `detections_timeout_s` and cleared on resumption; a lost side camera gives a SECOND_VIEW with its wall point, cancelled by a later view that has the point in its HFOV, kept by one that does not, none while it sends (added 2026-11-23) |
| AUTO (added 2026-11-23) | Side-camera supervisor: `test_camera_supervision.py`, `test_side_camera_supervisor_node.py` (fake driver, devices in `/dev/shm`), `test_side_cameras_launch.py` | A silent driver is restarted and publishes again, the other side untouched; a driver that ignores SIGINT is killed; one that exits is restarted with backoff; a device that does not open starts no driver until it opens; no driver outlives the supervisor; the launch file runs the supervisor by default and the drivers directly with `supervise:=false` |
| AUTO (added 2026-11-23) | Fallback rates: `test_camera_health.py`, `test_detector_node.py`, `test_qr_reader_node.py` | With the left camera silent the front detector rate goes from 10 to the fallback rate (20 Hz in the test) and the front scan from 1 to 4 Hz, and both return when left frames resume |
| HUMAN (added 2026-11-23) | Side-camera loss on the robot, standing, no motion command: unplug one side camera for 10 s and plug it back in, then repeat for the other | Within `stale_s` + 1 s: the supervisor alert, the detector and qr_reader fallback logs, the detection-loss alert; the run's other nodes keep running. Recorded: whether the driver publishes again after replugging without a container restart, and `ls -l /dev/camera*` before and after |
| AUTO | QoS check on contract topics | Matches `docs/SPEC.md` section 7.1 |
| AUTO | Mission replay: all perception nodes on `walk_cells_B`, the `replay` VLM backend serving the P4 cache, `/mission/state` injected from the `truth.yaml` feature segments, FINISHING injected at the end, `dry_run` scoring (`test_bag_mission.py`; was HUMAN, re-tagged 2026-11-20) | Every resolved cell's scene matches `truth.yaml` (leading scenes too, from FINISHING); >= 80% of scene cells resolved (target; from FINISHING a cell's leading scene counts, as the final submissions use it, added by Anton 2026-11-25); the blocked-centre cell queried once at its closest approach; no query during injected ON_STAIRS or ON_TERRAIN; every task's last submission matches `truth.yaml` tasks; no wrong confirmed submission at any time (a wrong provisional submission passes only if a later one replaces it; was "zero wrong submissions at any time", changed by Anton 2026-11-21 with 11.3); time to first submission recorded |
| NET | The same replay with both live backends instead of the cache, display on the laptop | Owner reviews the display; any wrong submission recorded and explained |

### P7. Integration with mission_nav

Shared phase; gate agreed with the mission_nav owner. Also the compute fallback (6.7, 6.8): built as a task in whichever of the P3-P6 plans has room, its AUTO tests can run as soon as it exists, and they are gated here.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | Perception plus mission_nav launched together on bags | Both sections start; contract topics connected (`ros2 topic info -v`) |
| AUTO (added) | `pytest` for box scaling from relay frames (6.1) | Boxes on a downscaled frame map to `camera_info` pixels within 1 px |
| AUTO (added) | Compute fallback on one machine: `perception.launch.py compute:=workstation` and `perception_workstation.launch.py` together on `walk_cells_B`, on an isolated domain | No detector in the NUC launch; detections at >= 90% of the configured rates; located share within 5 points of `compute:=onboard` on the same bag; a commit mismatch raises an alert; stopping the workstation launch raises the detection-loss alert within `detections_timeout_s` + 1 s |
| ROBOT | Lab run on the real robot over marked cells; may be combined with the first P9 run | `arena` frame correct at the start cell; hints and requests received and acted on; all tasks submitted (`dry_run`) during the run; NUC CPU and RAM recorded with both sections running, including qr_reader's full-frame scan |
| ROBOT (added) | Compute fallback live: robot on RI_network, detector on the workstation, robot standing or walked by the owner | Detection latency p95 < 0.5 s (target), median and p95 recorded; relay bandwidth and NUC CPU recorded; detection-loss alert fires when the workstation launch is stopped. Run even if the NUC copes, so the fallback is known to work |

### P8. Fine-tuned detector

Dataset, labelling, training (workstation), export. Can run in parallel from P1 onwards. Training data comes from `walk_cells_A` and other sessions; frames from `walk_cells_B` are labelled for evaluation only, never trained on.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | Evaluation script on the held-out set (labelled frames of `walk_cells_B`) | mAP per class reported; `survivor` >= pretrained baseline |
| AUTO | P1 AUTO gate with the new model | All pass |
| AUTO (added) | Hints: replay of `walk_cells_B` feature segments against `truth.yaml` (`test_bag_hints.py`) | One hint per feature with the right kind and cell (curtain: the right near/far pair from each side), and a stable `hint_id` per feature |
| AUTO (added) | INT8 export of the deployed model on the held-out set | `survivor` and `qr_code` recall within 5 points of FP32 (target), so INT8 is a usable onboard fallback (6.8) |
| AUTO | Replaces P1 H2 with the new model, if its architecture and `imgsz` are unchanged: inference time per frame on the dev machine (2026-11-20) | Within 10% of the P1 model; otherwise ROBOT: detector-only replay on the NUC, robot sitting, front >= 8 Hz and sides >= 2 Hz |
| REVIEW | Replaces P1 H3 with the new model: debug images from `walk_cells_B` (2026-11-20) | Owner judges detections usable; misses recorded. P1 H1 (side-camera driver) does not depend on the model and is not repeated |

### P9. Arena tuning (23-26 Nov)

| Type | Gate test | Pass when |
|---|---|---|
| ROBOT | Mock missions in the practice arena, at least three runs with `dry_run` scoring (practice-mode feedback is checked against the booklet's example answers, not our mock layout, so it cannot grade these runs) | All five tasks correct in the last two runs; zero wrong submissions in the last two runs; bags recorded |
| REVIEW | Thresholds, weights and prompts updated | Final values committed and logged in `HISTORY_PERCEPTION.md` |
| ROBOT | `competition.yaml` filled with the final tasks and the registered group ID, `dry_run` false | Reporter starts; validation passes |

Timing (revised 2026-11-20): session A as soon as the robot is available; P5's NET test as early as possible and before 26 Nov; session B by 23 Nov; P2-P6 gates on the bags from then; P7 and P9 in the practice arena, 24-26 Nov; P8 in parallel, with training starting as soon as `walk_cells_A` exists.

---

## 16. Hardware and network checks outstanding

- Camera mount heights for the height check. (`arena` z = 0 is the floor via mission_nav's gravity-aligned `base_footprint`, `docs/SPEC.md` 6.1, so no `base_link_height_m` is needed.)
- Livox field of view and the low close-range blind zone. (Frame `livox_frame`, `/livox/points` fields x y z t intensity tag line at about 10 Hz: verified, bag 2026-11-11.)
- Whether the 0.55 m walls appear reliably in the occupancy grid (open-view check).
- Whether curtains return enough lidar points.
- Orbbec aligned-depth option: depth is not registered to colour by default (bag 2026-11-11); choose driver alignment or TF registration. Colour HFOV at 640 x 480 is 69.6 deg (verified).
- Side cameras: mounting poses; exposure and gain under site lighting; intrinsic calibration; whether `image_transport` compresses `yuv422_yuy2` output. (Models, driver, device paths, port-to-side mapping, both cameras under `v4l2_camera`, encoding and rates with both running, MJPG unsupported: verified 2026-11-17.)
- `/tf` comes from the navigation package, not the robot mode (verified P1 H2, 2026-11-18 and 19):
  - with `lite3_launcher` running and the robot in `lite3_manual`, `/tf` carries `map -> odom` (slam_toolbox) and `odom -> base_link` (`odom_relay`, from Fast-LIO), at about 60 Hz;
  - other `/tf` publishers are `laser_mapping` (Fast-LIO) and `lite3_domain_bridge_9`; the latter suggests the robot's topics are bridged into domain 9 (UNVERIFIED);
  - both bags so far were recorded without a navigation package and have no `/tf` messages;
  - whether `/leg_odom` moves while walking is still UNVERIFIED.
- Fast-LIO, in `lite3_launcher`: node `laser_mapping`, odometry on `/fastlio/odometry`, body-frame cloud `/cloud_registered_body` (flattened to `/scan`) (verified P1 H2). Mission_nav does not plan to use it. (`/imu/data`: `sensor_msgs/Imu` at about 26 Hz in `base_link`, verified bag 2026-11-11.)
- Whether the robot's camera-lidar mount values in `/tf_static` are measured or driver defaults.
- RAM and CPU of the detector on the NUC (OpenVINO runtime, FP32 and INT8; P1 H2). (Ultralytics requires PyTorch: verified 2026-11-17; not used on the robot.)
- Whether the VM can use the integrated GPU (would allow OpenVINO `GPU` device).
- Cloud VLM latency and rate limits from RI_network.
- Compute fallback (6.8): the workstation's CPU and the detector rates on it; relay bandwidth and detection latency over RI_network's Wi-Fi; JPEG size of relay frames.
- CPU of qr_reader's full-frame scan on the NUC (6.3), and whether `return_errors` reports codes too small to decode.

---

## 17. Rejected or deferred designs

Do not reintroduce these without a reason recorded in `docs/perception/HISTORY_PERCEPTION.md`.

| Design | Status | Reason |
|---|---|---|
| VLM queries triggered by detections (toy furniture) | Replaced | One scene per cell makes the cell the natural query unit; detection triggers need detector classes for every object |
| `toy_furniture` detector class | Removed | Scenes come from the VLMs |
| Scene from detected object classes via a mapping table | Rejected | Needs about 20 box-labelled classes from practice-arena data; the second cloud VLM is faster to build |
| Separate local scene classifier | Rejected | A second model to train and maintain; same data problem |
| CLIP zero-shot scene classification | Deferred | Plan B if both VLMs prove unusable; heavier on CPU, accuracy on toy props unknown |
| VLM interpretation of task text at runtime | Rejected | Targets are written into `competition.yaml` before the run, which the coordinators allow |
| QR-survivor linking, pending QR codes, covering views | Removed | M04 scores only the message; survivors are assigned by the scene of their cell |
| Frame store and re-querying for late clues | Removed | A QR clue is a lookup in the cell map |
| Rooms as a separate report kind | Removed | Rooms are no longer scored separately; scene is a field of each task |
| CLIP room vote, per-room Bayes filter, hand-drawn room polygons | Removed | Replaced by VLMs and the cell grid; no pre-mapping |
| Open-vocabulary detector (YOLO-World, YOLOE) on the robot | Rejected | Slower on CPU; fine-tuning covers our classes |
| Removing curtain points from the costmap | Rejected | A false detection would erase a real wall |
| Depth-consistency test for survivors | Deferred | Height check plus VLM survivor flag first |
| Pausing to capture frames | Rejected | Global-shutter and front camera give usable frames while walking |
| Using `ultralytics_ros` directly for fusion | Rejected | Needs heavy modification for three cameras and the height check |
| Moving lidar_fusion, qr_reader or the reporter to the workstation | Rejected | They need the lidar cloud, full-resolution frames or frame buffers over Wi-Fi; the detector alone is most of the CPU (6.8) |
| Local standby detector with automatic failover from the workstation | Deferred | About half a day of work; build it only if P7 shows the link drops. Until then the detection-loss alert (6.5) and a manual relaunch with `compute:=onboard` |
| Separate HUMAN tests on the robot for each phase | Replaced (2026-11-20) | Robot time is short; bag-first testing with `truth.yaml` (section 15) |
