# Plan P1: Side cameras and detector

Branch: `perception/p1-detector`, from `origin/main` `d70c814` (P0 merged, `ROS_DOMAIN_ID` 9).

## Goal and scope

From `SPEC_PERCEPTION.md` section 15, P1:

> Side-camera bringup first (`v4l2_camera` launch and parameters, section 5), then the detector node with the pretrained YOLO11n OpenVINO export; class mapping; optional debug image topic.

Detector behaviour is set by spec 6.1, the model and runtime by section 7, and the camera facts by section 5.

In scope:

- `side_cameras.launch.py` and `side_cameras.yaml`.
- The `v4l2_camera` exec dependency.
- Calibration file paths. The files themselves are created in P2.
- Export of COCO YOLO11n to OpenVINO at `imgsz` 416.
- ROS-free pre- and post-processing, class mapping and rate gating in `core/`.
- The detector node.
- The debug image.
- Rate and resource measurement tools.
- A bag-replay rate test.

Out of scope:

- Lidar fusion, positions, cells and calibration (P2).
- QR decoding (P3).
- Fine-tuned weights (P8). The node and the class map already accept them unchanged.
- Camera mounts in the URDF (P2; a shared file).

## Tasks

The first two tasks unblock the side-camera HUMAN test (H1), so Anton can run it on the robot while the detector is built.

1. **Side-camera bringup.**
   - `package.xml`: add `<exec_depend>v4l2_camera</exec_depend>`.
   - `config/side_cameras.yaml` holds one parameter block per side, starting from the values verified on 2026-11-17:
     - `video_device`: `/dev/camera1` for left, `/dev/camera2` for right. This is provisional; H1 confirms the sides, and swapping them is a YAML edit.
     - `pixel_format: YUYV`, `image_size: [1280, 720]`.
     - `output_encoding: rgb8`. The choice against `yuv422_yuy2` is made after the H1 CPU measurement. **H1 result: `yuv422_yuy2`** (22% CPU for both drivers, against 115% for `rgb8`).
     - `camera_frame_id`: `cam_<side>_optical_frame`.
     - `camera_info_url`: `package://lite3_perception/config/calibration/cam_<side>.yaml`.
     - Exposure: `auto_exposure: 1`, `exposure_time_absolute: 100`, `gain: 32`, `exposure_dynamic_framerate: 0`.
   - `launch/side_cameras.launch.py` starts two `v4l2_camera_node`s in namespaces `/cam_left` and `/cam_right`. Launch arguments override the device per side, so the sides can be swapped during H1 without an edit.
   - `config/calibration/` is created empty (with `.gitkeep`). `setup.py` installs `config/calibration/*.yaml` and `launch/*.launch.py` (already globbed).
   - No placeholder calibration is committed: it would look real to P2. Until then, the driver's behaviour with a missing calibration file is UNVERIFIED (expected: a warning and an uncalibrated `camera_info`).
   - Test `test/test_side_cameras_launch.py` (AUTO, no hardware) checks the launch description:
     - two nodes, with the right namespaces and devices;
     - the frame IDs are the optical frames from `cameras.yaml`;
     - each side has its own `camera_info_url`, and the two URLs differ.
2. **Measurement tools.**
   - `core/rate_stats.py` (ROS-free) computes from a list of header stamps and receive times: mean rate, median interval, max gap, count.
   - `tools/topic_rate.py <topic> [--duration s]`: subscribes with sensor-data QoS and prints those stats from header stamps and from receive times. It replaces `ros2 topic hz`, which under-reads large images.
   - `tools/proc_monitor.py <name>...`: samples CPU % and RSS of matching processes from `/proc` every second and prints mean and peak. Used for "perception RAM" and CPU.
   - pytest for `rate_stats.py`.
3. **Model export** (dev machine, in a separate venv; see Q1 and Q5).
   - `tools/requirements-export.txt` pins `ultralytics` (and CPU `torch`) for the venv only.
   - `tools/export_detector.py --weights yolo11n.pt --imgsz 416 [--int8]` runs the Ultralytics OpenVINO export and writes `models/yolo11n_coco_416_openvino/` (`.xml`, `.bin`, `metadata.yaml` with class names and `imgsz`). It then prints the sha256 of each file.
   - INT8 export is tried and its speed and accuracy recorded, but it is not required by the gate.
   - `tools/models.yaml` (committed) records each model: directory name, source weights, export command, Ultralytics version and sha256 sums. The weights stay out of git (Q2).
4. **Runtime dependency.**
   - Following the method used for zxing-cpp, `openvino` (Python runtime only) is installed into a scratch folder first. This checks that it imports with the system numpy 1.21.5 and `cv2` 4.5.4 without upgrading either.
   - If the check passes, pin it in `requirements.txt`. If no release works with numpy 1.21.5, stop and ask.
5. **`core/images.py`**: decode to a BGR `numpy` array from plain inputs (bytes, width, height, step, encoding), so nodes only unpack messages.
   - JPEG/PNG bytes are decoded with `cv2.imdecode`.
   - Supported raw encodings: `rgb8`, `bgr8`, `mono8`, `yuv422_yuy2` (`cv2.COLOR_YUV2BGR_YUY2`). Anything else raises an error.
   - Row padding (`step` > width × bytes per pixel) is handled.
   - pytest with synthetic images for each encoding.
6. **`core/detection.py`**: pre- and post-processing and class mapping.
   - **Class map.** Built from the `classes.yaml` map selected by `class_map` and the model's class names from `metadata.yaml`:
     - unmapped model classes are dropped;
     - a mapped value outside `our_classes` is an error at startup;
     - so is an unknown map key.
   - **Letterbox.** Resize, keeping aspect ratio, to `imgsz` x `imgsz`, padded with 114. The function returns the scale and padding.
   - **Preprocess.** BGR to RGB, scale to 0..1, NCHW float32.
   - **Postprocess.** Takes the raw YOLO11 output (1, 4 + nc, N): boxes as cx, cy, w, h and per-class scores, with no objectness. Steps:
     1. take the best class per anchor;
     2. drop unmapped classes and scores below `score_threshold`;
     3. run class-aware NMS (`cv2.dnn.NMSBoxes` with a per-class offset, `nms_iou`), capped at `max_detections`;
     4. undo the letterbox and clip to the source image, so boxes are in source-image pixels (spec 4).
   - **`RateGate`.** Decides, per camera, whether a frame is due, from **image stamps** rather than timers, so live and bag replay behave the same.
     - The schedule is phase-locked: `next_due += period`, and it resets to the frame stamp if it falls more than one period behind. This makes the long-run rate equal the target even when the source rate is not a multiple of it. Example: 23.5 Hz in gives 10 Hz out, where `stamp + period` would give about 7.8 Hz.
     - The period can be changed at runtime (mission state).
     - A stamp that goes backwards resets the gate (bag loop).
   - **pytest:**
     - class mapping;
     - letterbox round trip;
     - postprocess on hand-built output tensors: threshold, NMS within a class, no NMS across classes, unletterboxed boxes, clipping;
     - `RateGate` at 23.5 to 10 Hz, 30 to 3 Hz and 30 to 1 Hz (rate within 2%), and with backwards stamps.
7. **`core/openvino_model.py`**: a thin wrapper.
   - It loads the `.xml` from the model directory and reads `metadata.yaml`.
   - It compiles for `device` with `INFERENCE_NUM_THREADS` = `num_threads` and the `LATENCY` performance hint. `num_threads` caps CPU taken from SLAM and Nav2.
   - `infer(tensor) -> ndarray`.
   - The input shape must match `imgsz`, or loading fails.
8. **Detector node** (`nodes/detector_node.py`).
   - **Frame intake.** The image callbacks only decode headers and offer the frame to that camera's `RateGate`. A due frame replaces the camera's single "latest frame" slot. Nothing is queued, so a busy worker means dropped frames (spec 6.1).
   - **Worker.** One worker thread takes the oldest-stamped full slot, decodes the image, runs inference and publishes. Inference never runs on the executor thread. OpenVINO releases the GIL during inference (UNVERIFIED. H2 showed the node keeping its rates at 16 inferences/s of about 35 ms each, but did not isolate the GIL).
   - **Output.** One `Detection2DArray` per processed frame, empty arrays included, so rates are measurable downstream:
     - `header` is copied from the image (stamp and optical frame);
     - per detection: `bbox` in source pixels, one `ObjectHypothesisWithPose` with `class_id` = our class and `score`; `id` left empty (tracking is P2).
   - **Mission state.** `ON_STAIRS` and `ON_TERRAIN` set the cameras in `reduced_rate_cameras` (`[left, right]`) to `side_rate_reduced_hz`. Every other state restores `detector_rate_hz` from `cameras.yaml`.
   - **Debug image** (`publish_debug_image`): boxes and labels drawn on the frame, downscaled to `debug_image_max_width`, published on `/perception/debug/<camera>/image` (spec 4). It is also published as a JPEG `CompressedImage` on `<topic>/compressed`, so `rqt_image_view` on the laptop is usable over Wi-Fi (Q6).
   - **Startup.** An invalid class map, or a missing or unloadable model, gives a single FATAL line and exit code 1, as the reporter does on a bad `competition.yaml` (Q3).
   - **New parameters** in `perception.yaml`: `nms_iou` (0.5), `max_detections` (50), `num_threads` (2), `reduced_rate_cameras`, `debug_image_max_width` (640), `debug_jpeg_quality` (80). `model_path` becomes the model directory; a relative path resolves against the package's `models/` (installed by `setup.py` if present).
   - **Unit test** `test/test_detector_node.py` (launch_testing, isolated domain), with a model directory present:
     - synthetic images on all three camera topics give `Detection2DArray`s with the image header;
     - a `MissionState` `ON_STAIRS` lowers the side rates;
     - the debug topics appear only when enabled.
9. **Bag-replay rate test** `test/test_bag_rates.py`.
   - Inputs: bag path from `LITE3_BAG_WALK_CELLS`, model from `LITE3_MODEL_DIR`.
   - It plays the bag with `--clock`, runs `perception_bag.launch.py`, and counts `Detection2DArray`s per camera by header stamp over the bag's span. It passes when each camera reaches at least 90% of its configured rate.
   - It skips with a clear message if the bag or model is missing; a skip does not pass the gate.
   - Developer check: run it on `lite3_20261111_113754`, with `--cameras front` since that bag has no side cameras. This check does not count towards the gate.
10. **Docs.**
    - Spec section 3: add `core/images.py`, `core/detection.py`, `core/openvino_model.py` and `core/rate_stats.py`.
    - Spec 6.1: add the new parameters.
    - Spec 7: record the runtime decision (Q1).
    - Spec 5 and 16: the verified side-camera facts from H1.
    - History entries per task.
    - The gate entry.

## Files

- `src/perception/lite3_perception/package.xml`, `setup.py`, `requirements.txt`
- `src/perception/lite3_perception/config/{side_cameras.yaml (new), perception.yaml, calibration/.gitkeep (new)}`
- `src/perception/lite3_perception/launch/side_cameras.launch.py` (new); `perception{,_bag}.launch.py` (`publish_debug_image`, `cameras_path` and `perception_path` arguments)
- `src/perception/lite3_perception/lite3_perception/core/{side_cameras,images,detection,openvino_model,rate_stats,proc_stats}.py` (new)
- `src/perception/lite3_perception/lite3_perception/nodes/detector_node.py`
- `src/perception/lite3_perception/tools/{export_detector.py, check_parity.py, requirements-export.txt, models.yaml, topic_rate.py, proc_monitor.py, side_check.py, bag_rates.py, detect_bag.py}` (new)
- `src/perception/lite3_perception/test/{test_side_cameras_launch, test_images, test_detection, test_rate_stats, test_detector_node, test_bag_rates, test_model_fixture}.py` (new)
- `src/perception/lite3_perception/models/{yolo11n_coco_416_openvino,yolo11n_coco_416_int8_openvino}/` (committed exports)
- `src/perception/lite3_perception/test/fixtures/`: two or three JPEGs from `bags/depth_rgb_snapshots/` with printed survivors and background people
- `docs/perception/SPEC_PERCEPTION.md`, `docs/perception/HISTORY_PERCEPTION.md`

No shared files and nothing in mission_nav change.

## Gate tests

G1-G3 and H1-H3 are copied from spec section 15 P1. G4-G8 are added.

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `pytest` for class mapping and pre/post-processing in `core/` (`test_detection.py`, `test_images.py`) | All pass |
| G2 | AUTO | Export script produces an OpenVINO model at `imgsz` 416 (`tools/export_detector.py`, then `test_model_fixture.py`) | Model loads and runs on a fixture image |
| G3 | AUTO | Bag replay of `walk_cells`, script measures output rates (`test_bag_rates.py`) | Each camera publishes at >= 90% of its configured rate |
| G4 | AUTO (added) | P0 regression: `colcon build --packages-up-to lite3_perception`, then `colcon test --packages-select lite3_perception lite3_perception_interfaces` | Build exit 0 with no warnings; all tests pass, lint included; six nodes alive after 10 s (with the model present) |
| G5 | AUTO (added) | `test_side_cameras_launch.py` | Two nodes; namespaces, devices, optical frame IDs and distinct `camera_info_url`s as configured |
| G6 | AUTO (added) | `RateGate` and `rate_stats` tests | Output rates within 2% of target for 23.5 to 10 Hz, 30 to 3 Hz and 30 to 1 Hz; backwards stamps reset |
| G7 | AUTO (added) | Parity check in the export venv: our pre/post-processing plus OpenVINO against Ultralytics `predict` on the same `.xml`, on the fixtures | Same set of mapped detections; matched boxes IoU >= 0.9 and scores within 0.02 |
| G8 | AUTO (added) | `test_detector_node.py` | Headers copied; ON_STAIRS lowers the side rates; debug topics only when enabled |
| H1 | HUMAN | `side_cameras.launch.py` on the robot, both cameras | `/cam_left/image_raw` and `/cam_right/image_raw` publish in the chosen mode; frame IDs are the optical frames; each camera on the correct side; rate (with `topic_rate.py`) and CPU with both running recorded |
| H2 | HUMAN | On the NUC with SLAM and Nav2 running (proxy: `lite3_launcher`, see the H2 procedure) | With `t2`, standing and walking: front >= 8 Hz, sides >= 2 Hz, perception RAM < 1.5 GB (target); CPU and RAM recorded |
| H3 | HUMAN | Debug images in `rqt_image_view` with printed survivors | Owner judges detections usable; misses recorded |

AUTO tests run with `ROS_LOCALHOST_ONLY=1` and a domain other than 9.

**Gate passed 2026-11-19** (history: `GATE P1 PASSED`). H3 was accepted with prints at 0.5-1 m only (Anton).

### HUMAN procedures

Branch `perception/p1-detector`. The commit hash to test is filled in at gate time; record the hash you tested (`git rev-parse --short HEAD`) with your results.

Commands are for bash. Each code block runs in its own terminal unless it says otherwise. `<...>` marks the only values to fill in.

Let the `topic_rate.py` and `proc_monitor.py` commands finish by themselves (`--duration`). Ctrl-C also stops `tee`, which can cut off their summary.

#### Robot setup (once, before H1)

On the robot, in the container user's home directory, clone the repository if it is not there yet. The repository root is the workspace, `~/hegotthatdawginhim`.

```bash
cd ~ && [ -d hegotthatdawginhim ] || git clone https://github.com/antonkarve/hegotthatdawginhim.git
```

On the robot. The exported models are committed (`src/perception/lite3_perception/models/*_openvino/`), so `git pull` brings them; nothing is copied from the dev machine.

```bash
cd ~/hegotthatdawginhim
export ROS_DOMAIN_ID=9
git fetch origin && git checkout perception/p1-detector && git pull --ff-only
git rev-parse --short HEAD                       # record this
rosdep install --from-paths src --ignore-src -y  # installs v4l2_camera
python3 -m pip install --user -r src/perception/lite3_perception/requirements.txt
python3 -c "import openvino, numpy; print(openvino.__version__, numpy.__version__)"
# expect 2026.4.1... and 1.21.5
```

Check the model files against `tools/models.yaml` (every line must say OK):

```bash
python3 - <<'EOF'
import hashlib, os, yaml
root = 'src/perception/lite3_perception'
models = yaml.safe_load(open(f'{root}/tools/models.yaml'))
for name, entry in models.items():
    for fname, digest in entry['files'].items():
        path = f'{root}/models/{name}/{fname}'
        ok = (os.path.exists(path) and
              hashlib.sha256(open(path, 'rb').read()).hexdigest() == digest)
        print('OK ' if ok else 'BAD', path)
EOF
```

Build (this installs the models with the package):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_perception
source install/setup.bash
mkdir -p ~/p1_logs
```

Every new terminal on the robot below starts with:

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
```

#### H1: side cameras on the robot

Pass: both topics publish at 1280 x 720; frame IDs are `cam_left_optical_frame` and `cam_right_optical_frame`; each camera is on its own side; rates and CPU recorded.

**Run by Anton on 2026-11-17; all criteria met.** Logs in `docs/perception/logs/2026-11-17_P1_H1/`; results in the history. `side_cameras.yaml` now defaults to `yuv422_yuy2`, so steps 4 and 5 below (rgb8 first, then yuv422_yuy2) describe the run as it was done. Repeating them today would measure yuv422_yuy2 twice.

1. Terminal 1, start both drivers and keep their log:

   ```bash
   ros2 launch lite3_perception side_cameras.launch.py 2>&1 | tee ~/p1_logs/h1_launch_rgb8.log
   ```

2. Terminal 2, topics, frame IDs, image size and the driver parameters:

   ```bash
   ros2 topic list | grep -E '^/cam_(left|right)' | tee ~/p1_logs/h1_topics.txt
   for s in left right; do
     ros2 topic echo --once --field header /cam_$s/image_raw
     ros2 topic echo --once --no-arr /cam_$s/image_raw | grep -E 'height|width|encoding'
   done 2>&1 | tee ~/p1_logs/h1_headers.txt
   for s in left right; do
     for p in video_device pixel_format image_size output_encoding camera_frame_id \
              camera_info_url auto_exposure exposure_time_absolute gain exposure_dynamic_framerate; do
       echo -n "$s $p: "; ros2 param get /cam_$s/v4l2_camera $p
     done
   done 2>&1 | tee ~/p1_logs/h1_params.txt
   ```

   If `exposure_dynamic_framerate` failed to set, terminal 1 shows a parameter type error. Record it.

3. Terminal 2, side check: this prints the mean brightness of each camera once a second. Cover the **left** lens with your hand; the `left` value must drop sharply and `right` must not. Stop it with Ctrl-C.

   ```bash
   python3 src/perception/lite3_perception/tools/side_check.py
   ```

   If the sides are swapped, stop terminal 1 (Ctrl-C) and restart it with the devices exchanged, then repeat this step:

   ```bash
   ros2 launch lite3_perception side_cameras.launch.py left_device:=/dev/camera2 right_device:=/dev/camera1 2>&1 | tee ~/p1_logs/h1_launch_rgb8.log
   ```

   Record which `/dev/cameraN` is left. The agent then updates `side_cameras.yaml`.

4. Rate and CPU with both cameras, `rgb8`. Run these two at the same time, in terminals 2 and 3:

   ```bash
   python3 src/perception/lite3_perception/tools/topic_rate.py /cam_left/image_raw /cam_right/image_raw --duration 60 2>&1 | tee ~/p1_logs/h1_rate_rgb8.txt
   ```

   ```bash
   python3 src/perception/lite3_perception/tools/proc_monitor.py v4l2_camera_node --duration 60 | tee ~/p1_logs/h1_cpu_rgb8.txt
   ```

5. Repeat with `output_encoding: yuv422_yuy2`. Stop terminal 1, then in terminal 1:

   ```bash
   CFG=$(ros2 pkg prefix lite3_perception)/share/lite3_perception/config/side_cameras.yaml
   sed 's/output_encoding: rgb8/output_encoding: yuv422_yuy2/' "$CFG" > ~/p1_logs/side_yuy2.yaml
   grep output_encoding ~/p1_logs/side_yuy2.yaml
   ros2 launch lite3_perception side_cameras.launch.py config:=$HOME/p1_logs/side_yuy2.yaml 2>&1 | tee ~/p1_logs/h1_launch_yuy2.log
   ```

   Add `left_device:=... right_device:=...` if you swapped the sides in step 3. Then, in terminals 2 and 3 at the same time:

   ```bash
   python3 src/perception/lite3_perception/tools/topic_rate.py /cam_left/image_raw /cam_right/image_raw --duration 60 2>&1 | tee ~/p1_logs/h1_rate_yuy2.txt
   ```

   ```bash
   python3 src/perception/lite3_perception/tools/proc_monitor.py v4l2_camera_node --duration 60 | tee ~/p1_logs/h1_cpu_yuy2.txt
   ```

6. Optional, MJPG. Stop terminal 1, then:

   ```bash
   CFG=$(ros2 pkg prefix lite3_perception)/share/lite3_perception/config/side_cameras.yaml
   sed 's/pixel_format: YUYV/pixel_format: MJPG/' "$CFG" > ~/p1_logs/side_mjpg.yaml
   ros2 launch lite3_perception side_cameras.launch.py config:=$HOME/p1_logs/side_mjpg.yaml 2>&1 | tee ~/p1_logs/h1_launch_mjpg.log
   ```

   Then, in terminal 2:

   ```bash
   python3 src/perception/lite3_perception/tools/topic_rate.py /cam_left/image_raw /cam_right/image_raw --duration 30 2>&1 | tee ~/p1_logs/h1_rate_mjpg.txt
   ```

7. Calibration-file messages from the driver:

   ```bash
   grep -i -E 'calib|camera_info' ~/p1_logs/h1_launch_*.log | tee ~/p1_logs/h1_calib.txt
   ```

**Report back** the contents of `~/p1_logs/h1_*` (or copy the folder to the dev machine). Include:

- which device is left;
- whether `/cam_*/image_raw/compressed` is listed in `h1_topics.txt`;
- whether MJPG published.

#### H2: detector load on the NUC with SLAM and Nav2

**Run by Anton on 2026-11-18 (Part A) and 2026-11-19 (Part B); pass.** Logs in `docs/perception/logs/2026-11-18_P1_H2/` and `2026-11-19_P1_H2/`; results in the history. The "standing" runs were done with the robot sitting. The B4, B6 and measurement-block notes below were added after the run, from what it showed.

**Pass**, with the shipped default `t2` (FP32, 2 threads), in both the stationary run and the walking run:

- `/perception/detections/front` at least 8 Hz, `/perception/detections/left` and `/right` at least 2 Hz (the `stamp` line of `rates_t2.txt` and `rates_walk_t2.txt`);
- perception RAM under 1.5 GB (target): the `TOTAL` `pss_peak` of `cpu_perception_t2.txt` and `cpu_perception_walk_t2.txt`;
- CPU and RAM of perception and of the navigation stack recorded, and any slowdown of the stack against its baseline recorded.

The other variants (`t1`, `t4`, `int8_t2`) are measured for comparison and are not judged. If `t2` fails and another variant passes, report it: changing the default is Anton's decision.

**Stack under test.** Mission_nav's stack is not ready, so the course package `lite3_launcher` stands in for it (Anton, 2026-11-18). `ros2 launch lite3_launcher lite3.launch.py slam:=True` starts:

| Part | Process | Topics and TF |
|---|---|---|
| Lidar odometry | `fastlio_mapping` | `/livox/lidar`, `/livox/imu` in; `/fastlio/odometry`, `/cloud_registered_body` out |
| Odometry relay | `odom_relay.py` | `/odom`, TF `odom -> base_link` |
| 2D scan | `pointcloud_to_laserscan_node` | `/cloud_registered_body` in, `/scan` out |
| SLAM | `async_slam_toolbox_node`, `map_saver_server`, `lifecycle_manager_slam` | `/map`, TF `map -> odom` |
| Nav2 | one process, `nav2_container`: controller (MPPI), planner, smoother, behaviours, BT navigator, waypoint follower, velocity smoother, both costmaps, `lifecycle_manager_navigation` | `nav_cmd_vel` out |
| Velocity mux | `twist_mux` | `nav_cmd_vel`, `joy_cmd_vel` in; `/cmd_vel` out |
| Joystick | `joy_node`, `teleop_twist_joy_node` | `joy_cmd_vel` only while LB is held |

It does **not** start the sensor drivers: Orbbec, Livox and the robot bridge must already run, with `base_link -> livox_frame` in `/tf_static`.

Its load differs from mission_nav's final stack, so H2 is re-run on that stack once it runs:

- slam_toolbox runs with `use_scan_matching: False` and adds a scan only after 0.3 m of travel, so it is light, and almost idle while standing. Fast-LIO runs all the time; mission_nav does not plan to use it.
- No Nav2 goal is sent, so the MPPI controller, the heaviest part of Nav2, stays idle. The costmaps run.

**Safety.** The robot stays in `lite3_manual` throughout; the robot ignores `/cmd_vel` in that mode (Anton). Walk it only with the DEEP Robotics handheld remote. Do not send Nav2 goals (no RViz "2D Goal Pose"), and do not touch the gamepad's LB button. Step A5 checks that nothing publishes velocity commands.

**Logs.** All files of this run go into one folder on the NUC (see `docs/perception/logs/README.md`). Open all terminals on the same day, or set the date by hand.

**Terminals**, all on the NUC. Each one starts with the robot terminal line above, then this line:

```bash
LOG=~/perception_logs/$(date +%F)_P1_H2 && mkdir -p $LOG && echo $LOG
```

| Terminal | Runs |
|---|---|
| T1 | `lite3_launcher` (from A2 to the end) |
| T2 | side cameras (from B4) |
| T3 | perception (B5 and B6) |
| T4 | checks and measurements |

In T4, also set these once. If you open T4 again later, repeat them:

```bash
TOOLS=src/perception/lite3_perception/tools
NAV="/fastlio/odometry /odom /scan /local_costmap/costmap /global_costmap/costmap /map"
STACK="fastlio_mapping odom_relay pointcloud_to_laserscan slam_toolbox map_saver_server lifecycle_manager nav2_container twist_mux teleop_node joy_node"
DET="/perception/detections/front /perception/detections/left /perception/detections/right"
PERC="detector_node lidar_fusion_node qr_reader_node scene_query_node reporter_node scoring_client_node v4l2_camera_node"
```

`NAV` is the navigation stack's health topics. `STACK` and `PERC` are the command-line patterns of its processes and of perception's. The rates are measured best-effort, which receives from reliable and best-effort publishers alike.

##### Part A: start `lite3_launcher` and check it

Do not start Part B unless every check in Part A passes. If one fails, stop T1 (Ctrl-C), keep `$LOG`, and report which check failed and what it printed.

**A0. Update the NUC.** The branch was rebased onto `main` on 2026-11-18 and force-pushed, so `git pull --ff-only` fails on the NUC's old copy. In T4 (this discards any local changes in the NUC's copy of the repository):

```bash
git fetch origin && git checkout perception/p1-detector && git reset --hard origin/perception/p1-detector
git log --oneline -1
colcon build --symlink-install --packages-up-to lite3_perception && source install/setup.bash
```

Look for: the commit shown is the one I name when I hand over H2. The build ends with no failed packages. Run `source install/setup.bash` again in T1-T3 if they were open before the build.

**A1. Drivers.** Start the robot's drivers (Orbbec, Livox, robot bridge) as you usually do, with the robot in `lite3_manual`, standing. Then, in T4:

```bash
git rev-parse --short HEAD | tee $LOG/commit.txt
python3 $TOOLS/topic_rate.py /livox/lidar /livox/imu /camera/color/image_raw/compressed --duration 10 2>&1 | tee $LOG/check_drivers.txt
timeout 5 stdbuf -oL ros2 run tf2_ros tf2_echo base_link livox_frame 2>&1 | tee $LOG/check_livox_mount.txt
```

Look for:

- `check_drivers.txt`: no `not found` line. `/livox/lidar` about 10 Hz, the front camera about 23 Hz, `/livox/imu` at a steady rate (record it).
- `check_livox_mount.txt`: a `Translation` of about `[0.187, 0.000, 0.125]` (`docs/SPEC.md` section 6). If it says the frame does not exist, `odom_relay` cannot work: stop and report.

**A2. Start the stack.** T1:

```bash
ros2 pkg prefix lite3_launcher | tee $LOG/lite3_launcher_prefix.txt
ros2 launch lite3_launcher lite3.launch.py slam:=True 2>&1 | tee $LOG/lite3_launcher.log
```

Wait 30 s, then in T4:

```bash
grep -E 'Got base_link|Managed nodes are active|process has died|ERROR|FATAL' $LOG/lite3_launcher.log | tee $LOG/check_launcher_log.txt
```

Look for:

- `Got base_link -> livox_frame; relaying /fastlio/odometry -> /odom` once (from `odom_relay`).
- `Managed nodes are active` twice: Nav2 and SLAM lifecycle managers.
- No `process has died`. Any `ERROR` lines are recorded; report them even if the checks below pass.
- A few `Waiting for base_link -> livox_frame` lines at startup are normal. If they keep coming, the mount transform is missing.
- `joy_node` warnings about a missing gamepad are harmless.

**A3. Nodes and lifecycle states.** T4:

```bash
ros2 node list | sort | tee $LOG/nodes.txt
for n in /odom_relay /pointcloud_to_laserscan /slam_toolbox /map_saver /lifecycle_manager_slam \
         /nav2_container /controller_server /smoother_server /planner_server /behavior_server \
         /bt_navigator /waypoint_follower /velocity_smoother /lifecycle_manager_navigation \
         /local_costmap/local_costmap /global_costmap/global_costmap \
         /twist_mux /joy_node /teleop_twist_joy_node; do
  grep -qx "$n" $LOG/nodes.txt && echo "OK      $n" || echo "MISSING $n"
done | tee $LOG/check_nodes.txt
pgrep -af fastlio_mapping | tee -a $LOG/check_nodes.txt
for n in map_saver controller_server smoother_server planner_server behavior_server \
         bt_navigator waypoint_follower velocity_smoother; do
  echo -n "$n: "; ros2 lifecycle get /$n
done 2>&1 | tee $LOG/check_lifecycle.txt
```

Look for:

- Every line in `check_nodes.txt` says `OK`, and the last line shows a `fastlio_mapping` process. Fast-LIO is checked by process because the launch file does not set its node name.
- Every line in `check_lifecycle.txt` says `active [3]`.

**A4. Health topics and TF.** T4, with the robot still standing:

```bash
python3 $TOOLS/topic_rate.py $NAV --duration 30 2>&1 | tee $LOG/check_stack_rates.txt
timeout 5 stdbuf -oL ros2 run tf2_ros tf2_echo map base_link 2>&1 | tee $LOG/check_tf_map_base.txt
```

Look for:

- `check_stack_rates.txt`: no `not found` line. `/fastlio/odometry`, `/odom` and `/scan` about 10 Hz (the lidar rate). `/local_costmap/costmap` about 2 Hz and `/global_costmap/costmap` about 1 Hz (`publish_frequency` in `nav2_params.yaml`). `/map` may publish rarely or not at all while the robot stands still; record what it shows.
- `check_tf_map_base.txt`: `Translation` and `Rotation` lines, with no frame error. This shows the full chain `map -> odom -> base_link`, and that `/tf` is published in `lite3_manual` (spec section 16).

**A5. Nothing commands motion.** T4:

```bash
python3 $TOOLS/topic_rate.py /cmd_vel /nav_cmd_vel /joy_cmd_vel --duration 10 2>&1 | tee $LOG/check_cmd_vel.txt
```

`Twist` has no header, so only the `receive` lines count. Each must show `receive: n=0`, or the topic must be `not found`. If any shows messages, run `ros2 topic echo --once /cmd_vel` (or whichever topic it is): all zeros is harmless, but record it. **Anything non-zero: stop T1 at once (Ctrl-C) and report.**

##### Part B: measurements

**B1. Parameter variants.** T4 (`t2`, 2 threads FP32, is the shipped default):

```bash
P=$(ros2 pkg prefix lite3_perception)/share/lite3_perception/config/perception.yaml
for t in 1 2 4; do
  sed "s/^    num_threads: 2 /    num_threads: $t /" "$P" > $LOG/perception_t$t.yaml
done
sed 's/model_path: yolo11n_coco_416_openvino /model_path: yolo11n_coco_416_int8_openvino /' "$P" > $LOG/perception_int8_t2.yaml
grep -H -E 'num_threads|model_path' $LOG/perception_*.yaml
```

Look for: `num_threads` 1, 2 and 4 in the three `perception_t*.yaml`, and `yolo11n_coco_416_int8_openvino` in `perception_int8_t2.yaml`.

There are two measurement blocks, both run in T4. Each takes 120 s and prints its files at the end; let it finish by itself. Set `RUN` first, as each step says. Before starting a block, `jobs` in T4 must print nothing. A block still running from an earlier attempt would write into the same files, and `proc_monitor.py` would count the other instance among the stack's processes.

*Stack block* (perception off):

```bash
python3 $TOOLS/topic_rate.py $NAV --duration 120 > $LOG/nav_$RUN.txt 2>&1 &
python3 $TOOLS/proc_monitor.py $STACK --duration 120 > $LOG/cpu_stack_$RUN.txt 2>&1 &
wait; tail -n +1 $LOG/nav_$RUN.txt $LOG/cpu_stack_$RUN.txt
```

*Full block* (perception on):

```bash
python3 $TOOLS/topic_rate.py $DET --duration 120 > $LOG/rates_$RUN.txt 2>&1 &
python3 $TOOLS/proc_monitor.py $PERC --duration 120 > $LOG/cpu_perception_$RUN.txt 2>&1 &
python3 $TOOLS/topic_rate.py $NAV --duration 120 > $LOG/nav_$RUN.txt 2>&1 &
python3 $TOOLS/proc_monitor.py $STACK --duration 120 > $LOG/cpu_stack_$RUN.txt 2>&1 &
wait; tail -n +1 $LOG/rates_$RUN.txt $LOG/cpu_perception_$RUN.txt $LOG/nav_$RUN.txt $LOG/cpu_stack_$RUN.txt
```

**B2. Baseline, standing.** No side cameras, no perception, robot standing still. T4:

```bash
RUN=base_still
```

Run the stack block, then:

```bash
ps -eo pid,pcpu,rss,args --sort=-pcpu | cut -c1-200 | head -n 30 | tee $LOG/top_processes.txt
```

Look for: in `cpu_stack_base_still.txt`, a line for each `STACK` process (`no matching processes` means the patterns are wrong: report it with `top_processes.txt`). `top_processes.txt` shows the drivers' and other processes' CPU and RSS (KB) for the record.

**B3. Baseline, walking.** Set `RUN=base_walk` in T4 and start the stack block. Walk the robot with the handheld remote at normal pace for the whole 120 s, including turns. Use a route you can repeat in B6. Then stand the robot still.

Look for: `/map` now publishing in `nav_base_walk.txt`. The `fastlio_mapping` RSS in `cpu_stack_base_walk.txt` may be higher than standing, since its map grows as the robot moves.

**B4. Side cameras.** T2. The defaults are the H1 results (port 1 left, `yuv422_yuy2`):

```bash
ros2 launch lite3_perception side_cameras.launch.py 2>&1 | tee $LOG/side_cameras.log
```

Then, in T4, check that both cameras publish:

```bash
python3 $TOOLS/topic_rate.py /cam_left/image_raw /cam_right/image_raw --duration 5 2>&1 | tee $LOG/check_side_cameras.txt
```

Look for: both topics at about 30 Hz. If one is `not found` or `n=0`, look for `Failed opening device` in T2. On 2026-11-18, `/dev/camera2` failed with `Permission denied (13)`, and a reboot fixed it. Do not start B5 until both publish.

**B5. Variants, standing.** For each `V` in `t2`, `t1`, `t4`, `int8_t2`, in this order, with the robot standing still:

1. T3, start perception, then wait 20 s:

   ```bash
   V=t2   # then t1, t4, int8_t2
   ros2 launch lite3_perception perception.launch.py perception_path:=$LOG/perception_$V.yaml 2>&1 | tee $LOG/launch_$V.log
   ```

2. T4, set `RUN=t2` (the same value as `V`), then run the full block.
3. Stop T3 (Ctrl-C) before the next variant.

Look for, per variant, as soon as its block ends:

- `rates_$RUN.txt`: the `stamp` mean of front, left and right (the pass figures for `t2`).
- `cpu_perception_$RUN.txt`: the `TOTAL` line, `pss_peak` and `cpu_mean`.
- `nav_$RUN.txt` against `nav_base_still.txt`: `/odom` and `/scan` means and `max_gap`. A mean more than about 10% lower than the baseline, or `max_gap` well above about 200 ms, means perception is slowing the stack; record it.

**B6. Walking, `t2`.** T3, start perception with the `t2` parameters, but its own log name, so the standing run's `launch_t2.log` is kept. Wait 20 s:

```bash
ros2 launch lite3_perception perception.launch.py perception_path:=$LOG/perception_t2.yaml 2>&1 | tee $LOG/launch_walk_t2.log
```

Then set `RUN=walk_t2` in T4, start the full block, and walk the same route as in B3 for the whole 120 s. Stand the robot still afterwards and leave T3 running for B7.

Look for: the same figures as in B5, with `nav_walk_t2.txt` compared against `nav_base_walk.txt`.

**B7. TF tree.** T4, with everything still running. `view_frames` listens for 10 s and writes `tf_frames.pdf` and `tf_frames.gv` into `$LOG`.

```bash
cd $LOG && ros2 run tf2_tools view_frames -t 10 -o tf_frames && cd ~/hegotthatdawginhim
python3 $TOOLS/topic_rate.py /tf /tf_static --duration 20 2>&1 | tee $LOG/tf_rates.txt
ros2 topic info -v /tf 2>&1 | tee $LOG/tf_publishers.txt
```

Look for: `map -> odom -> base_link`, with the sensor frames under `base_link`, in `tf_frames.pdf`. `tf_publishers.txt` should name `slam_toolbox` and `odom_relay`, and any other publisher (record it). `/tf` messages have no single header, so `topic_rate.py` reports only receive times for them.

**B8. Detector figures and summary.** T4:

```bash
grep -H 'detector:' $LOG/launch_*.log | tail -n 60 | tee $LOG/detector_stats.txt
(cd $LOG && awk '/^\/(perception\/detections\/.*|odom|scan)$/ {t = $0} /stamp/ && t {print FILENAME ": " t " " $0; t = ""}' rates_*.txt nav_*.txt && grep -H TOTAL cpu_*.txt) | tee $LOG/summary.txt
```

Look for:

- `detector_stats.txt`: per camera, processed rate and inference time in ms; `replaced` counts frames the worker was too busy to take.
- `summary.txt`: all the key figures in one place.

**B9. Stop.** Ctrl-C in T3, T2 and T1, in that order.

**Report back:**

- Copy `$LOG` from the NUC into `docs/perception/logs/<date>_P1_H2/nuc/`, the same way as the H1 logs (small files only). Add terminal transcripts in `terminals/` if you keep them.
- Tell me anything the procedure did not foresee: failed checks, `ERROR` lines, a robot that fell or was stopped during a walking run.

#### H3: debug images with printed survivors

**Run by Anton on 2026-11-19; pass** (all three cameras judged usable). Logs in `docs/perception/logs/2026-11-19_P1_H3/`; results in the history. That run's bag held only the debug images and detections. The camera image topics were added to step 5 afterwards (spec section 15, Bags).

Pass: Anton judges the detections usable on each camera; misses and false detections recorded.

**Logs.** One folder per machine for this run (see `docs/perception/logs/README.md`): on the NUC for the launch logs, on your laptop for screenshots and notes. The laptop's bag is not committed and goes to `~/bags/`.

1. Setup: put printed survivors at about 0.5, 1, 2 and 3 m from the robot, on walls seen by the front, left and right cameras. Ask one or two people to stand behind a low wall in view. **The left camera must be mounted the right way up:** in `walk_cells_provisional_20261117` its image was upside down. Check in the left debug image (step 4) that the survivors stand upright, before recording results.
2. On the robot, terminal 1 (started with the robot terminal line above):

   ```bash
   LOG=~/perception_logs/$(date +%F)_P1_H3 && mkdir -p $LOG && echo $LOG
   ros2 launch lite3_perception side_cameras.launch.py 2>&1 | tee $LOG/side_cameras.log
   ```

3. On the robot, terminal 2 (started with the robot terminal line above):

   ```bash
   LOG=~/perception_logs/$(date +%F)_P1_H3 && mkdir -p $LOG
   ros2 launch lite3_perception perception.launch.py publish_debug_image:=true 2>&1 | tee $LOG/perception_launch.log
   ```

4. On your laptop, connected to the NUC's hotspot (the only network from which your computer reaches the NUC); only standard ROS 2 packages needed:

   ```bash
   export ROS_DOMAIN_ID=9
   source /opt/ros/humble/setup.bash
   LOG=~/perception_logs/$(date +%F)_P1_H3 && mkdir -p $LOG && echo $LOG
   ros2 topic list | grep /perception/debug
   ros2 run rqt_image_view rqt_image_view
   ```

   In the window's topic list, pick `/perception/debug/front/image/compressed`, then `/perception/debug/left/image/compressed` and `/perception/debug/right/image/compressed`. Save a screenshot of each into the laptop's `$LOG` folder, named after the camera (`front.png`, `left.png`, `right.png`).
5. Laptop, second terminal: record what you see for later review (stop with Ctrl-C after about 60 s):

   ```bash
   export ROS_DOMAIN_ID=9 && source /opt/ros/humble/setup.bash && mkdir -p ~/bags
   ros2 bag record -o ~/bags/p1_h3_debug_$(date +%F) /perception/debug/front/image/compressed /perception/debug/left/image/compressed /perception/debug/right/image/compressed /perception/detections/front /perception/detections/left /perception/detections/right \
     /camera/color/image_raw/compressed /camera/color/camera_info /cam_left/image_raw/compressed /cam_left/camera_info /cam_right/image_raw/compressed /cam_right/camera_info
   ```

**Report back:**

- Write `notes.md` in the laptop's `$LOG` folder, per camera:
  - which survivors at which distance were boxed, and their scores;
  - which were missed;
  - false detections other than the real people (who are expected; P2 removes them).
- Copy the NUC's `$LOG` into `docs/perception/logs/<date>_P1_H3/nuc/`, and the laptop's `$LOG` (screenshots and `notes.md`) into `.../laptop/`.
- The bag `~/bags/p1_h3_debug_<date>` stays out of git; mention where it is kept.

## Facts to verify

- Robot: `pip` and internet available (UNVERIFIED, shared with P3); `v4l2_camera` installed in the container through `rosdep`.
- `openvino` Python runtime works with system numpy 1.21.5 and does not upgrade it (task 4).
- Ultralytics imports PyTorch even for OpenVINO inference (spec 7, UNVERIFIED). The task 3 venv answers it; if confirmed, update the spec.
- The output layout of the YOLO11 OpenVINO export at 416 is (1, 84, 3549), with no objectness (task 3; checked against `metadata.yaml` and G7).
- `v4l2_camera` behaviour with a missing `camera_info_url` file; MJPG decoding; whether a `compressed` transport is published (H1).
- The robot publishes `/camera/color/image_raw/compressed` live, not only in the bag. This needs the `image_transport` compressed plugin on the robot (UNVERIFIED). If it is missing, the front camera uses `transport: raw` on the robot.
- OpenVINO releases the GIL during inference, so image callbacks keep running. Still UNVERIFIED: H2 met its rates, but did not test this directly.
- `lite3_launcher` (read from Anton's copy, 2026-11-18), all verified in H2 (2026-11-18 and 19):
  - the drivers publish `/livox/lidar` (10 Hz), `/livox/imu` (190 Hz) and `base_link -> livox_frame`;
  - `/tf` (`map -> odom -> base_link`) is published with the robot in `lite3_manual`;
  - nothing publishes on `/cmd_vel` without a Nav2 goal or the gamepad's LB button;
  - `/map` publishes at 0.5 Hz, sitting and walking;
  - Fast-LIO's node name is `laser_mapping`.
- Integrated GPU from the VM (`device: GPU`): out of scope, still UNVERIFIED.

## Decisions (Anton, 2026-11-17)

- Q1: build on the OpenVINO runtime directly. Ultralytics is used only in the dev-machine export venv (export and the G7 parity check).
- Q2: weights handled as proposed: gitignored `models/`, `tools/models.yaml` with the export command and sha256 sums, `rsync` to the robot. **Revised 2026-11-17:** the dev machine cannot reach the robot's network, so exported models are committed to git (shared commit `07b97f1` allows `models/*_openvino/`); the robot gets them with `git pull`. Source `.pt` weights stay ignored.
- Q3: the detector exits with FATAL when the model is missing or cannot be loaded.
- Q4: a walking bag can be recorded today with the cameras not yet in their confirmed positions. It is enough for G3, which measures rates, not positions. It is named `walk_cells_provisional_20261117`. It does not replace the `walk_cells` bag P2 and P6 need, which is recorded after the mounts are fixed and calibrated.
- Q5: all installs approved: the export venv, `pip install --user` of OpenVINO on the dev machine and the robot, and `rosdep install` for `v4l2_camera`.
- Q6: the debug image is also published as JPEG on `<topic>/compressed`.

### Recording `walk_cells_provisional_20261117`

You can reach the NUC only from its own hotspot, and the workstation only from RI_network, so the work is split into four sessions. NUC sessions and workstation sessions never run at the same time:

| Session | Your computer on | Where | What |
|---|---|---|---|
| 1 | NUC hotspot | NUC | Start the side cameras so they keep running after you disconnect; check them; note the NUC's addresses |
| 2 | RI_network | Workstation | Record the bag over the network; check it for drops and gaps; copy it to the NUC |
| 3 | NUC hotspot | NUC | Stop the side cameras; run G3 on the copied bag; delete the bag from the NUC |
| 4 | RI_network | Workstation | Copy the NUC's logs to the workstation, to download from there |

The workstation (about 100 GB free) keeps the bag; files can be downloaded from it to your own computer. It records the NUC's topics over RI_network, as for `lite3_20261111_113754`. Network drops may lower the rates a little; the session 2 check catches long gaps, which would cost G3 more.

The left camera must physically face left and the right camera right; exact mounts do not matter for P1. Walk past the printed survivors, QR codes and props, so the bag also serves H3 and the P3 fixtures.

**Programs must survive the disconnect.** Anything started in an SSH terminal stops when that connection drops, which happens when you switch networks. The side cameras are therefore started detached (`nohup ... &`) in session 1. Your usual drivers (Orbbec, Livox, robot bridge) must also keep running through session 2: if you start them from SSH terminals, start them the same way, or in `tmux` if it is installed.

#### Before the first session (once)

- **NUC:** the robot setup in "HUMAN procedures" below is done, and the branch is up to date: `cd ~/hegotthatdawginhim && git pull --ff-only`, then build.
- **Workstation:** run the same robot-setup commands on the workstation. Clone, check out the branch, then build. That builds the message types the workstation needs to record `/mission/state` (`lite3_interfaces`), and the tools used below. The OpenVINO install and the model checksum check are not needed there.

Start every terminal with its line below.

NUC terminals (N1, N2):

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash && mkdir -p ~/p1_logs ~/bags
```

Workstation terminals (W1, W2). `ROS_LOCALHOST_ONLY` must be unset there, or the workstation cannot see the NUC's topics:

```bash
export ROS_DOMAIN_ID=9 && unset ROS_LOCALHOST_ONLY && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash && mkdir -p ~/p1_logs ~/bags
```

#### Session 1: NUC (your computer on the NUC hotspot)

1. Start the robot's usual drivers so that they survive a disconnect (see above). Then, in **N1**, check that the front camera, lidar and IMU publish (about 23, 10 and 26 Hz):

   ```bash
   python3 src/perception/lite3_perception/tools/topic_rate.py /camera/color/image_raw/compressed /livox/points /imu/data --duration 10
   ```

2. **N1**, start the side cameras detached. The defaults are the H1 results (port 1 left, `yuv422_yuy2` output). The log goes to `~/p1_logs/side_cameras.log` and the process ID to `~/p1_logs/side_cameras.pid`:

   ```bash
   nohup ros2 launch lite3_perception side_cameras.launch.py > ~/p1_logs/side_cameras.log 2>&1 & echo $! > ~/p1_logs/side_cameras.pid
   sleep 5; tail -n 5 ~/p1_logs/side_cameras.log
   ```

3. **N1**, find out whether compressed side images actually arrive. H1 showed that the topics exist, but whether `image_transport` can compress `yuv422_yuy2` output is UNVERIFIED. If it cannot, `~/p1_logs/side_cameras.log` shows conversion errors and no messages arrive.

   ```bash
   python3 src/perception/lite3_perception/tools/topic_rate.py /cam_left/image_raw/compressed /cam_right/image_raw/compressed --duration 5 2>&1 | tee ~/p1_logs/rec_compressed_check.txt
   [ "$(grep -c 'receive: n=[1-9]' ~/p1_logs/rec_compressed_check.txt)" = 2 ] && echo "USE VARIANT A" || echo "USE VARIANT B"
   ```

   Write down the variant; session 2 needs it.

4. **Variant B only** (no compressed images). Raw 1280 x 720 side images are about 110 MB/s for both cameras, too much for the network. Restart the side cameras at 640 x 480, about 37 MB/s, in **N1**:

   ```bash
   kill -TERM $(cat ~/p1_logs/side_cameras.pid); sleep 3
   CFG=$(ros2 pkg prefix lite3_perception)/share/lite3_perception/config/side_cameras.yaml
   sed 's/image_size: \[1280, 720\]/image_size: [640, 480]/' "$CFG" > ~/p1_logs/side_record.yaml
   grep -E 'output_encoding|image_size' ~/p1_logs/side_record.yaml
   nohup ros2 launch lite3_perception side_cameras.launch.py config:=$HOME/p1_logs/side_record.yaml > ~/p1_logs/side_cameras.log 2>&1 & echo $! > ~/p1_logs/side_cameras.pid
   sleep 5; tail -n 5 ~/p1_logs/side_cameras.log
   ```

   Raw side images over the network are likely to drop frames even at this size. If session 2's gap check fails, record on the NUC instead (2.2 GB per minute; the NUC has about 18 GB free).

5. **N1**, note the NUC's addresses and its free disk. The bag is copied here in session 2: a few GB for variant A, about 2.2 GB per minute for variant B.

   ```bash
   hostname -I | tee ~/p1_logs/nuc_addresses.txt
   df -h ~
   ```

   Write down the addresses. In session 2, the workstation uses whichever of them it can reach.
6. Check the side cameras one last time, in **N1**, then disconnect. The side cameras keep running.

   ```bash
   pgrep -af v4l2_camera_node
   ```

   Two `v4l2_camera_node` processes must be listed.

#### Session 2: workstation (your computer on RI_network)

7. **W1**, find the NUC address that works from the workstation. Try each address from step 5 until this prints `group9`; it asks for the NUC password:

   ```bash
   NUC=user@<address from step 5>
   ssh $NUC hostname
   ```

8. **W1**, set the side-camera topics for your variant. Run **one** of these two blocks.

   Variant A (compressed side images):

   ```bash
   SIDE_TOPICS="/cam_left/image_raw/compressed /cam_right/image_raw/compressed"
   ```

   Variant B (raw side images):

   ```bash
   SIDE_TOPICS="/cam_left/image_raw /cam_right/image_raw"
   ```

9. **W1**, check what reaches the workstation (sides well above 3 Hz, front well above 10 Hz), and its free disk:

   ```bash
   python3 src/perception/lite3_perception/tools/topic_rate.py $SIDE_TOPICS /camera/color/image_raw/compressed /livox/points --duration 10
   df -h ~
   ```

10. **W1**, make the recorder subscribe to the side cameras best-effort, so a slow network link cannot make the camera drivers wait:

    ```bash
    for t in $SIDE_TOPICS; do printf '%s:\n  history: keep_last\n  depth: 10\n  reliability: best_effort\n  durability: volatile\n' "$t"; done > ~/p1_logs/ws_qos_overrides.yaml
    cat ~/p1_logs/ws_qos_overrides.yaml
    ```

11. **W1**, record. Start walking once it prints `Recording...`; stop with Ctrl-C after 2-3 minutes.

    ```bash
    ros2 bag record -o ~/bags/walk_cells_provisional_20261117 --qos-profile-overrides-path ~/p1_logs/ws_qos_overrides.yaml \
      /camera/color/image_raw/compressed /camera/color/camera_info \
      $SIDE_TOPICS /cam_left/camera_info /cam_right/camera_info \
      /livox/points /imu/data /tf /tf_static /mission/state
    ```

    Optional, **W2**, to watch the size grow:

    ```bash
    watch -n 5 du -sh ~/bags/walk_cells_provisional_20261117
    ```

12. **W1**, check the bag: the per-topic table, then rates and gaps from the camera header stamps. Reading the images takes a minute or two for a large bag.

    ```bash
    python3 src/perception/lite3_perception/tools/bag_rates.py ~/bags/walk_cells_provisional_20261117 --stamps /camera/color/image_raw/compressed $SIDE_TOPICS 2>&1 | tee ~/p1_logs/rec_bag_rates.txt
    ```

    Expected: front about 23 Hz, sides about 30 Hz, `/livox/points` about 10 Hz, `/imu/data` about 26 Hz; `/mission/state` may be 0 if mission_nav was not running.
    - Lower rates are fine if every camera stays well above its detector rate (front 10 Hz, sides 3 Hz).
    - What costs G3 is `max_gap`: a gap of a few seconds now and then is fine (`lite3_20261111_113754` had one of 2.4 s), but gaps adding up to more than about 5% of the bag would make G3 fail for the recording, not the detector.
    - If that happens, re-record.

13. **W1**, copy the bag to the NUC. It asks for the NUC password; a few GB take a few minutes over the network.

    ```bash
    ssh $NUC 'mkdir -p ~/bags ~/p1_logs'
    scp -r ~/bags/walk_cells_provisional_20261117 $NUC:bags/
    scp ~/p1_logs/rec_bag_rates.txt $NUC:p1_logs/
    ssh $NUC 'du -sh ~/bags/walk_cells_provisional_20261117'
    du -sh ~/bags/walk_cells_provisional_20261117
    ```

    The two sizes must match. The workstation keeps its copy.

#### Session 3: NUC (your computer on the NUC hotspot)

14. **N1**, stop the side cameras to free CPU for G3:

    ```bash
    kill -TERM $(cat ~/p1_logs/side_cameras.pid); sleep 3
    pgrep -af v4l2_camera_node || echo "side cameras stopped"
    ```

15. **N1**, check that the copy reads correctly on the NUC (the table must match `~/p1_logs/rec_bag_rates.txt`):

    ```bash
    python3 src/perception/lite3_perception/tools/bag_rates.py ~/bags/walk_cells_provisional_20261117
    ```

16. **N1**, run G3 on the NUC. The replay runs on its own ROS domain, localhost only, so it does not mix with the robot's live topics on domain 9.

    For **variant A**, the replay needs a cameras file that reads the compressed side topics:

    ```bash
    sed 's/transport: raw/transport: compressed/' install/lite3_perception/share/lite3_perception/config/cameras.yaml > ~/p1_logs/cameras_walk_cells_provisional.yaml
    grep -n transport ~/p1_logs/cameras_walk_cells_provisional.yaml
    ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 \
      LITE3_BAG_WALK_CELLS=$HOME/bags/walk_cells_provisional_20261117 \
      LITE3_BAG_CAMERAS_YAML=$HOME/p1_logs/cameras_walk_cells_provisional.yaml \
      python3 -m pytest -s src/perception/lite3_perception/test/test_bag_rates.py 2>&1 | tee ~/p1_logs/g3_bag_rates.txt
    ```

    For **variant B**:

    ```bash
    ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 \
      LITE3_BAG_WALK_CELLS=$HOME/bags/walk_cells_provisional_20261117 \
      python3 -m pytest -s src/perception/lite3_perception/test/test_bag_rates.py 2>&1 | tee ~/p1_logs/g3_bag_rates.txt
    ```

    The test prints one line per camera with the achieved rate and the percentage of its target; every camera needs at least 90%. Run on the NUC, G3 also shows whether it keeps up without SLAM and Nav2; H2 measures it with them.

17. **N1**, once G3 has run and does not need re-running, delete the NUC's copy. The workstation still has the bag, so a re-run only needs step 13 again.

    ```bash
    rm -rf ~/bags/walk_cells_provisional_20261117
    df -h ~
    ```

#### Session 4: workstation (your computer on RI_network)

18. **W1**, copy the NUC's logs to the workstation, so you can download them from there. They land in `~/p1_logs_nuc/` next to the workstation's own `~/p1_logs/`.

    ```bash
    NUC=user@<address that worked in step 7>
    scp -r $NUC:p1_logs ~/p1_logs_nuc
    ls ~/p1_logs_nuc ~/p1_logs
    ```

**Report back**, downloaded from the workstation:

- `~/p1_logs_nuc/g3_bag_rates.txt`, `rec_compressed_check.txt` and `side_cameras.log`;
- `~/p1_logs/rec_bag_rates.txt`;
- which variant you used.

## Risks and open questions

Q1-Q6 are resolved (see Decisions above); the original text is kept for the record.

- **Q1. Runtime: OpenVINO runtime directly, or the Ultralytics Python API?** Spec 7 says to start with Ultralytics and fall back to OpenVINO with our own letterbox and NMS if RAM is tight. I recommend going straight to the fallback on the robot:
  - Ultralytics needs PyTorch (several hundred MB of RAM and about 1-2 GB of disk).
  - Its pip install may upgrade numpy in `~/.local`, which every ROS Python process would then pick up. That is the same problem that ruled out pip OpenCV.
  - The P1 gate already asks for pytest on our own pre/post-processing in `core/`.

  Ultralytics stays in a dev-machine venv for export and the G7 parity check only. If you agree, I will update spec 7.
- **Q2. Weights storage and transfer** (TODO in spec 3). Proposal:
  - Exported directories stay in the gitignored `models/`, reproducible from `tools/export_detector.py`.
  - `tools/models.yaml` (committed) holds the export command and sha256 sums.
  - Copy the directory to the robot with `scp` or `rsync` into the same path, then check the sums.
  - A team drive copy can be added for P8 weights, which cannot be regenerated.
- **Q3. Behaviour with no model.** Proposal: the detector exits with FATAL, so a missing model is never silent at a run. The consequence is that the P0 launch test (six nodes alive) and `colcon test` need the exported model on every dev machine. The alternative, staying alive and raising an alert, risks a run with no detector.
- **Q4. `walk_cells` bag for G3.** It needs the side cameras mounted and the robot walking through cells with props, and no such bag exists yet, so P1 cannot pass its gate until it is recorded. When can it be recorded? If cells and props are not ready, a shorter walking bag with all three cameras could be accepted instead, but that would change the gate and needs your approval and a history entry.
- **Q5. Installs that need your approval:**
  - on the dev machine, a venv outside the workspace (e.g. `~/venvs/lite3-export`) with `ultralytics` and CPU `torch`;
  - `python3 -m pip install --user -r requirements.txt` for `openvino` on the dev machine and the robot;
  - `rosdep install` for `v4l2_camera` on the robot (and on the dev machine, for G5 to resolve the package; G5 itself does not run it).
- **Q6. Debug image transport.** Spec 4 defines `/perception/debug/<camera>/image` as `sensor_msgs/Image`. The plan keeps that topic and adds a JPEG `<topic>/compressed` next to it, since raw 1280 x 720 frames over Wi-Fi are too heavy for H3. Is that acceptable? It is a section-internal debug topic.
- **Risks:**
  - H2 runs against the course package `lite3_launcher` instead of mission_nav's stack (Anton, 2026-11-18). Its SLAM is lighter (no scan matching), it adds Fast-LIO, and no Nav2 goal is sent, so the controller is idle. H2 is re-run on mission_nav's stack once it runs.
  - Front-camera JPEG decoding costs about 5 ms per frame (estimate).
  - Detection quality on 110 deg side images at 416 may be low for distant survivors. This is recorded in H3 and addressed in P8.
  - `side_cameras.launch.py` is not yet included in `lite3_bringup`, so for H2 it is started separately.
