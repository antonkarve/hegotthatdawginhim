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
     - `output_encoding: rgb8`. The choice against `yuv422_yuy2` is made after the H1 CPU measurement.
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
   - **Worker.** One worker thread takes the oldest-stamped full slot, decodes the image, runs inference and publishes. Inference never runs on the executor thread. OpenVINO releases the GIL during inference (UNVERIFIED; measured in H2).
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
- `src/perception/lite3_perception/launch/side_cameras.launch.py` (new); `perception{,_bag}.launch.py` (`publish_debug_image` and `cameras_path` arguments)
- `src/perception/lite3_perception/lite3_perception/core/{side_cameras,images,detection,openvino_model,rate_stats,proc_stats}.py` (new)
- `src/perception/lite3_perception/lite3_perception/nodes/detector_node.py`
- `src/perception/lite3_perception/tools/{export_detector.py, check_parity.py, requirements-export.txt, models.yaml, topic_rate.py, proc_monitor.py}` (new)
- `src/perception/lite3_perception/test/{test_side_cameras_launch, test_images, test_detection, test_rate_stats, test_detector_node, test_bag_rates, test_model_fixture}.py` (new)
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
| H2 | HUMAN | On the NUC with SLAM and Nav2 running | Front >= 8 Hz, sides >= 2 Hz, perception RAM < 1.5 GB (target); CPU and RAM recorded |
| H3 | HUMAN | Debug images in `rqt_image_view` with printed survivors | Owner judges detections usable; misses recorded |

AUTO tests run with `ROS_LOCALHOST_ONLY=1` and a domain other than 9.

### HUMAN procedures (outline; finalised with the commit hash at gate time)

- **H1 (after tasks 1-2).**
  - Setup: robot, branch pulled and built, `rosdep install` for `v4l2_camera` already done, `ROS_DOMAIN_ID=9`.
  - Steps:
    1. Run `ros2 launch lite3_perception side_cameras.launch.py`.
    2. Check the side mapping by covering one lens and viewing each topic. Swap the devices with the launch arguments if the sides are wrong.
    3. Check the frame IDs: `ros2 topic echo --once /cam_left/image_raw --field header`.
    4. Run `tools/topic_rate.py` on each topic for 60 s.
    5. Run `tools/proc_monitor.py v4l2_camera_node` with both cameras running.
    6. Repeat steps 4 and 5 with `output_encoding: yuv422_yuy2`.
    7. If time allows, try `pixel_format: MJPG` once.
  - Record:
    - which port is on which side;
    - rates and maximum gaps;
    - CPU per encoding;
    - whether MJPG works;
    - whether `/cam_*/image_raw/compressed` exists;
    - the driver's log line about the missing calibration file.
- **H2 (after task 8).**
  - Setup: Luke's SLAM and Nav2 running on the NUC; `perception.launch.py` with the detector and the side cameras running.
  - Steps:
    1. Run `topic_rate.py` on `/perception/detections/{front,left,right}` for 120 s.
    2. In parallel, run `proc_monitor.py` on all perception processes and on the SLAM and Nav2 processes.
  - Record: the rates, perception RSS (total and per node), CPU, and whether SLAM or Nav2 rates dropped. Repeat with `num_threads` 1, 2 and 4, and with INT8 if it was exported.
- **H3 (after task 8).**
  - Setup: `publish_debug_image:=true`; printed survivors placed at 0.5-3 m, and people standing behind a low wall.
  - Steps: view `/perception/debug/<camera>/image/compressed` in `rqt_image_view` on the laptop.
  - Record: screenshots, missed survivors and false detections per camera. People behind the wall are expected to be detected; they are filtered in P2.

## Facts to verify

- Robot: `pip` and internet available (UNVERIFIED, shared with P3); `v4l2_camera` installed in the container through `rosdep`.
- `openvino` Python runtime works with system numpy 1.21.5 and does not upgrade it (task 4).
- Ultralytics imports PyTorch even for OpenVINO inference (spec 7, UNVERIFIED). The task 3 venv answers it; if confirmed, update the spec.
- The output layout of the YOLO11 OpenVINO export at 416 is (1, 84, 3549), with no objectness (task 3; checked against `metadata.yaml` and G7).
- `v4l2_camera` behaviour with a missing `camera_info_url` file; MJPG decoding; whether a `compressed` transport is published (H1).
- The robot publishes `/camera/color/image_raw/compressed` live, not only in the bag. This needs the `image_transport` compressed plugin on the robot (UNVERIFIED). If it is missing, the front camera uses `transport: raw` on the robot.
- OpenVINO releases the GIL during inference, so image callbacks keep running (H2).
- Integrated GPU from the VM (`device: GPU`): out of scope, still UNVERIFIED.

## Decisions (Anton, 2026-11-17)

- Q1: build on the OpenVINO runtime directly. Ultralytics is used only in the dev-machine export venv (export and the G7 parity check).
- Q2: weights handled as proposed: gitignored `models/`, `tools/models.yaml` with the export command and sha256 sums, `rsync` to the robot.
- Q3: the detector exits with FATAL when the model is missing or cannot be loaded.
- Q4: a walking bag can be recorded today with the cameras not yet in their confirmed positions. It is enough for G3, which measures rates, not positions. It is named `walk_cells_provisional_20261117`. It does not replace the `walk_cells` bag P2 and P6 need, which is recorded after the mounts are fixed and calibrated.
- Q5: all installs approved: the export venv, `pip install --user` of OpenVINO on the dev machine and the robot, and `rosdep install` for `v4l2_camera`.
- Q6: the debug image is also published as JPEG on `<topic>/compressed`.

### Recording `walk_cells_provisional_20261117`

- **Cameras:** the left camera must physically face left and the right camera right. Exact mounts do not matter for P1.
- **Topics:**
  - `/camera/color/image_raw/compressed`, `/camera/color/camera_info`;
  - the side images and their `camera_info`;
  - `/livox/points`, `/imu/data`, `/tf`, `/tf_static`;
  - `/mission/state` if it is published.
- **Disk:** raw side images at 1280 x 720 rgb8 and about 30 Hz come to about 166 MB/s for both cameras, which would fill the robot's roughly 18 GB of free disk in under 2 minutes. In order of preference:
  1. Record `/cam_*/image_raw/compressed` if `v4l2_camera` publishes it. For replay, set the side `transport: compressed` in a bag-only override.
  2. Otherwise use `output_encoding: yuv422_yuy2` (2 bytes per pixel) and keep the bag short (about 60-90 s).
  3. Or use `image_size: [640, 480]` for the recording.

  G3 only needs each source to run well above its detector rate: 10 Hz front, 3 Hz sides.
- **Record:** `ros2 bag record -s mcap -o walk_cells_provisional_20261117 <topics>`, then `ros2 bag info` to check the message counts per camera.
- **Content:** walk past the printed survivors, QR codes and props, so the bag also serves H3 and the P3 fixtures.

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
  - H2 depends on Luke's SLAM and Nav2 being runnable on the NUC.
  - Front-camera JPEG decoding costs about 5 ms per frame (estimate).
  - Detection quality on 110 deg side images at 416 may be low for distant survivors. This is recorded in H3 and addressed in P8.
  - `side_cameras.launch.py` is not yet included in `lite3_bringup`, so for H2 it is started separately.
