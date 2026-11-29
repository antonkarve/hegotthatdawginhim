# Architecture

## 1. Hardware

| Part | What perception uses it for |
|---|---|
| Orbbec colour camera, front, pitched about 20 deg down | Detector at 10 Hz; QR scan at 1 Hz; VLM frames. 1280 x 720, 85.7 deg horizontal field of view |
| Two USB global-shutter cameras (DECXIN, OmniVision OG05B10), left and right | Detector at 3 Hz each; QR scan at 3 Hz each; VLM frames. 1280 x 720, about 96 deg after calibration. Added by the team; driven by perception |
| Livox lidar (`/livox/points`, about 10 Hz, mounted at the front of the body) | Placing every detection in 3D |
| IMU (`/imu/data`) | Picking the least blurred frame for VLM requests |
| ASUS NUC 13 Pro VM, 6 GB RAM, no GPU | Runs both stacks (navigation and perception) |
| Workstation on the course network | Runs the detector alone in competition runs, to free the NUC |
| Laptop | The operator dashboard |

The side cameras' wide fields of view matter: QR codes and survivors hang on the walls of rooms, which a camera facing forward only sees at a glancing angle.

## 2. Packages

```
src/perception/
  lite3_perception/             the stack (ament_python)
    lite3_perception/nodes/     thin ROS 2 wrappers, one per node
    lite3_perception/core/      ROS-free logic: geometry, fusion, cells, votes, tasks, VLM clients, scoring
    config/                     every threshold, rate, topic and path as a parameter
    launch/                     perception.launch.py (robot), _workstation, _bag (replay), side_cameras
    models/                     exported OpenVINO detectors with checksums (tools/models.yaml)
    tools/                      calibration, dataset, training, evaluation, replay and bring-up scripts
    test/                       unit, node, launch and bag-replay tests
  lite3_perception_interfaces/  perception-internal message types
  lite3_dashboard/              the operator dashboard (laptop only)
```

**Rule: logic lives in `core/`, nodes only convert messages.** `core/` imports nothing from ROS, so geometry, voting and task rules are tested with plain `pytest` on synthetic inputs, and the offline tools (dataset building, evaluation, replay analysis, the demo video) reuse exactly the code that runs on the robot.

**Rule: every number is a parameter.** Rates, thresholds, weights, topic names and model paths are in `config/*.yaml`. Competition data (vocabularies, task targets, server URLs, group ID) is only in `competition.yaml`, so changing a task is a YAML edit.

## 3. Data flow

```mermaid
flowchart LR
  subgraph Sensors
    F[front camera]
    L[left camera]
    R[right camera]
    LI[Livox lidar]
    TF[TF: SLAM pose]
  end
  F & L & R --> DET[detector<br/>YOLO11n, OpenVINO]
  F & L & R --> QR[qr_reader<br/>zxing-cpp]
  DET -- boxes --> FUS[lidar_fusion]
  DET -- qr_code boxes --> QR
  QR -- decodes as boxes --> FUS
  LI & TF --> FUS
  FUS -- located detections --> REP[reporter<br/>cell map, tasks]
  QR -- text --> REP
  F & L & R -- frame buffers --> REP
  REP -- cell mosaics,<br/>per-frame images --> SQ[scene_query]
  SQ <--> VLM1[(course VLM)]
  SQ <--> VLM2[(cloud VLM)]
  SQ -- cell answers --> REP
  SQ -- VLM boxes --> FUS
  REP -- M01-M05 --> SC[scoring_client] --> SRV[(scoring server)]
  REP -- hints, attention --> MN[mission_nav]
  MN -- mission state --> REP
```

Two evidence paths fill one per-cell map:

1. **Local, always on.** The detector finds survivors, QR codes, curtains, stairs and terrain; lidar fusion places them; the QR reader decodes codes by itself (it does not need the detector) and its decodes are placed too.
2. **VLM.** Once a second, each camera's best frame goes to the VLM, which boxes scene props, hazard signs and printed people and names the scene each suggests; those boxes are placed by the same lidar fusion. When the robot passes a cell, a mosaic of that cell's open views is also sent for a whole-cell answer.

The reporter turns the cell map into answers for the five tasks, and into hints and attention requests for navigation.

## 4. Nodes

| Node | Job | Design points |
|---|---|---|
| `detector` | Five-class detection on three cameras | One pending frame per camera, newest wins; inference on a worker thread, never the executor; per-camera rates gated on image stamps, so live and replay behave the same; front camera takes over a lost side camera's frame budget; side rates drop to 1 Hz on stairs and terrain to give navigation CPU |
| `lidar_fusion` | Arena position, range and cell for every box | Waits for the scan after the image and the TF at the image stamp, never blocks; per-class rules (height check for survivors, floor ray for terrain, floor point for stairs, wall fallback in the lidar's blind zone) |
| `qr_reader` | Find and decode QR codes | Full-frame scan on every camera, plus upscaled crops of detector boxes for small codes; frames matched to detections by stamp; decodes published as boxes so lidar fusion places them |
| `scene_query` | The only VLM client | One worker and queue per backend, circuit breakers, timeouts and one retry; replies validated against the vocabularies; a `replay` mode answers from recorded replies for tests |
| `reporter` | Decisions | Cell map, scene resolution, task candidates and submission rules, hints, attention requests, debug display; frame ring buffers for VLM mosaics |
| `scoring_client` | Transport to the scoring server | One request in flight, latest payload per task, retries with backoff, never resends an accepted payload, `dry_run` by default in tests |
| `side_camera_supervisor` | Runs and restarts the two side-camera drivers | Watches each side's `camera_info`, restarts a silent driver with backoff, alerts on every change |
| `static_frames` | Side-camera mount frames | From `calibration/extrinsics.yaml` (perception owns these frames) |
| `image_relay` | Compressed, rate-gated frames for a remote detector | Only in workstation mode; sends exactly the frames the detector would process |

## 5. Compute placement

The detector is the largest load (about 1.5 cores of the 3 that perception used at first). With navigation, SLAM and perception together, the NUC reached a load average of 18 in an integration run on 25 Nov, so the detector was moved off it:

| Mode | Detector | Everything else |
|---|---|---|
| `compute:=onboard` | NUC | NUC |
| `compute:=workstation` (competition) | workstation, on the course network | NUC, plus `image_relay` |

Only the detector moves. Lidar fusion, the QR reader and the reporter need the lidar cloud, full-resolution frames or frame buffers, which are too large for Wi-Fi. The relay sends only the frames the detector will process, as JPEG (about 1.3 MB/s in all, against about 55 MB/s per raw side camera). Detections carry their image stamps, so a late detection is still matched with the right scan, frame and pose. The two machines must run the same commit: the detector publishes its commit and the relay raises an alert on a mismatch, and the bring-up script refuses to start if they differ.

Fallback ladder, cheapest first: onboard FP32, onboard INT8 (half the inference time), workstation.

## 6. Interfaces with the other sections

The contract is `docs/SPEC.md` section 7, changed only by agreement of all three owners. What perception publishes and reads:

| Topic | Direction | Content |
|---|---|---|
| `/perception/hints` | to mission_nav | Curtain (the boundary between two cells), stairs and terrain (the cell), final-cell tape (the measured midpoint); stable `hint_id` per physical feature, stamped with the camera frame's time |
| `/perception/attention` | to mission_nav | APPROACH (a QR code too small to read) and SECOND_VIEW (a cell with evidence but no scene, or a side a lost camera never saw), with a target cell, optional point, priority and expiry |
| `/reports`, `/reports/markers` | to the display | One report per task with its current answer and status |
| `/perception/alerts` | to the operator | Rejections, circuit-breaker changes, lost cameras, commit mismatch |
| `/mission/state` | from mission_nav | Exploring, on stairs, on terrain, pushing a curtain, finishing, ... |
| `/mission/start` | from mission_nav | The run's start (GO), which opens the reporting gate |
| `/map`, TF `map -> arena -> base_link` | from mission_nav | Arena frame and pose; the occupancy grid for the open-view check and the blind-zone fallback |

Perception never commands motion. Mission_nav decides whether to act on a hint or a request.

## 7. Reliability rules applied everywhere

- No node ever blocks its executor on I/O. HTTP calls, inference and decoding run on worker threads.
- Every network call has a timeout and a defined fallback (spec section 12.4, 13.3).
- Frames and boxes are matched by header stamp, never by arrival order, so the same code works on the robot, with a remote detector and in bag replay.
- Frames are dropped, never queued: one slot per camera, newest wins.
- A camera that goes silent is detected per camera; the other cameras keep working and the front camera takes over its frame budget.
- Reporting is gated: nothing is collected before GO, or while the operator has switched reporting off (for example while the robot is carried), so people handling the robot never become survivors.
