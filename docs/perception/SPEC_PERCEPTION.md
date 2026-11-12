# Perception Section Specification

Owner: Anton. Scope: everything under `src/perception/` and `docs/perception/`.

Read `docs/SPEC.md` first. It holds the challenge summary, constraints, frames and the interface contract with mission_nav (its section 7). This file never redefines that contract; where they disagree, `docs/SPEC.md` wins.

Markers: `TODO(perception)` is an open item in this section. `UNVERIFIED` is a fact not yet checked on hardware or in official documentation; check it before building on it, and update this file when it is checked.

---

## 1. Responsibilities

In scope:

- Detecting survivors (printed pictures of people), QR codes, toy furniture, curtains, stairs and uneven terrain in the front and side cameras.
- Locating detections in the `map` frame using the lidar.
- Deciding when to query the scene-understanding (VLM) server, running the queries and validating the answers.
- Decoding QR codes, linking them to survivors and handling the clues they carry.
- Cross-checking, de-duplicating and publishing reports (`/reports`, `/reports/markers`).
- Publishing navigation hints (`/perception/hints`) and movement requests (`/perception/attention`).
- Camera intrinsic calibration, camera-lidar extrinsic calibration and the camera frames in the shared URDF.

Out of scope (mission_nav): SLAM, exploration, path planning, motion, stairs and curtain behaviours, deciding whether to act on a request.

---

## 2. Pipeline

```
 /camera/color/image_raw ─┐
 /left_camera/image_raw  ─┼─> detector ──> /perception/detections/<camera> (Detection2DArray)
 /right_camera/image_raw ─┘                    │
                                                v
 /livox/lidar (or fast_lio cloud), TF ──> lidar_fusion ──> /perception/located (LocatedDetectionArray)
                                                │
 images ──> qr_reader ──> /perception/qr        │
                │                               v
                └──────────────────────────> reporter <── /mission/state
                                             │   ^
                         SceneQuery goals    v   │ results
                                          scene_query ──HTTP──> VLM server
                                             
 reporter ──> /reports, /reports/markers, /perception/hints, /perception/attention
```

Stages, per candidate:

1. **Detect.** YOLO on the front camera at about 10 Hz and the side cameras at 2-5 Hz.
2. **Locate.** Each detection gets a `map` position from the lidar points inside its box, a facing direction, and (for survivors) the height of the box top.
3. **Trigger.** A detection seen in several consecutive frames, and not near anything already reported, becomes a candidate worth a VLM query.
4. **Capture.** No stop: pick the sharpest recent frame from the camera that saw it and resize it to fit 1024 x 768.
5. **Query.** `scene_query` sends the frame and the mission prompt; the JSON reply is validated.
6. **Cross-check.** A report needs agreement between the VLM and the detector (section 8.3). If unsure, request a second view.
7. **Report.** Publish, record and draw the marker.

QR codes skip the VLM: they are decoded with OpenCV once close enough, and each one creates or updates a survivor report.

---

## 3. Packages and code layout

```
src/perception/
  CLAUDE.md
  lite3_perception/                 ament_python
    package.xml  setup.py  setup.cfg  resource/
    requirements.txt                pip dependencies (pinned)
    lite3_perception/
      nodes/                        thin ROS 2 wrappers, one file per node
        detector_node.py
        lidar_fusion_node.py
        qr_reader_node.py
        scene_query_node.py
        reporter_node.py
      core/                         ROS-free logic, unit-tested with pytest
        projection.py               lidar-to-image projection, ray casting
        geometry.py                 facing directions, distances, height check
        tracking.py                 candidate persistence and association
        triggers.py                 when to query, when to request movement
        qr_linking.py               QR-survivor linking, pending codes, covering views
        clues.py                    clue parsing and clue store
        dedupe.py                   spatial de-duplication
        frame_store.py              per-camera ring buffers, sharpness, per-room best frames
        vlm_client.py               HTTP client, resize, retries
        validation.py               VLM reply schema validation
    config/
      perception.yaml               node parameters
      cameras.yaml                  camera names, topics, rates, FOVs
      classes.yaml                  model class -> our class mapping
      prompts.yaml                  prompt templates keyed by task id
    launch/
      perception.launch.py          all perception nodes
      perception_bag.launch.py      same, with use_sim_time for bag replay
    models/                         weights; gitignored
    tools/                          dataset, labelling and training scripts (workstation)
    test/
  lite3_perception_interfaces/      ament_cmake; perception-internal types
    msg/LocatedDetection.msg
    msg/LocatedDetectionArray.msg
    msg/QrDecode.msg
    action/SceneQuery.action
```

Rules:

- **Logic goes in `core/`, not in nodes.** `core/` imports nothing from `rclpy` or ROS message packages, so it is testable with plain `pytest`. Nodes convert messages to plain Python types, call `core/`, and convert back.
- **Every number is a parameter** in `config/`. Defaults below are starting values to tune.
- **Weights are not committed.** `models/` is gitignored; the model path is a parameter. TODO(perception): decide where weights are stored and how they reach the robot.

---

## 4. Internal interfaces

These live in `lite3_perception_interfaces` and may change without involving mission_nav. Log changes in `docs/perception/HISTORY_PERCEPTION.md`.

`LocatedDetection.msg`:

```
std_msgs/Header header              # frame_id "map"; stamp = image stamp
string camera                       # front | left | right
string class_name                   # our class (classes.yaml), not the model's
float32 score
vision_msgs/BoundingBox2D bbox      # pixels, in the source image
bool has_position
geometry_msgs/Point position        # map
geometry_msgs/Vector3 facing        # unit, horizontal: from target towards the camera, map frame
float32 range_m                     # horizontal distance camera -> target
float32 top_height_m                # height of box top above floor; NaN if not computed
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

`SceneQuery.action`:

```
# Goal
string camera
sensor_msgs/CompressedImage image   # already selected; scene_query resizes it
string[] task_ids                   # tasks from mission.yaml to evaluate
string[] clue_ids
string[] clue_texts                 # raw decoded QR text of active clues
---
# Result
bool success
string error                        # empty on success
string scene_description
string room_type                    # from mission.yaml room_types, or "unknown"
bool relevant_to_mission
string[] relevant_task_ids
string[] evidence
float32 confidence
string hazard_symbol                # from mission.yaml hazard_symbols, or "none"
bool printed_person_visible         # survivor confirmation
string[] clue_ids_checked
bool[] clue_satisfied
string[] clue_evidence
string[] clue_image_position        # left | centre | right | none
string raw_json
---
# Feedback
string stage                        # queued | sending | waiting | parsing
```

Topics inside the section:

| Topic / action | Type | From | To |
|---|---|---|---|
| `/perception/detections/<camera>` | `vision_msgs/Detection2DArray` | detector | lidar_fusion, qr_reader |
| `/perception/located` | `LocatedDetectionArray` | lidar_fusion | reporter |
| `/perception/qr` | `QrDecode` | qr_reader | reporter |
| `/perception/scene_query` | `SceneQuery` action | reporter (client) | scene_query (server) |
| `/perception/debug/rejected` | `LocatedDetectionArray` | lidar_fusion | debugging only |
| `/perception/debug/<camera>/image` | `sensor_msgs/Image` | detector (if enabled) | debugging only |

Contract topics (`/reports`, `/reports/markers`, `/perception/hints`, `/perception/attention`, `/mission/state`) are defined in `docs/SPEC.md` section 7.

---

## 5. Cameras

Configured in `config/cameras.yaml`; drivers are launched from `lite3_bringup`.

| Name | Driver | Image topic | Info topic | Optical frame | HFOV | Detector rate |
|---|---|---|---|---|---|---|
| front | `orbbec_camera` | `/camera/color/image_raw` (recorded as `/compressed` only) | `/camera/color/camera_info` | `camera_color_optical_frame` (verified, bag 2026-11-11) | 90 deg (team figure; `camera_info` at 640 x 480 implies about 70 deg, UNVERIFIED) | 10 Hz |
| left | TODO(perception): `usb_cam` or `v4l2_camera` | `/left_camera/image_raw` | `/left_camera/camera_info` | `left_camera_optical_frame` | 110 deg | 2-5 Hz |
| right | as left | `/right_camera/image_raw` | `/right_camera/camera_info` | `right_camera_optical_frame` | 110 deg | 2-5 Hz |

- Side-camera models, drivers, resolution and exposure: TODO(perception).
- Subscribe through `image_transport` with compressed images where available, so the detector can move to the workstation unchanged.
- Fix exposure and white balance for the arena lighting; test at the time of day of the run (glare on printed graphics is a known risk).

---

## 6. Node specifications

### 6.1 detector

- **Purpose:** closed-set object detection on all three cameras.
- **Subscribes:** camera images per `cameras.yaml`; `/mission/state`.
- **Publishes:** `/perception/detections/<camera>` (`vision_msgs/Detection2DArray`, class ids are our class names).
- **Behaviour:** each camera is processed at its own rate (drop frames, never queue them). Detections below `score_threshold` are dropped. Model classes are mapped to our classes via `classes.yaml`; unmapped classes are dropped.
- **Mission state:** on `ON_STAIRS` and `ON_TERRAIN`, side cameras drop to `side_rate_reduced_hz` (default 1 Hz) to free CPU for navigation.
- **Parameters:** `model_path`, `device` (`CPU`), `imgsz` (416), `score_threshold` (0.35), per-camera rates, `side_rate_reduced_hz`, `publish_debug_image` (false; when true, publishes annotated images on `/perception/debug/<camera>/image`).
- **Runtime:** see section 7.

### 6.2 lidar_fusion

- **Purpose:** give each detection a `map` position, facing direction, range and (survivors) top height.
- **Subscribes:** `/perception/detections/<camera>`, camera `camera_info`, the lidar cloud, TF.
- **Publishes:** `/perception/located`, `/perception/debug/rejected`.
- **Algorithm:** section 9.
- **Built in-house**, using `ultralytics_ros`'s `tracker_with_cloud_node` as a reference only. Reason: we need three cameras, survivor height filtering and facing directions, which would mean modifying that package as much as writing ours.
- **Parameters:** `cloud_topic`, `cloud_accumulation_s` (0.3), `box_shrink` (0.1), `cluster_tolerance_m` (0.1), `min_cluster_points` (5), `survivor_max_top_height_m` (0.6), `floor_reference` (`base_link` plus `base_link_height_m`).

### 6.3 qr_reader

- **Purpose:** decode QR codes.
- **Subscribes:** `/perception/detections/<camera>`, camera images.
- **Publishes:** `/perception/qr`.
- **Behaviour:** when a detection of class `qr_code` arrives, crop the box (with margin) from the matching image and decode with OpenCV `QRCodeDetector`. If the crop fails, try the full frame once. Publish each successful decode; repeated decodes of the same text are allowed (the reporter de-duplicates).
- **Parameters:** `crop_margin` (0.2), `min_box_px` (40; below this the code is too small and the reporter may request APPROACH).

### 6.4 scene_query

- **Purpose:** the only client of the VLM server. One query in flight at a time.
- **Serves:** `/perception/scene_query` (`SceneQuery` action).
- **Behaviour:**
  1. Queue goals; serve them one at a time, highest priority first (live queries above background re-queries).
  2. Resize the image to fit within 1024 x 768, keeping aspect ratio.
  3. Build the prompt from `prompts.yaml` and the mission YAML: task texts, the fixed `room_types` and `hazard_symbols` lists, and a `clue_checks` section for any clues in the goal.
  4. POST to the server with a timeout; on timeout or HTTP error, retry once; then return `success=false`.
  5. Parse the `result` field with `json.loads`; validate against the schema (section 10). Anything missing, out of list or unparseable is `success=false` with `error` set.
  6. Run HTTP calls off the executor thread so the node stays responsive and goals can be cancelled.
- **Health:** call `GET /health` at startup and every `health_period_s`; while unhealthy, reject goals immediately with `error="server_unavailable"` so the reporter can store frames for later.
- **Parameters:** `server_url`, `group_id` (TODO(perception): from the lab handout), `timeout_s` (8), `retries` (1), `health_period_s` (10).

### 6.5 reporter

- **Purpose:** the decision-maker of the section. Holds all perception state.
- **Subscribes:** `/perception/located`, `/perception/qr`, camera images (for the frame store), `/imu/data` (for frame sharpness), `/mission/state`.
- **Publishes:** `/reports`, `/reports/markers`, `/perception/hints`, `/perception/attention`.
- **Action client:** `/perception/scene_query`.
- **Logic:** section 8.
- **Records** every published report to a log file in addition to the bag recording, so reports survive a crash.

---

## 7. Detector model

### Classes

| Our class | Meaning | Used for |
|---|---|---|
| `survivor` | printed picture of a person | survivor reports (with VLM confirmation) |
| `qr_code` | printed QR code | steering qr_reader and APPROACH requests |
| `toy_furniture` | miniature furniture prop | room-type query trigger |
| `curtain` | hanging curtain | hint to mission_nav |
| `stairs` | staircase | hint to mission_nav |
| `uneven_terrain` | rubble-like cell | hint to mission_nav |

### Weights, in order

1. **Pretrained first.** COCO-pretrained YOLO11: `person` maps to `survivor`; `bed`, `couch`, `chair`, `dining table`, `tv`, `toilet`, `sink`, `refrigerator`, `oven`, `microwave` map to `toy_furniture`. COCO has no curtain, stairs, terrain or QR classes. Ultralytics' Open Images V7 models include Curtain and Stairs, but YOLOv8n-oiv7 is listed at 18.4 mAP and about 142 ms per image on CPU with ONNX, so use it only as a comparison.
2. **Fine-tune our own model on the six classes.** Photos of our printed props, toy furniture and curtains, plus practice-arena photos from 23 Nov. Auto-label on the workstation with an open-vocabulary detector (YOLO-World or Grounding DINO), check every label by hand, then train YOLO11n (or YOLO11s if the CPU budget allows). Scripts live in `tools/`.

Open-vocabulary models stay off the robot: slower on CPU, and not needed once fine-tuned.

### Runtime

- Export to OpenVINO at the input size used (`yolo export model=... format=openvino imgsz=416`); try INT8 export.
- Start with the Ultralytics Python API loading the OpenVINO export (fastest to a working node). It likely pulls in PyTorch even for OpenVINO inference (UNVERIFIED); if RAM is tight, switch to the OpenVINO runtime directly with our own letterbox and NMS in `core/`.
- Benchmark on the NUC **with SLAM and Nav2 running**. Targets: front camera 10 Hz; side cameras at least 2 Hz; perception total RAM under about 1.5 GB (target, to be measured). Three cameras at 10 Hz each is probably beyond the CPU.
- Emergency fallback: run the detector on the workstation (same node, `device` and topics unchanged). Depends on RI_network.

---

## 8. Reporter logic

### 8.1 Candidates and triggering

- Associate located detections over time by class and position (within `assoc_radius_m`, 0.5) into candidates.
- A candidate is **persistent** after `persist_frames` (3) detections within `persist_window_s` (2).
- A persistent candidate **triggers a VLM query** if it is of class `survivor` or `toy_furniture`, is not within `dedupe_radius_m` of an existing report of the matching kind, and has not been queried in the last `requery_cooldown_s` (10).
- Navigation classes (`curtain`, `stairs`, `uneven_terrain`) never trigger queries; they become hints (8.7).
- No triggering while mission state is `ON_STAIRS`, `ON_TERRAIN` or `PUSHING_CURTAIN`: frames are unusable while the body pitches.

### 8.2 Frame capture

- Keep a ring buffer of the last `frame_buffer_s` (2) of compressed images per camera, with the IMU angular rate at each image's stamp.
- For a query, choose the frame from the triggering camera with the lowest angular rate in which the candidate's box is visible; break ties by Laplacian variance. No pause is needed: the side cameras are global-shutter and the front camera gave usable images on the move in team tests.
- Stop for a second look only when the VLM is unsure (SECOND_VIEW, 8.6).

### 8.3 Cross-check and reporting rules (rule 13)

| Kind | Report when | Position |
|---|---|---|
| Survivor | Persistent `survivor` candidate, `valid` (height check passed), and VLM `printed_person_visible` with confidence >= `survivor_vlm_min_conf` (0.6) | Candidate position |
| Room | VLM `room_type` in the list, confidence >= `room_vlm_min_conf` (0.6), and at least one located `toy_furniture` detection within `room_support_radius_m` (2) | Mean position of the supporting furniture detections |
| Hazard | VLM `hazard_symbol` in the given list, confidence >= `hazard_vlm_min_conf` (0.75) | Position of the triggering detection, else ray-cast fallback (9.4) |
| Mission object | VLM `relevant_to_mission` with a matching task id and non-empty evidence, confidence >= `object_vlm_min_conf` (0.6) | As hazard |
| QR | Successful decode (self-verifying) | Located `qr_code` detection matched to the decode (same camera, stamp and overlapping box) |

- If the VLM is unavailable (`server_unavailable`, timeout), store the frame, its candidate and map pose, and re-query when the server is back. A survivor is reported on detector evidence alone only if `allow_detector_only_survivor` is true (default false; revisit after arena testing).
- If the VLM disagrees with the detector, do not report; if its confidence is between `unsure_low` (0.4) and the threshold, send SECOND_VIEW once per candidate.

### 8.4 De-duplication

- A new finding within `dedupe_radius_m` of an existing report of the same kind updates that report (same `id`, new position or confidence) instead of creating another. Defaults: 1 m for survivors, QR, hazards, objects; 2 m for rooms.
- Survivor and QR de-duplication also require matching facing direction (8.5), so prints on opposite sides of a thin wall stay separate.

### 8.5 QR codes and survivors

Every QR code accompanies a survivor (team reading of booklet p. 5), but some survivors have no QR code. QR (5 points) and survivor (10 points) are separate scored items.

Linking rule: a QR code and a survivor are linked when their map positions are within `link_radius_m` (0.75-1, default 1.0) **and** their facing directions are within `link_max_angle_deg` (60). Facing is the horizontal unit vector from the print towards the camera that saw it, so prints on opposite walls of a corridor (directions about 180 deg apart) are never linked.

| Situation | Action |
|---|---|
| Survivor detected | Report immediately with a new survivor id |
| QR decoded, survivor within link rule | Report QR with `linked_id` = nearest such survivor |
| QR decoded, no survivor within link rule | Hold the QR as pending |
| Pending QR, survivor then detected within link rule | Report the survivor (new id, own position) and the QR linked to it |
| Pending QR, area covered, still no survivor | Create a survivor id at the QR position; report the QR linked to it |
| Survivor later detected near a QR-created survivor (link rule) | Update that survivor id's position |

**Covering views** decide when the area around a pending QR has been looked at:

- A covering view is a frame where the QR position projects into the middle half of the image horizontally and the camera is at least `cover_min_range_side_m` (0.7) from it for a side camera, or `cover_min_range_front_m` (1.0) for the front camera. At those ranges the frame spans at least 1 m either side of the code.
- Resolve a pending QR after `cover_views_required` (2) covering views from clearly different viewpoints (robot positions at least 0.5 m apart, or two different cameras) with no linkable survivor.
- Fallbacks: resolve after `pending_timeout_s` (60) once the robot has left the area, and resolve all pending codes when mission state becomes `FINISHING`.
- If the QR is too small to decode (box under `min_box_px`), send APPROACH with its position.

Open question for the coordinators: whether a QR-created survivor satisfies rule 13 (tracked in `docs/SPEC.md` section 10).

### 8.6 Clues

- **Parse only the room type** from decoded QR text: match it against the fixed `room_types` list in the mission YAML. Deterministic, instant, no VLM. Its only use is choosing which stored frames to re-query.
- **Active clues** (raw text plus clue id) are added to every scene query's `clue_checks`; the VLM judges whether each is satisfied and where the target sits in the image (left, centre, right). Lidar fusion turns that image position into map coordinates using the located detections in that image third, else the ray-cast fallback.
- **Guard against confirmation bias:** a clue-based finding needs the same standard as any report (8.3), including a supporting detection.
- **Late clues:** the frame store keeps the best `frames_per_room` (3) frames of each reported room with their map poses. A clue naming a room type re-queries that room type's stored frames (one or two queries, no movement). A clue with no recognisable room type re-queries every room's frames in the background, only when the query queue is idle.
- Remove a clue once satisfied. Watch whether long prompts slow the server.
- No navigation goals from clues: exploration enters every room (room-coverage agreement, `docs/SPEC.md` 7.3).

### 8.7 Hints

- Persistent `curtain`, `stairs` and `uneven_terrain` candidates are published on `/perception/hints` at up to `hint_rate_hz` (2) per candidate, with fresh stamps, so mission_nav can apply its freshness rule.
- Curtain hints need score >= `curtain_hint_min_score` (0.6).

### 8.8 Attention requests

- APPROACH: QR too small to decode. SECOND_VIEW: VLM unsure (8.3).
- Each request has a unique id, an expiry of `request_ttl_s` (45) and a priority (APPROACH above SECOND_VIEW).
- Cancel a request as soon as it is satisfied or no longer needed. Never resend an expired request for the same candidate more than once.

### 8.9 Mission state

| State | Perception behaviour |
|---|---|
| EXPLORING, APPROACHING | Normal |
| ON_STAIRS, ON_TERRAIN | Side cameras at reduced rate; no triggering; hints continue |
| PUSHING_CURTAIN | No triggering |
| FINISHING | Resolve all pending QR codes; flush stored queries if the server is up |
| UNKNOWN (or no message yet) | Normal |

### 8.10 Markers

One marker per report in `/reports/markers`: colour by kind, text label with id and label, updated in place when a report is updated.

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
5. Transform its centroid into `map`: `position`. `range_m` is the horizontal distance from the camera.
6. `facing` = horizontal unit vector from `position` to the camera position, in `map`.

Printed survivors on walls return wall points, which is the correct location to report.

### 9.3 Survivor height check

The arena walls are 0.35-0.5 m tall, so spectators, marshals and teammates outside the arena are visible and a person detector fires on them. Lidar position alone does not filter them: a person behind a wall may be placed *on* the wall, the nearest cluster in the box.

For every `survivor` detection:

1. Turn the top-centre pixel of the box into a ray (`projectPixelTo3dRay`).
2. Transform the ray into `map` with tf2 at the image stamp (the TF tree includes body pitch and roll).
3. Extend the ray until its horizontal distance equals `range_m`; its height there is the box-top height.
4. Subtract the floor height (from `base_link` and `base_link_height_m`; the `map` origin is not the floor, UNVERIFIED). If the result exceeds `survivor_max_top_height_m` (0.6), set `valid=false`, publish on the debug topic, and do not report.

Range is essential: angle alone cannot separate a far spectator from a near print. The remaining gap (a person far back, located on a wall in front of them) is caught by the VLM's printed-picture confirmation. A depth-consistency test is deferred; add it only if testing shows false survivors getting through.

### 9.4 Fallbacks

- **Ray-cast on the 2D map:** cast a ray from the camera through the box centre across the occupancy grid (TODO(mission_nav): map topic name) and take the first occupied cell. Good for prints on walls; wrong if something stands in front of the target.
- **Front depth camera:** for detections with no lidar points in the front camera, use the Orbbec depth inside the box.

### 9.5 Caveat

The Livox's vertical field of view and mount height leave a blind zone low and close to the robot, so a nearby 0.5 m prop may get no points. Exact field of view UNVERIFIED; measure it with props placed around the robot.

---

## 10. Scene understanding

### Server

From the Session 6 lab handout (`ROS_Lab_Session6.pdf`, not in this repo):

- `GET /health` returns status and the model name (gpt-6.1-terra).
- Images larger than 1024 x 768 are rejected with HTTP 413.
- One query at a time per group; about 3-4 s per query in the lab.
- The answer is a JSON string in the response's `result` field. Answers can vary between identical requests.
- Query endpoint path, request format and group id: TODO(perception): copy from the lab handout.

### Prompts

`config/prompts.yaml` holds one base template plus per-task fragments keyed by the task ids in the mission YAML. Templates are written and tested the evening the tasks are released. Every prompt asks for JSON only, with this schema:

```json
{
  "scene_description": "string",
  "room_type": "one of room_types, or unknown",
  "relevant_to_mission": true,
  "relevant_task_ids": ["task id"],
  "evidence": ["short observation"],
  "confidence": 0.0,
  "hazard_symbol": "one of hazard_symbols, or none",
  "printed_person_visible": false,
  "clue_checks": [
    {"clue_id": "string", "satisfied": false, "evidence": "string", "image_position": "left|centre|right|none"}
  ]
}
```

The prompt states that props are miniature or printed stand-ins to be read as the real thing, and asks whether any person visible is a printed picture rather than a real person.

### Validation

Reply is "no answer" (`success=false`) if: not valid JSON, any required field missing, `room_type` or `hazard_symbol` outside its list, `confidence` outside 0..1, or a `clue_id` not in the request.

---

## 11. Configuration summary

| File | Contents |
|---|---|
| `config/perception.yaml` | All node parameters in sections 6-9 |
| `config/cameras.yaml` | Camera names, topics, frames, FOVs, rates |
| `config/classes.yaml` | Per-model mapping from model class names to our classes |
| `config/prompts.yaml` | Prompt templates keyed by task id |
| `lite3_bringup/config/mission.yaml` | Shared; tasks, room types, hazard symbols (`docs/SPEC.md` 7.4) |

---

## 12. Phases and gates

Work is split into phases. Each phase ends with a gate: a list of tests that must all pass before the phase counts as done and the next phase starts. The workflow (sub-plans, reporting, logging results) is in `AGENTS.md`; this section defines the phases and their gate tests.

Test types:

- **AUTO**: runs in a terminal with a pass/fail result (`colcon build`, `colcon test`, `pytest`, `launch_testing`, bag-replay scripts with assertions). The agent runs these itself.
- **HUMAN**: needs a person, the robot, the real server or a visual judgement. The agent writes the procedure (setup, steps, expected result, what to record), then stops and asks the owner to run it and report the result.

Rules:

- Gate tests may be added to, but not removed, weakened or skipped without the owner's approval, recorded in `docs/perception/HISTORY_PERCEPTION.md`.
- Numeric pass criteria marked "(target)" are starting values; the owner may revise them after measurement.
- Bag-replay AUTO tests take the bag path as an argument and skip with a clear message if the bag is missing; a skipped test does not pass a gate.
- Test fixtures small enough for git (a few PNGs, short JSON replies) live in `test/fixtures/`. Bags do not.

### Bags (store outside git)

| Bag | Contents |
|---|---|
| `walk_props` | All cameras, lidar, TF, IMU while walking past survivors, QR codes and furniture |
| `people_outside` | Real people standing behind low walls at 1-8 m, plus printed survivors |
| `qr_pairs` | The four QR-survivor orderings (8.5), including opposite-wall prints in a corridor |
| `stairs_terrain_curtain` | Approach and traversal of each, for hint testing |

### P0. Skeleton

Both packages, all five nodes as stubs, launch files, config files.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `colcon build --packages-up-to lite3_perception` | Exit code 0, no warnings from our packages |
| AUTO | `colcon test --packages-select lite3_perception lite3_perception_interfaces` | All tests pass (lint included) |
| AUTO | `launch_testing`: start `perception.launch.py` | All five nodes alive after 10 s |
| AUTO | `ros2 interface show` for each internal type | Fields match section 4 |
| HUMAN | Stub reporter publishes a fake report | Report and marker visible in RViz on the laptop over RI_network |

### P1. Detector

Detector node with the pretrained YOLO11n OpenVINO export; class mapping; optional debug image topic.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for class mapping and pre/post-processing in `core/` | All pass |
| AUTO | Export script produces an OpenVINO model at `imgsz` 416 | Model loads and runs on a fixture image |
| AUTO | Bag replay of `walk_props`, script measures output rates | Each camera publishes at >= 90% of its configured rate |
| HUMAN | On the NUC with SLAM and Nav2 running | Front >= 8 Hz, sides >= 2 Hz, perception RAM < 1.5 GB (target); record CPU and RAM |
| HUMAN | Debug images in `rqt_image_view` with printed survivors and toy furniture | Owner judges detections usable; record misses |

### P2. Calibration and lidar fusion

Intrinsics, extrinsics in the URDF, lidar_fusion node, height check.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for projection, facing and height check on synthetic geometry with known answers | All pass |
| AUTO | Bag replay of `walk_props` | >= 80% of persistent detections get a position (target) |
| HUMAN | Overlay of projected lidar points on each camera | Points line up with edges of props and walls |
| HUMAN | Props at tape-measured positions | Position error < 0.3 m (target) |
| HUMAN | `people_outside` bag or live | All real people rejected; all printed survivors at 0.5-3 m accepted |

### P3. QR

qr_reader node; QR-survivor linking, pending codes, covering views in `core/`.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for all six linking situations, the four orderings, the opposite-wall case and covering-view counting | All pass |
| AUTO | qr_reader on fixture images | All fixture codes decode to the expected text |
| HUMAN | A4 codes at 0.5, 1.0 and 1.5 m on each camera | Decodes at 1.5 m on every camera; record failures |
| HUMAN | `qr_pairs` bag or live run | Every ordering produces the expected reports and links |

### P4. Scene query

scene_query node, prompts, validation.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for validation with good and malformed replies (fixtures) | All pass |
| AUTO | Node against a mock HTTP server (pytest fixture) | Success path; timeout then one retry then failure; server down gives `server_unavailable`; images resized within 1024 x 768; never two requests in flight |
| HUMAN | Against the real server on RI_network with prop photos | Valid JSON with sensible answers; record latency over at least 10 queries |

### P5. Reporter

reporter node: triggering, frame store, cross-check, dedupe, clues, hints, requests, markers, mission states.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | `pytest` for triggers, dedupe, cross-check rules, clue parsing, frame selection | All pass |
| AUTO | `launch_testing` with scripted inputs and a mock `SceneQuery` server | Expected `/reports` sequence; requests issued and cancelled; no triggering in ON_STAIRS; pending QR resolved on FINISHING |
| AUTO | QoS check on contract topics | Matches `docs/SPEC.md` section 7.1 |
| HUMAN | `walk_props` replay with the real server, reports viewed on the laptop | Correct kinds and positions; no duplicates; record any false report |

### P6. Integration with mission_nav

Shared phase; gate agreed with the mission_nav owner.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | Perception plus mission_nav launched together on bags | Both sections start; contract topics connected (`ros2 topic info -v`) |
| HUMAN | Lab run on the real robot | Hints and requests received and acted on; reports appear during the run |

### P7. Fine-tuned model

Dataset, labelling, training (workstation), export.

| Type | Gate test | Pass when |
|---|---|---|
| AUTO | Evaluation script on the held-out set | mAP per class reported; overall >= pretrained baseline on mapped classes |
| AUTO | P1 AUTO gate with the new model | All pass |
| HUMAN | P1 HUMAN gate with the new model | All pass |

### P8. Arena tuning (23-26 Nov)

| Type | Gate test | Pass when |
|---|---|---|
| HUMAN | Mock missions in the practice arena, at least three runs | All props reported; zero false reports in the last two runs; bags recorded |
| HUMAN | Thresholds and prompts updated | Final values committed and logged in `HISTORY_PERCEPTION.md` |

Timing: P0-P2 by the 18 Nov shared milestone; P3-P5 before first integration (21 Nov); P7 can run in parallel from P1 onwards.

---

## 13. Hardware checks outstanding

- Camera mount heights and the floor reference for the height check.
- Livox field of view and the low close-range blind zone.
- Orbbec aligned-depth option, and the colour stream's true horizontal FOV (frame name verified 2026-11-12).
- Side camera models, drivers, resolution, exposure control.
- `/imu/data` message type and rate; `fast_lio` registered-cloud topic.
- Whether the Ultralytics OpenVINO path imports PyTorch, and its RAM use on the NUC.
- Whether the VM can use the integrated GPU (would allow OpenVINO `GPU` device).

---

## 14. Rejected or deferred designs

Do not reintroduce these without a reason recorded in `docs/perception/HISTORY_PERCEPTION.md`.

| Design | Status | Reason |
|---|---|---|
| CLIP zero-shot room vote, per-room Bayes filter, hand-drawn room polygons | Removed | The course VLM server replaces them; no pre-mapping makes polygons impossible |
| Open-vocabulary detector (YOLO-World, YOLOE) on the robot | Rejected | Slower on CPU; `yolo_ros` does not support them; fine-tuning covers our classes |
| Removing curtain points from the costmap | Rejected | Curtain is already in the SLAM map; a false detection would erase a real wall |
| Full camera-coverage grid for pending QR codes | Rejected | Covering views are enough for small rooms; revisit if survivors are missed |
| Depth-consistency test for survivors | Deferred | Height check plus VLM confirmation first |
| Arena-boundary filter for survivors | Rejected | Map has no marked boundary; height check is simpler |
| Pausing to capture frames | Rejected | Global-shutter and front camera give usable frames while walking |
| Using `ultralytics_ros` directly for fusion | Rejected | Needs heavy modification for three cameras, height check and facing |
