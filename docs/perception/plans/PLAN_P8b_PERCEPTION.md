# Plan P8b | Slots class and final-cell tape | perception

Status: approved by Anton (2026-11-25). Contract changes (task 1) agreed by Luke on 2026-11-25.

Branch: `perception/p8b-slots-tape`, created from `perception/p6-reporter-rebased` (1233340 + docs), not from `origin/main`: the P8 detector, hints and reporter this work extends are not merged yet (`origin/main` is still at f8d9976, P1). Rebase onto `main` once P2-P6 are merged.

## Goal and scope

Two additions requested by Anton on 2026-11-25:

1. **Slots.** "The robot consistently has trouble crossing over the "slots" obstacle and likely needs some updated motion logic specifically for that obstacle. Thus, rather than classifying the slots obstacle as uneven_terrain I want to specifically classify it as "slots" and send that to mission_nav over hints." The slots obstacle is a raised OSB frame with four long, parallel recessed troughs across the direction of travel (reference photos in `bags/refs/p8b/slots_*.png`). The truth sheets name it in the notes column: walk A (23 Nov) o1 at (1, 1), walk B (23 Nov) o3 at (2, 1), walk A (20 Nov) b1 at (1, 0).
2. **Final cell.** "To gain extra points the robot should autonomously stop in the last cell. The last cell can be classified using a red tape that runs across the end boundary of the final cell (walls on both sides)." The competition layout changes before the day, so mission_nav cannot set the final cell in config (Anton, 2026-11-25). The tape is therefore the main way the robot knows where to stop: 10 points (SPEC 1, "Autonomously stop within the final cell") plus the end of the timed run. Reference photos: `bags/refs/p8b/final_tape_*.png`. A yellow-and-black hazard stripe sometimes runs just outside the red tape and may be covered; the red tape is always clearly visible (Anton).

Decisions in this plan (made with Anton, 2026-11-25):

- **Slots** becomes a sixth detector class, trained like the other five.
- **The final-cell tape is not a detector class.** It is found by colour: a red line on the floor fitted in the front image, projected onto the floor and snapped to a cell boundary. Why:
  - the tape is a full-width, few-pixel-tall line, a bad shape for a box detector;
  - there is one final cell per arena, so there would be few training views;
  - a box does not give the line's geometry.
  - The yellow-and-black stripe is ignored: it is not always visible, and it appears to continue beyond the posts along the arena edge.

Out of scope: mission_nav's use of the hints (stopping, gait selection). That is Luke's work and is proposed to him with task 1.

## Contract proposal (task 1; needs Anton and Luke)

`src/lite3_interfaces/msg/Hint.msg` and `docs/SPEC.md` section 7.2:

```diff
 uint8 KIND_UNEVEN_TERRAIN=3
+uint8 KIND_SLOTS=4             # slots obstacle; cells and position as terrain
+uint8 KIND_FINAL_BOUNDARY=5    # red tape across the final cell's opening
 uint8 kind
-int32 near_cell_x             # stairs, terrain: the cell itself
-int32 near_cell_y             # curtain: the cell on the robot's side
-int32 far_cell_x              # stairs, terrain: same as near
-int32 far_cell_y              # curtain: the adjacent cell beyond it
-geometry_msgs/Point position  # stairs: nearest observed point where the stairs meet the floor (approximate); terrain: cell centre; curtain: shared boundary midpoint
+int32 near_cell_x             # stairs, terrain, slots: the cell itself
+int32 near_cell_y             # curtain: the cell on the robot's side; final boundary: the final cell
+int32 far_cell_x              # stairs, terrain, slots: same as near
+int32 far_cell_y              # curtain: the adjacent cell beyond it; final boundary: the cell outside the opening
+geometry_msgs/Point position  # stairs: nearest observed point where the stairs meet the floor (approximate); terrain, slots: cell centre; curtain: shared boundary midpoint; final boundary: measured tape midpoint (map frame, not snapped)
```

Proposed rows for `docs/SPEC.md` 7.3:

| Topic | Agreement |
|---|---|
| Slots hints | As terrain hints, with their own kind. Mission_nav may use a slots-specific gait. The mission state while crossing is `ON_TERRAIN` (no new state) |
| Final boundary hints | Perception publishes `KIND_FINAL_BOUNDARY` when it sees the red tape. `near` is the final cell; `far` is the cell beyond the opening; `position` is the tape midpoint as measured, not snapped to the grid: it carries the same map error as the robot's own pose, so mission_nav stops a fixed distance short of it along the approach and never crosses it. The tape does not move, so mission_nav stores the hint whatever its age, as for stairs. Mission_nav uses the near cell as the final cell when no final cell is configured. Late in a run the map can be off by up to half a cell (walk B, 23 Nov: about 0.23 m in x and 0.47 m in y at the end), so the cells can be one off while `position` stays right relative to the robot. The first hint is expected about one cell before the tape (UNVERIFIED until bag F1) |

The "Final cell" row (7.3) and the open question "How does mission_nav find the Drone Launch Area" (section 10) would be updated to name the tape as the primary source.

`docs/SPEC.md` and `src/lite3_interfaces/` are shared: changed only when Anton asks in a session, after Luke agrees, committed with `ALLOW_SHARED=1` set by Anton. Until then perception uses the class names internally and publishes no hints of the new kinds (task 4 is gated on this).

## Tasks

Task 1 is the contract proposal above. Task order puts the final-cell tape first. It is worth more, and it does not wait for a retrain. Tasks 6-10 (slots) can run in parallel with tasks 2-5; training (task 8) runs unattended.

### A. Final-cell tape

2. **`core/tape.py` (ROS-free) with `test/test_tape.py`.** `find_tape(bgr, params) -> Optional[TapeLine]`:
   - HSV red mask (two hue bands around 0/180, minimum saturation and value) over the image below `tape_roi_top` (fraction of height; the floor part of the front image);
   - morphological open;
   - connected components;
   - keep components that are long and thin (length ≥ `tape_min_length_px`, thickness ≤ `tape_max_thickness_px`, fill ratio along the fitted line ≥ `tape_min_fill`);
   - merge collinear segments separated by gaps (partial occlusion, as in `final_tape_board.png`);
   - fit a line (`cv2.fitLine`) and return the endpoints, length, angle and a score (fill × saturation).
   
   Unit fixtures:
   - Anton's two photos, downscaled to 640 x 480 (phone camera, standing height: they test the mask and the fit, not the range);
   - synthetic frames: a tilted line, a line with gaps, a red survivor-sized blob (rejected), a red vertical stripe on a wall (rejected), and no red (none).
3. **Tape in the detector and fusion.**
   - `detector_node` runs `find_tape` on frames from `tape_cameras` (default `[front]`) after inference. It publishes the line as a `Detection` with `class_name: final_tape` and a rotated `BoundingBox2D`: centre = segment midpoint, `theta` = line angle, `size_x` = length, `size_y` = thickness. `vision_msgs/BoundingBox2D` "can be rotated about its center" (`ros2 interface show`, Humble, verified 2026-11-25).
   - `lidar_fusion` gets a new rule `floor_line_classes: [final_tape]`. It floor-rays both endpoints (`projection.floor_hit`). It rejects a line whose arena direction is more than `tape_axis_tol_deg` (15) from an arena axis, or whose floor length is under `tape_min_length_m` (0.4). Otherwise it sets `floor_position` to the floor midpoint.
   - Overlay drawing handles the rotated box. Existing classes keep `theta = 0`, so nothing else changes.
   - Parameters go in `config/perception.yaml`.
   - CPU: one HSV threshold on the lower part of a 640 x 480 frame at 10 Hz. Measured in the task's tests against the 35 ms inference budget.
4. **Final-boundary hints** (`core/hints.py`, `reporter_node.py`, `replay.py`, `bag_eval.py`). New kind `final_boundary`, placed by `curtain_pair` from the floor midpoint and the camera position: the nearest cell boundary, with `near` the cell on the camera's side. This is right from any distance inside the arena, since the robot is never outside the opening. Its own `tape_hint_min_score` and `tape_hint_persist_frames`. The hint stays published at `hint_rate_hz` after the tape leaves the view, as stairs hints do: the tape drops below the front camera before the robot reaches it. Publishing the new kind waits for task 1; until then the hint is logged, and the replay tools read it.
5. **Tape bags (HUMAN, practice arena, 26 Nov).** Record two bags of the full perception topic set with the robot walked by hand or teleop by Anton (no autonomous motion), on the practice-arena final cell:
   - F1: approach the tape from two to three cells away, straight on and at about 45 degrees, from both neighbouring cells; stop about 0.3 m short; turn in place inside the final cell;
   - F2: a normal walk through the rest of the arena, passing other cell boundaries and red objects, without entering the final cell.
   Truth rows are added to a `truth.yaml` (final cell and boundary). These bags tune the HSV thresholds and give the detection range.

### B. Slots class

6. **Relabel `uneven_terrain` boxes as `slots` or not** (`tools/relabel_terrain.py`). The training set has 620 images with 668 terrain boxes over seven bags; walk B has 122 images with 136 boxes. Two independent sources:
   - (a) Gemini, one request per terrain box crop with the slots reference photos and a two-way question (slots / other terrain). Cost is about US$0.2 at the P8 rate.
   - (b) For bags with a pose and a truth sheet (walks A and B, 20 and 23 Nov): the box's floor-ray cell (as `floor_ray_classes`) against the truth sheet's slots cell.
   
   Boxes where (a) and (b) disagree, and every box (a) calls slots, are shown on a `label_review` contact sheet for Anton. Labels are written to a new `labels_p8b/` (the P8 labels are kept). Class index 5 is `slots`.
7. **Missing slots boxes.** Frames from the walks while the robot is within two cells of the slots cell, with no terrain box on it, are re-queried with the slots definition and reviewed. Reported: slots boxes per split. If training has fewer than 200 slots boxes, Anton records bag S1 (HUMAN, practice arena): approach the slots from each side and at angles, front camera at walking height.
8. **Train P8b** (`~/venvs/lite3-train`, GTX 980). YOLO11n at imgsz 416 from the deployed P8 weights, the same hyperparameters, six classes. About 1.7 h if from scratch, less from P8. Then export FP32 and INT8, `check_parity.py`, `models.yaml` checksums, and a new `lite3_p8b` class map in `classes.yaml` (`our_classes` gains `slots`). `class_map: auto` selects it.
9. **Slots in the pipeline.**
   - `floor_ray_classes: [uneven_terrain, slots]`; `slots_hint_min_score` (start at `terrain_hint_min_score`, tuned on walk A).
   - `hints.py`: `slots` placed as terrain. A cell is one terrain feature whichever terrain kind sees it (one `hint_id`); its kind is the majority of its sightings, a tie keeping the current kind (changed 2026-11-25 after B5). `KINDS`, `reporter_node.py` (`Hint.KIND_SLOTS` after task 1), `replay.py`, and the `bag_eval` truth kinds (the truth sheets' `notes: slots` maps to `slots`).
   - Mission-state handling unchanged (`ON_TERRAIN`).
10. **Evaluate and deploy.** `eval_detector.py` on the walk B test set with the relabelled walk B labels: AP per class, and the confusion between slots, uneven_terrain and stairs at the deployed threshold. Compared with the deployed P8 model on the five old classes (P8's slots boxes count as uneven_terrain). The model is deployed only if the gate passes.

### C. Docs

11. Spec 7 (classes table: `slots`; the tape as a non-detector source), 8.4 (slots), a new 8.6 (final-cell tape), 10.6 (hint kinds), 11 parameters, and the P8b gate table in section 15. History entries per task.

## Files

- New:
  - `lite3_perception/core/tape.py` and `test/test_tape.py`;
  - `test/fixtures/tape/` (two 640 x 480 JPEGs from Anton's photos, plus synthetic frames generated in the test);
  - `tools/relabel_terrain.py`;
  - `models/lite3_p8b_y11n_416_openvino/` and the INT8 export;
  - `test/test_bag_tape.py`.
- Changed:
  - `nodes/detector_node.py`, `nodes/lidar_fusion_node.py`, `core/fusion.py`, `core/overlay.py`, `core/hints.py`, `nodes/reporter_node.py`, `replay.py`, `core/bag_eval.py`;
  - `config/perception.yaml`, `config/classes.yaml`, `tools/models.yaml`, `tools/gemini_label.py` (slots definition);
  - `test/test_hints.py`, `test/test_fusion.py`, `test/test_bag_hints.py`;
  - the truth `items.csv`/`truth.yaml` kinds for the slots rows (a `slots` kind replacing `terrain` + note);
  - spec and history.
- Shared, after agreement only: `src/lite3_interfaces/msg/Hint.msg`, `docs/SPEC.md`. `test/test_contract.py` follows.

## Gate tests

The P8 gate tests are re-run with the P8b model, plus the tests added here. Proposed thresholds marked (proposed) need Anton's approval.

| ID | Type | Test | Pass when |
|---|---|---|---|
| B1 | AUTO | P8: evaluation on walk B (`eval_detector.py`) | mAP per class reported; `survivor` ≥ pretrained baseline |
| B2 | AUTO (added) | Slots on walk B at the deployed score threshold | Slots recall ≥ 0.6 (proposed); at most 20% of slots boxes predicted as `uneven_terrain` or `stairs` (proposed); confusion matrix recorded |
| B3 | AUTO (added) | Old classes not worse | AP50 of survivor, qr_code, curtain, stairs within 0.05 of the deployed P8 model on walk B (proposed); uneven_terrain AP50 reported (its labels change) |
| B4 | AUTO | P8: P1 AUTO gate (rates) with the new model, walk B | All pass |
| B5 | AUTO | P8: `test_bag_hints.py` on walk B | One hint per feature with the right kind and cell, stable `hint_id`; **the slots cell (2, 1) is hinted as `slots`, and no `uneven_terrain` hint is published for (2, 1)** (added) |
| B6 | AUTO | P8: INT8 on walk B | `survivor` and `qr_code` recall within 5 points of FP32 (target); slots recall reported |
| B7 | AUTO | P8: inference time on the dev machine | Within 10% of the P1 model |
| B8 | REVIEW | P8: debug images from walk B with the new model | Anton judges detections usable, slots included; misses recorded |
| T1 | AUTO (added) | `pytest test/test_tape.py` | Both photos give one line along the tape (angle within 3 deg of hand-marked, endpoints within 20 px); occluded photo gives one merged line; synthetic negatives give none |
| T2 | AUTO (added) | `pytest test/test_fusion.py test/test_hints.py` (tape cases) | Floor line rejected off-axis or short; `final_boundary` near/far right from both neighbouring cells and from two cells back; hint kept after the tape leaves view |
| T3 | AUTO (added) | Tape false positives: `find_tape` + fusion over every frame of walks A, B, HAZARDS (23 Nov) and A (20 Nov) | No `final_boundary` hint anywhere except at the true final-cell tape, if a bag shows it (whether they do is UNVERIFIED) |
| T4 | AUTO (added) | `test_bag_tape.py` on bag F1 | `final_boundary` hint with the right near and far cells on every approach; position within 0.15 m of the boundary midpoint (proposed); first hint at ≥ 1.0 m from the tape (proposed) |
| T5 | AUTO (added) | `test_bag_tape.py` on bag F2 | No `final_boundary` hint |
| T6 | AUTO (added) | Detector timing with the tape finder, dev machine | Tape step under 5 ms per front frame (proposed); P1 rates on walk B still pass |
| T7 | ROBOT | Live detector with the tape finder on the NUC, robot sitting in front of the tape, SLAM and Nav2 running | Front ≥ 8 Hz, sides ≥ 2 Hz; `final_boundary` hint on `/perception/hints` (after task 1) or in the reporter log |
| C1 | AUTO | `colcon test --packages-select lite3_perception lite3_perception_interfaces` (incl. flake8, pep257, `test_contract.py` after task 1) | All pass |

Procedures for the HUMAN and ROBOT items (bags F1, F2, S1; T7; B8) will be written here before they are run, as AGENTS 4.3 asks.

## Facts to verify

- **Tape colour under arena lighting through the Orbbec colour camera** (auto white balance, compression): HSV bounds. Source: bag F1.
- **Whether any other red lies on the arena floor**, e.g. tape on other openings or at the start cell, or red props or mats. Ask the course staff, and look in bag F2 and the 23 Nov bags.
- **Whether the competition final cell uses the same red tape**, and whether it is on every final cell. Ask the course staff.
- **Tape width and height above the floor.** In the photos it lies on the aluminium base profile, a few cm up. A floor-ray bias of that size is under 0.1 m at 1.5 m (UNVERIFIED until F1).
- **Front camera height and pitch.** These come from the TF tree on replay. The range estimate (tape visible from about 1.5-2 m) is UNVERIFIED until F1.
- **Whether the 23 Nov walks show the final-cell tape** (decides whether T3 also has a positive case).
- **Gemini's two-way slots classification accuracy on crops.** Pilot of 30 crops against the floor-ray truth before the full run.

## Risks and open questions

- **Time:** competition is 27 Nov. Bags F1 and F2 need the practice arena on 26 Nov. If they cannot be recorded, the HSV bounds stay tuned on phone photos only, and T4 and T5 are skipped. A skipped test is not a pass, so the tape would go to the competition ungated; Anton decides.
- **Mission_nav must act on the hint.** Without Luke's side (stop in the near cell, never cross the boundary), the tape detection scores nothing. Task 1 should go to Luke today.
- **Tape leaving the view.** The tape drops below the front camera before the robot reaches it. Mission_nav must stop from the stored hint and its own pose, not wait for a fresh sighting. This is why the hint is not freshness-limited like curtains.
- **Seeing the tape across the final cell from a neighbouring cell.** The hint still names the right final cell (the cell on the camera's side of the boundary). From a cell that is not adjacent, the hint names the cell next to the tape, which is correct.
- **Slots vs stairs at low viewing angles.** The front camera sees the slots edge-on as parallel ridges. B2's confusion bound is the guard. If it fails, the fallback is to keep P8 deployed and publish slots only from cells mission_nav already knows.
- **Retraining moves the other classes.** B3 guards this. The P8 model stays deployed until P8b passes.
- **The P6 gate is still open** (R5 approval, H2, R6, R10), and this work stacks on its branch. Anton asked for this work on 2026-11-25 (an override of AGENTS 4.3.5, to be logged).

## HUMAN procedures

### Bags F1, F2 (final-cell tape) and S1 (slots), practice arena

The 23 Nov walks have no tape: their end cell had a wall (Anton, 2026-11-25), so these bags are the only positive tape data.

**Setup:** as `RECORDING_DAY_2026-11-23.md` sections 4.2-4.3: robot, SLAM, the side-image throttle (T4) and the pre-recording check. Perception does not run during recording.
- ROS_DOMAIN_ID 9.
- Branch `perception/p8b-slots-tape` at the commit given when the procedure is handed over. The commit matters only for the tools; the bags are raw topics.
- The robot is walked by remote by Anton. No autonomous motion.

**Record** (one bag per item, the same topics as the 23 Nov walks):

```bash
NAME=final_tape_F1_2026-11-26        # then final_tape_F2_..., slots_S1_...
EXTRA="/leg_odom2 /livox/imu /joint_states"
ros2 bag record -o ~/bags/$NAME \
  /camera/color/image_raw/compressed /camera/color/camera_info \
  /bag/cam_left/image_raw/compressed /cam_left/camera_info \
  /bag/cam_right/image_raw/compressed /cam_right/camera_info \
  /livox/points /tf /tf_static /imu/data /map /fastlio/odometry /leg_odom $EXTRA
```

**Steps.** Every bag starts with 20 s still on the start pose; that pose defines `arena`. The helper notes the time of each step.
- **F1, the tape:** from the start, walk to a cell two or three cells from the final cell. Then do these approaches, each one ending about 0.3 m short of the tape and backing off one cell:
  1. straight towards the tape from the cell in front of it (along the final cell's axis);
  2. at about 45 degrees from each neighbouring cell that is open to the final cell;
  3. from two cells back, straight on;
  4. finally, walk into the final cell, stop at its centre, and turn slowly through 360 degrees.
  
  Also note:
  - the cell where the yellow-and-black stripe is visible;
  - a photo of the tape and of the final cell's opening.
- **F2, no tape:** a normal 3-minute walk through the rest of the arena, including near red props, scene props and wall bases, without looking at the final cell's tape.
- **S1, slots** (only if training slots boxes stay under 200 after the review): approach the slots from each open side, straight on and at 45 degrees, stopping 0.5 m short; walk past it along each side; cross it once.

**Truth** (helper, in `docs/perception/truth/<bag>/`): `items.csv` with the final cell, the tape's boundary (the two cells either side) and the slots cell; `stops.csv` with the steps above and their times; photographs. Same columns as the 23 Nov walks.

**Pass criteria** are T4 and T5 (and B1-B8 for S1), run on the bags by Claude.

**Record and report:** the bag names, `ros2 bag info` of each, the truth files and the photos.
