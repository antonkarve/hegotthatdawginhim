# Launch_seq Section History

Entries follow `AGENTS.md` section 7 and are appended at the bottom.

## 2026-11-25 | P0 | Section spec written; scope set to balloon alignment
- By: Claude Code (agent), for WS
- Changed: `docs/launch_seq/SPEC_LAUNCH_SEQ.md`, `docs/launch_seq/HISTORY_LAUNCH_SEQ.md`, `docs/launch_seq/plans/PLAN_P0_LAUNCH_SEQ.md`
- Why:
  - Owner decision (WS, 2026-11-25): ignore the drone entirely; launch_seq only turns the robot on the spot until the target balloon is centred in the front colour image, and reports it on `/launch_seq/status`. This fits the existing contract (`docs/SPEC.md` 7.3) unchanged.
  - Classical OpenCV detector (colour threshold plus shape checks) instead of a trained model: a single coloured balloon is a simple target, it needs no training data with two days to the competition, and it runs in milliseconds on the NUC CPU. A trained OpenVINO model remains the fallback if P1 fails.
  - Heading for the 60 deg limit from integrating the `/imu/data` gyro; TF `odom -> base_link` is the alternative.
  - Three phases: P0 without the robot, P1 recordings of the real balloon, P2 closed loop.
- Tests: none
- Open:
  - Balloon colour, size, distance and height UNVERIFIED (owner to supply).
  - Booklet v6.4 (p. 8, drone rules) differs from `docs/SPEC.md` on the drone: the drone is guided automatically and launches are triggered by the Marshal, not flown remotely by the team; the +10 repositioning bonus is missing from table G. Out of scope by the owner's decision; reported to the owner, shared spec not edited.
  - Mission_nav has no STATE_LAUNCH_ALIGN handling or `/launch_seq/cmd_vel` mux input yet (checked `main` and `origin/mission_nav/integration-run`, 2026-11-25). P2 depends on it.
  - The contract allows no search sweep; see spec section 10.

## 2026-11-25 | P0 | Plan approved
- By: WS ("approved")
- Changed: `docs/launch_seq/plans/PLAN_P0_LAUNCH_SEQ.md` (status)
- Why: owner approval required by `AGENTS.md` 4.1 before implementation.
- Tests: none
- Open: none

## 2026-11-25 | P0 | Package, detector, aligner, node and P1 tools
- By: Claude Code (agent)
- Changed: new package `src/launch_seq/lite3_launch_seq/` (`core/balloon.py`, `core/aligner.py`, `core/heading.py`, `core/images.py`, `align_node.py`, `contract_qos.py`, `config/launch_seq.yaml`, `launch/launch_seq.launch.py`, `tools/balloon_tune.py`, `tools/bag_eval.py`, tests); spec sections 3, 4, 5, 6, 8 updated to match.
- Why:
  - Detector: added a rectangle-fill check (`max_rect_fill` 0.86). Circularity alone passed a 2:1 red rectangle (0.72) and squares (0.82-0.84); a disc fills 0.785 of its minimum-area rectangle, rectangles 0.88-0.99 (measured on synthetic images). Bounding-box aspect replaced by minimum-area-rectangle aspect, so rotated strips are caught.
  - Heading: fixed config bias instead of a bias window at entry (spec 6 had a window): the robot turns as soon as the balloon is seen, so there is no still period to measure in.
  - Yaw limit: `yaw_margin_deg` (5) stops outward turns just before the limit, so latency does not carry the robot past 60 deg; FAILED still latches at 60.
  - Detection freshness is timed by receive time on the node's clock, not the camera stamp, so a camera clock offset cannot make detections look fresh or stale; `LaunchStatus.header.stamp` still carries the camera stamp (contract).
  - No `cv_bridge`: images decoded with numpy and OpenCV (as in perception, own copy; no cross-section import).
  - Detection runs in its own callback group on a multi-threaded executor, so a slow frame never delays the control timer.
  - Fixed in the process: a yaw of exactly 60 deg read as 59.9999 deg after the radian round trip and did not trigger FAILED; the comparison has a 1e-6 deg tolerance.
  - P0-A3 test placement keeps each balloon fully inside the frame: two corner cases with radius 70 were clipped by the image edge, which moves the true centroid; the 3 px criterion is unchanged.
- Tests: see the gate entry below.
- Open: red default thresholds are placeholders until P1; `balloon_tune.py` (GUI) not exercised here beyond lint; `min_w`, `gyro_bias_z` and `/imu/data` yaw rate while turning UNVERIFIED.

## 2026-11-25 | P0 | GATE P0 PASSED
- By: Claude Code (agent)
- Commit tested: `371ca96` on `launch_seq/spec-p0`, rebased onto `origin/main` `e1bcc41`. No shared paths changed since `2dbc839`, so the build was incremental (the first build on this machine was from scratch).
- Environment: `ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1`.
- Results (all AUTO; P0 has no HUMAN tests):
  - P0-A1 `colcon build --symlink-install --packages-up-to lite3_launch_seq`: PASS.
  - P0-A2 flake8, pep257: PASS.
  - P0-A3 15 synthetic balloons (3 radii x 5 positions): PASS, all within 3 px.
  - P0-A4 no balloon, red rectangle, red square, red strip, blue balloon: PASS, no detection.
  - P0-A5 aligner, 18 tests (contract limits, latching, re-entry, parameter caps, message constants, simulated closed loop from -30/+8/+30 deg with 0.1 s camera lag aligned within 15 s): PASS.
  - P0-A6 node launch test (IDLE latched and transient local; cmd at least 10 Hz and status at least 1 Hz in LAUNCH_ALIGN; only `angular.z`, at most 0.3, clockwise for a target on the right; IDLE within 0.5 s and no commands after leaving): PASS.
  - P0-A7 detector median 0.84 ms per 640 x 480 frame (target 10 ms): PASS.
  - P0-A8 larger of two wins; track holds against a similar newcomer: PASS.
  - P0-A9 flickering detection stays ALIGNING: PASS.
  - Tools: bag round trip and metric computation (2 tests): PASS.
  - Total `colcon test-result`: 50 tests, 0 failures, 0 skipped.
- Open: not merged; waiting for the owner. P2 depends on mission_nav producing STATE_LAUNCH_ALIGN and passing `/launch_seq/cmd_vel` through its mux: on `main` (`e1bcc41`) `ContractState` knows the value but mission control does not produce it yet (mission_nav history, 2026-11-25).

## 2026-11-26 | P0 | Target is a lit sphere; shape-only sphere detector
- By: Claude Code (agent), for WS
- Changed: new `core/sphere.py`, `test/test_sphere.py`, `test/fixtures/sphere_hall_640.jpg`; `test/synth.py` (synthetic spheres); `align_node.py` and `tools/_common.py`, `tools/bag_eval.py` (`detector_backend`: `sphere` or `colour`); `config/launch_seq.yaml`; `test/test_align_node.py` (synthetic sphere input); spec sections 1, 2, 3, 4, 8, 9, 10.
- Why:
  - Owner (WS, 2026-11-26): the target is not a balloon but a round sphere on a stand, with a light inside whose colour changes; the lighting also changes, so "the shape is the most consistent factor". The red colour detector cannot work; kept as `detector_backend: colour`.
  - A friend's Hough script (`tune_ball.py`, not committed) was tried first: it takes the largest Hough circle, and on the owner's hall photo that was a false circle of r 229 px; on synthetic scenes 0/15 found, 7/7 decoys fired. Its Hough proposal step is kept; selection replaced by verification.
  - Verification on the refitted circle (edge support, edge-direction coverage, inside/outside contrast, uniformity), each added for a measured failure: boxes gave circles with 0.69 support at half resolution; direction coverage and full resolution removed them. `HOUGH_GRADIENT` ranked the sphere 122nd of 1601 in the photo; `HOUGH_GRADIENT_ALT` puts it in the top 3. Plain grey hid a lit green sphere on grey; the brightest channel (HSV value) fixed it.
  - Full resolution: at 480 px width a drawn ring outline passed. Cost about 40 ms per frame on the dev machine, so `detect_rate_hz` 15 -> 10 (detections stay fresh for `detection_timeout_s` 0.3 s).
  - Not tested: coloured spheres with the light off (do not occur: unlit, the sphere is white).
- Tests: `colcon test --packages-select lite3_launch_seq` (ROS_DOMAIN_ID=77, ROS_LOCALHOST_ONLY=1): 151 tests, 0 failures, 0 skipped. P0-S1 90/90 within 3 px; P0-S2 no detections; P0-S3 photo (285.0, 203.9) r 24.9 against (285, 204) r 25; P0-S4, P0-S5 pass; P0-A6 passes on a synthetic sphere.
- Open:
  - New gate tests P0-S1..S5 added to the spec. P0-S5 sets a 50 ms time target for the sphere detector, where P0-A7's 10 ms applies to the colour detector: owner approval needed, since the default detector is now slower.
  - Radius range, sphere size and distance UNVERIFIED; CPU on the NUC unmeasured (P1).
  - The hall photo is a phone picture, not the robot camera; P1 recordings decide.
  - Branch `launch_seq/sphere-detector` is stacked on `launch_seq/spec-p0` (not merged).

## 2026-11-26 | P1-Y | Ball-only YOLO11n plan approved; pip and OpenVINO installed
- By: WS ("approve plan", "approve ultralytics"); Claude Code (agent)
- Changed: `docs/launch_seq/plans/PLAN_P1Y_LAUNCH_SEQ.md` (new, approved)
- Why:
  - Owner: a YOLO11n that detects only the ball, separate from perception's models and active only in LAUNCH_ALIGN, combined with the Hough detector. Pretrained YOLO11n (COCO) does not detect the sphere (nothing near it at 0.05 in the hall photo; "sports ball" at most 0.11 on an enlarged crop), so it is fine-tuned on one class, with Hough labels reviewed by the owner.
  - Owner asked to delete the Hough detector; kept, by the owner's later plan approval, because it labels the training data and refines YOLO's centre.
  - Training data: owner's phone first (no robot access on 2026-11-26), robot camera later.
  - Installs (owner approved): pip 26.3 bootstrapped for the user (`get-pip.py --user`; also put `packaging` 26.4 and `wheel` 0.48 in `~/.local`); `openvino==2026.4.1` and `openvino-telemetry==2025.2.0` with `--user` (perception's pins); numpy 1.21.5 and cv2 4.5.4 unchanged. Ultralytics and PyTorch go into the venv `~/venvs/launch_seq-train`, not `--user`, so their numpy and OpenCV cannot shadow the system ones.
  - Pretrained `yolo11n_coco_416_openvino` copied into `models/` for the test above (checksums match perception's `models.yaml`); not committed, since it is not used.
- Tests: none yet
- Open: perception's detector still runs in LAUNCH_ALIGN (main, 2026-11-26); owner to raise the handover with Anton.

## 2026-11-26 | P1-Y | Y1 video and phone frames; Y2 auto-label tool
- By: Claude Code (agent)
- Changed: `tools/_common.py` (`frames()` reads videos, images, image folders and bags; `robot_frame()` centre-crops to 4:3 and scales to 640 x 480); new `tools/autolabel.py` (sphere detector labels clips as a one-class YOLO dataset, with numbered review sheets and `reject.txt`); `test/test_tools.py`.
- Why: training data comes from the owner's phone first; frames are shaped like the robot camera's so the model sees the same geometry. Video times come from frame index and rate: OpenCV's position time read 0 for mp4v. Frames in ball clips where Hough finds nothing are left out rather than labelled empty, since the ball may be in them.
- Training environment: venv `~/venvs/launch_seq-train` (torch 2.14.1+cpu, ultralytics 8.4.215, 1.5 GB); it carries its own numpy 2.2.6 and cv2 5.1.0; system numpy 1.21.5 and cv2 4.5.4 unchanged.
- Tests: `colcon test --packages-select lite3_launch_seq`: 156 tests, 155 pass. P0-S5 (sphere detector time, target 50 ms) FAILED at 54-58 ms with the laptop on battery ("Discharging"); the detector code is unchanged since it measured 43 ms on 2026-11-26 and a plain-Python benchmark is also slower. Not loosened; to be rerun on mains power.
- Open: rerun P0-S5 on mains power.

## 2026-11-26 | P1-Y | Y4 training script, Y6 ball YOLO wrapper, Y7 node backend
- By: Claude Code (agent)
- Changed: new `tools/train_ball.py`, `core/ball_yolo.py`, `test/fixed_model.py`, `test/test_ball_yolo.py`, `test/test_align_node_yolo.py`, `requirements.txt`, `tools/requirements-train.txt`; `align_node.py` (`detector_backend: yolo`; detectors behind one load/unload/detect interface); `config/launch_seq.yaml` (`yolo.*`; default still `sphere`).
- Why:
  - Train/validation split by clip, not frame, so validation measures clips the model never saw; owner-rejected frames skipped.
  - Smoke run on synthetic clips (auto-label, train 1 epoch, export) found that Ultralytics' `single_cls` renames the class to "item"; removed, the dataset already has one class "ball". The smoke model was not kept.
  - The model is compiled in the detection thread on entering LAUNCH_ALIGN and released on leaving, so loading never delays the control timer; a failed load is logged once and leaves the node SEARCHING (FAILED at 30 s). YOLO scores map to confidence 0.5 at `min_score`, 1 at 1, as the other detectors, so the aligner's `min_confidence` keeps its meaning.
  - Hough refinement inside the box (radius 0.35-0.65 of the box, centre within a quarter box of YOLO's); box centre otherwise.
  - Tests use a fixed-output OpenVINO model built in the test, so no trained model is needed to test the wrapper and node. Scores compared with 1e-3: the CPU plugin infers in bf16 here (0.8999 for 0.9).
- Tests: `colcon test --packages-select lite3_launch_seq`: 165 tests, 164 pass; P1Y-A5 (node test: no model before LAUNCH_ALIGN, loaded and turning towards the ball in it, released after) PASS. P0-S5 sphere time 53.9 ms against 50 ms, laptop still on battery (see the entry above); not loosened.
- Open: Y3 (owner's phone clips and label review), Y5 (export of the trained model), Y8 (held-out comparison); P0-S5 rerun on mains power.

## 2026-11-26 | P1-Y | Ball is blue: colour detector is the default and the YOLO labeller
- By: Claude Code (agent), for WS
- Changed: `config/launch_seq.yaml` (`detector_backend: colour`; `balloon.*` set to blue: hue 105-150, S >= 40, V >= 120, `min_area_px` 150 -> 200); `tools/autolabel.py` (`--backend`, default from config); tests (`synth.TARGET_BGR` blue; red is the other-colour decoy; synthetic clutter red boxes instead of blue; P0-A6 uses the blue ball); spec sections 2 and 4.
- Why:
  - Owner (2026-11-26): the ball is guaranteed blue, 1.2 m across, about 20 m from the launch box; the robot stops on the box within 0.3 m. Owner's 4 phone clips (848 x 464, 30 fps, 842 frames) were taken from the launch box.
  - On those clips (every 3rd frame), the sphere (shape) detector fired on chair-back holes, ceiling lights, a logo and heads in 19/32 and 23/39 ball-free frames, and picked a chair hole over the ball in one ball clip. Hough plus a blue check: 0 false alarms but 2/137 in that clip (no crisp edge). Colour detector set to blue: 71/74 and 123/137 found, 0/71 false alarms. Owner's earlier shape-only decision rested on the colour changing; with blue guaranteed, colour is the strongest cue.
  - `min_area_px` 200: blocks the one false blob seen (about 7 px radius, about 163 px2) and keeps P0-A3's smallest balloon (radius 8, about 231 px2); 250 would have dropped that gate case.
  - The test changes move the target colour, not the pass criteria.
  - The ball in the clips has radius about 31 px; the robot camera should see about 14 px from the same spot (fx 460, computed, UNVERIFIED). The YOLO training relies on scale augmentation and robot footage later.
- Tests: `colcon test --packages-select lite3_launch_seq`: 165 tests, 164 pass; P0-S5 (sphere time) still fails at 55.6 ms on battery, not loosened. Auto-labelled dataset `~/sphere_data/ds` (not committed): 194 ball frames, 71 ball-free; one review sheet checked by the agent, all 30 boxes on the ball.
- Open: owner review of all sheets (Y3); more and longer clips at original quality for training and a held-out test.

## 2026-11-26 | P1-Y | Y3 labels reviewed by the owner; training started
- By: WS ("ok i reviewd it, u can train now"); Claude Code (agent)
- Changed: dataset `~/sphere_data/ds` (not committed): clips `Ball_in_Arena_A` (71), `Ball_from_Arena_B` (123), `Arena_A_ball_2` (174, 4K HEVC original, every 6th frame of 60 fps), `Arena_B_ball_2` (118, same), ball-free `Arena_A_no_ball` (32), `Arena_B_no_ball` (39). Blue colour detector as labeller: 0 frames missed in the two originals.
- Why: owner reviewed all 22 sheets; no frames rejected (`reject.txt` empty). Held out for P1Y-A3/A4: `Arena_B_ball_2` and `Arena_B_no_ball` (clips never trained on).
- Tests: none yet
- Open: ball-free footage is thin (71 frames, compressed); owner to film original ball-free clips.

## 2026-11-26 | P1-Y | Blue thresholds tuned on real ball-free clips; held-out comparison tool
- By: Claude Code (agent)
- Changed: `config/launch_seq.yaml` (`balloon.hue_ranges` [105, 150] -> [116, 140], `min_saturation` 40 -> 30, `min_value` 120 -> 190, `min_area_px` 200 -> 120); new `tools/compare_heldout.py`; `tools/_common.py` (`PKG_DIR`); spec 4.2.
- Why:
  - Owner's original ball-free clips (`Arena B no ball 2.mov`, `Arean A no ball 2.MOV`, 4K 60 fps, every 6th frame: 214 and 236 frames) made the first blue setting fire in 36/214 and 46/236 frames: jeans, window glass, blue floor items, hue 105-111. The short chat-compressed ball-free clips (71 frames) had shown none.
  - Ball pixels in `Arena_A_ball_2`: hue 124-128, saturation 44-82, value 219-236 (about 120 hue in the compressed clips). Tuned on the Arena A clips only, then checked once on Arena B: 118/118, 122/123 ball frames, 0/214 and 0/39 false. On Arena A: 174/174, 71/71, 1/236, 0/32.
  - `min_area_px` 120 instead of 200: with the brightness floor, the edges of P0-A3's radius-8 synthetic balloon fall below threshold, so 200 failed that gate case; 120 passes it and gives the same counts on every real clip. Colour now does the filtering the size floor did.
  - `compare_heldout.py`: scores backends on held-out dataset clips with the P1-A1 targets; flags P1Y-A3/A4. Labels come from the colour detector, which favours it (its misses are not in the dataset, its centres are the labels).
- Tests: `colcon test --packages-select lite3_launch_seq`: 165 tests, 164 pass; P0-S5 (sphere time) fails on battery as before.
- Open: retrain YOLO with the new ball-free clips; the first run was started before they arrived.

## 2026-11-26 | P1-Y | Owner agrees: LAUNCH_ALIGN only on the launch_align command
- By: WS ("yes i agree with luke")
- Changed: none in code; this entry records launch_seq's agreement.
- Why: mission_nav (Luke, 2026-11-26, on `main`) no longer enters STATE_LAUNCH_ALIGN on arrival. The robot stops in the final cell in FINISHING; the team does its setup; an operator command (mission_nav's `launch_align` service; a dashboard button to be added by Anton, or `rr launch-align`) enters LAUNCH_ALIGN. Mission_nav's locomotion manager passes `/launch_seq/cmd_vel` (`angular.z` only, at most 0.3 rad/s, mux priority 20 below teleop, timeout 0.5 s) only in LAUNCH_ALIGN. Launch_seq acts on the state however it is entered, so it needs no change. Mission_nav must keep running after exploration: its mux carries the turn.
- Proposed to Anton for the dashboard: show `/launch_seq/status` and `/launch_seq/debug/image/compressed` next to the button.
- Tests: none
- Open: `docs/SPEC.md` 7.3 "Launch handover" and section 10 still say entry on arrival; the change needs Anton's agreement too (shared file, AGENTS.md 3), not edited here. P2 is no longer blocked by the mux input.

## 2026-11-26 | P1-Y | Note to perception and mission_nav; owner agrees to perception's contract additions
- By: WS ("ok yes"); Claude Code (agent)
- Changed: new `docs/launch_seq/proposals/2026-11-26_launch_align_by_command/README.md` (agreement record, exact SPEC wording, launch_seq facts for the dashboard and mission control, open item: nothing starts launch_seq on the robot).
- Why: owner asked for a document Anton's and Luke's agents can read. WS also agrees to the two SPEC 7.3 additions in perception's proposal section 5 ("Operator finish"; entry to LAUNCH_ALIGN from a finished FINISHING); they do not affect launch_seq.
- Tests: none
- Open: `lite3_bringup` does not start launch_seq (checked `main`); owners to decide who adds it. The note is visible to others only once the branch is pushed or merged.

## 2026-11-26 | P1-Y | Y4-Y8: ball YOLO11n trained and compared; colour stays the default
- By: Claude Code (agent)
- Changed: `models/ball_y11n_416_openvino/` exported (not committed); the unused pretrained COCO copy removed; plan P1-Y status.
- Why / results:
  - First training run stopped at epoch 28: it lacked the owner's new ball-free clips. Second run: 50 epochs, CPU, from `yolo11n.pt` (ultralytics 8.4.215), 636 training images (`Arean_A_no_ball_2`, `Arena_A_ball_2`, `Arena_A_no_ball`, `Ball_from_Arena_B`, `Ball_in_Arena_A`), held out 371 (`Arena_B_ball_2`, `Arena_B_no_ball`, `Arena_B_no_ball_2`). Val mAP50 0.995, mAP50-95 0.970. Source weights `~/sphere_data/runs/ball_y11n_416/weights/best.pt` sha256 974a532c...7874; `ball.bin` 699a8e90...e3bb7, `ball.xml` a80cfd1a...ced6b.
  - `tools/compare_heldout.py` on the held-out clips, frame by frame with tracking:
    - colour: detect 118/118 (1.000), false 0/253, median error 2.0 px, 0.9 ms per frame.
    - yolo (refined by Hough): detect 1.000, false 1/253 (0.004), median error 0.74 px, 29 ms. Without refinement: 0.66 px.
  - P1Y-A3 (targets 0.90 / 0.01 / 10 px): PASS. P1Y-A4 (yolo at least as good as colour on all three): FAIL on the one false alarm (`Arena_B_no_ball_2_01134`: right image edge, score 0.51, not confirmed by Hough; possibly the ball entering the frame, but the clip is labelled ball-free). By the plan's rule colour stays the default. Raising `yolo.min_score` would remove it, but that would be tuning on the held-out clips; not done.
  - The labels come from the colour detector (set before the threshold change), which favours it; colour's 2.0 px error is against labels from its own earlier setting.
  - P0-S5 rerun on mains power, idle laptop: sphere detector median 41.9 ms (target 50 ms): PASS. The earlier 54-58 ms failures were battery throttling.
- Tests: as above; `test_sphere.py::test_detector_time`, `test_balloon.py::test_detector_time` pass.
- Open: owner to decide whether to commit the YOLO model (about 10 MB, permanent in git history) as a selectable backup.

## 2026-11-26 | P1-Y | Y5: ball YOLO model committed locally as a selectable backup
- By: WS ("commit loccally"); Claude Code (agent)
- Changed: `models/ball_y11n_416_openvino/` (`ball.xml`, `ball.bin`, `metadata.yaml`, about 10.7 MB); `tools/models.yaml` (entry with checksums, training clips and command); `test/test_tools.py` (P1Y-A2: files match `models.yaml`).
- Why: owner chose a local commit; push and merge to be decided separately (merging puts 10.7 MB permanently in `main`'s history). The default stays `detector_backend: colour`.
- Tests: `colcon test --packages-select lite3_launch_seq`: 166 tests, 0 failures, 0 skipped (second run). The first run had one failure in P0-A6 (`test_align_node.py`): the node never logged leaving LAUNCH_ALIGN, so it kept commanding after the test published PAUSED. No leftover processes; the test then passed 5/5 alone and in the full suite. Intermittent loss or delay of the state message in the test; not explained yet. On the robot, mission_nav's gate drops `/launch_seq/cmd_vel` outside LAUNCH_ALIGN regardless.
- Open: investigate the intermittent P0-A6 failure in P2 (repeat runs; check whether the node misses a state change under load).

## 2026-11-26 | P2 | Plan approved
- By: WS ("yes approve p2 plan")
- Changed: `docs/launch_seq/plans/PLAN_P2_LAUNCH_SEQ.md` (new, approved)
- Why: closed loop rehearsed on the laptop through mission_nav's gate and mux with a simulated robot, then on the robot (AGENTS.md 4.1).
- Tests: none
- Open: `twist_mux` not installed on this laptop (owner to run `sudo apt install ros-humble-twist-mux`).

## 2026-11-26 | P2 | T1 rebased onto main; T2 simulated robot
- By: Claude Code (agent)
- Changed: branch `launch_seq/sphere-detector` rebased onto `origin/main` `5fa0bc9`+ (85 incoming commits; shared paths: only `docs/SPEC.md`, so an incremental build). New `test/sim_robot.py`, `test/test_sim_robot.py`, `test/fixtures/arena_panorama.jpg` (119 KB).
- Why:
  - Main now has the agreed SPEC 7.3 change (LAUNCH_ALIGN only by the operator command; operator finish), applied by Anton in `5fa0bc9`, and mission_nav's launch gate.
  - Simulated robot: the panorama is stitched (OpenCV, 14 frames) from the owner's `Arena B ball 2.MOV`, its black borders inpainted; the view is rendered at the robot camera's angular scale (69.6 deg over 640 px) with the ball scaled to a chosen radius, so the loop gain matches the robot's. Dynamics: delay, smallest rate followed, gyro bias. These are the unknowns T4 sweeps.
  - After the rebase, the first build failed on a stale symlink to the deleted pretrained model folder; cleared `build/` and `install/` of `lite3_launch_seq` only.
- Tests: `colcon test --packages-select lite3_launch_seq`: 172 tests, 0 failures, 0 skipped (incl. 6 new simulation tests).
- Open: T3 needs `twist_mux` installed on this laptop (owner).

## 2026-11-26 | P2 | T3 closed-loop test written; simulator stall found and fixed
- By: Claude Code (agent)
- Changed: `test/test_closed_loop.py` (new: P2-A1..A3 through mission_nav's `locomotion_manager_node` and `twist_mux`, unchanged, robot output on a test topic); `test/sim_robot.py` (`/sim/reset`; image data as `array.array`); `test/test_align_node.py`, `test/test_align_node_yolo.py` (same image fix); `align_node.py` (debug JPEG as `array.array`); `package.xml` (`test_depend` `lite3_locomotion`, `twist_mux`).
- Why:
  - A first run of `align_node` with the simulated robot (no mux) never reached ALIGNED: it oscillated about 2-3 deg around the ball. An offline loop (same detector, aligner, world and dynamics, no ROS) aligned in 3.7 s, so the controller was not the cause. Measured the simulator: camera 9.6 Hz (not 15) with 86 ms latency, IMU 6.2 Hz (not 50).
  - Root cause: assigning `bytes` to a `uint8[]` message field in rclpy costs about 89 ms for a 640 x 480 image, plus 42 ms to serialise; `array.array('B', ...)` costs 0.7 ms and 3 ms. The publish blocked the simulator's single thread.
  - After the fix: aligned from -30 deg in 3.8 s, final error 2.6 px (true, from the simulated yaw).
  - The node tests used the same slow pattern at 15 Hz, which delays the test probe's own callbacks; the probe timestamps commands when it processes them. This is the likely cause of the intermittent P0-A6 failure ("commands after leaving the state") logged earlier today: late processing, not late commands.
  - On the robot, camera messages are deserialised as arrays, so the node's input is not affected; its debug JPEG (about 15-40 KB, 2 Hz) now uses `array.array` too.
- Tests: `colcon test --packages-select lite3_launch_seq`: 173 tests, 172 pass; `test_closed_loop` fails because `twist_mux` is not installed ("package 'twist_mux' not found"). Not a pass; waits for the install.
- Open: install `ros-humble-twist-mux` (owner) and run P2-A1..A3; P2-A4 as planned (ball at -55 deg) is outside the camera's view (HFOV 69.6 deg, so a ball beyond about +-32 deg is not seen at entry): to be redefined with the owner.

## 2026-11-26 | P2 | T3: P2-A1..A4 pass through mission_nav's gate and mux
- By: Claude Code (agent); WS approved the P2-A4 redefinition ("ok yes go with your plan") and installed `twist_mux`.
- Changed: `test/closed_loop_common.py` (shared launch of the chain and probe); `test/test_closed_loop.py` (P2-A1..A3); new `test/test_closed_loop_yaw_limit.py` (P2-A4); plan P2 (A4 redefined).
- Why:
  - P2-A4 as planned put the ball at -55 deg, outside the camera's view (HFOV 69.6 deg), which repeats P2-A2. Redefined: limit 20 deg for the test, ball at 30 deg. As designed, launch_seq stops outward turns at the margin (`yaw_margin_deg` 5) and so never reaches the limit itself; it holds still and reports FAILED at 30 s (not "yaw limit reached", as first described to the owner).
  - First A3 run failed on a test bug: the simulator kept `hide_ball` from A2. Every scenario now sends all simulator settings.
- Tests (simulated robot: delay 0.15 s, smallest rate 0.05 rad/s, ball radius 20 px; mission_nav's `locomotion_manager_node` and `twist_mux` from `main`, unchanged):
  - P2-A1 aligned from -30, +8 and +30 deg, each within 15 s, ball centred within 12 px, robot output `angular.z` only and at most 0.3: PASS.
  - P2-A2 hidden ball: no motion, FAILED at 30 s: PASS.
  - P2-A3 leaving LAUNCH_ALIGN mid-turn: robot output zero and IDLE within 0.5 s: PASS.
  - P2-A4 yaw limit: PASS.
  - Full suite `colcon test --packages-select lite3_launch_seq`: 174 tests, 0 failures, 0 skipped.
- Open: T4 robustness sweep; T5 HUMAN procedures.

## 2026-11-26 | P2 | Owner decision: no full-circle search
- By: WS ("dont turn it 360, we go with your suggestion")
- Changed: none
- Why: a 360 deg search breaks SPEC 7.3 (at most 60 deg either way; zero velocity when the target is not seen), risks contact in the final cell and should not be needed: the robot faces the opening, and the camera sees about +-35 deg. A bounded sweep within +-60 deg, only when the ball is not seen at entry, stays the fallback (spec section 10 open question), to be raised with Anton and Luke only if the robot tests show the ball out of view at entry.
- Tests: none
- Open: none

## 2026-11-26 | P2 | T4: nudge-and-look near the target (controller change, owner approved)
- By: Claude Code (agent). Owner, WS, asked whether to build it: "ok follow what agents.md says is allowable"; taken as approval of this launch_seq design change (own section; SPEC 7.3 limits unchanged).
- Changed: `core/aligner.py` (near zone: one pulse sized to the error, then still until a frame received after `settle_s`; the hold counts only frames after settling; a pulse stops if the target flips side; outward nudges zero inside the yaw margin); `align_node.py` and `config/launch_seq.yaml` (`near_px` 60, `pulse_w` 0.18, `pulse_gain` 0.8, `pulse_max_s` 0.5, `settle_s` 0.6, `camera_fx_px` 460; `min_w` 0.08 -> 0.18); new `test/offline_loop.py`, `test/test_sweep.py` (P2-A5, 108 cases); `test/test_aligner.py` (+6 tests); spec sections 5 and 8; plan P2.
- Why:
  - Sweep without ROS (real detector and aligner, simulated world and robot): the spec's proportional law aligned in 44/108 cases. It stalled about 40 px off on a robot ignoring rates below 0.10-0.15 rad/s. With `min_w` raised to 0.16 it overshot at 0.25-0.4 s delay (36/108; 72/108 only with a 20 px tolerance). With the nudge: 108/108, median 3.6 s, max 5.1 s (prototype), and with the shipped implementation all 36 parameter tests pass.
  - `min_w` 0.18: with 0.08 the far zone stalled just outside `near_px` on a robot ignoring 0.15 rad/s (12 cases).
  - Gate test changes, owner please note (AGENTS.md 4.4):
    - P0-A5 `test_turn_direction_and_cap` checks each direction on a fresh aligner. The old test asked one aligner for opposite errors at the same instant, and an ongoing nudge now (correctly) does not reverse mid-pulse. Same property, every error size.
    - `test_min_rate_floor` sets `near_px` = `tolerance_px` so it still checks the proportional floor it was written for.
    - Nothing checked less; new tests cover the nudge.
  - P2-A4 (yaw limit) failed once in a full-suite run ("not FAILED within 34 s"); it passed alone and back to back with P2-A1..A3 (FAILED at 30.0 s after entry each time), and then in the full suite. Not explained. The watch window is now 40 s with the status history in the message; the pass criterion (FAILED at most 31.5 s after entry) is unchanged.
- Tests: `colcon test --packages-select lite3_launch_seq`: 217 tests, 0 failures, 0 skipped (P2-A1..A5 pass).
- Open: `pulse_w` 0.18 rad/s must be a rate the robot follows (P2-H1 logs); T5 HUMAN procedures.

## 2026-11-26 | P2 | T5: HUMAN test procedures written
- By: Claude Code (agent)
- Changed: `docs/launch_seq/plans/PLAN_P2_LAUNCH_SEQ.md` (appendix: setup, P1-H1 with the P2-H4 gyro check, P2-H1..H3, after the session).
- Why: AGENTS.md 4.3 asks for a procedure per HUMAN test. Facts used, checked on `main` 2026-11-26: `run_robot.sh` commands (`up`, `manual-mode`, `auto-mode`, `manual`, `stop`, `launch-align`); `rr rec` does not record the camera or launch_seq topics, so the procedures give their own `ros2 bag record`; `rr` runs with `ROS_DOMAIN_ID` 9 and the Fast DDS profile `src/mission_nav/tools/fastdds_robot.xml`, so launch_seq is started with the same.
- Tests: none
- Open: `/camera/color/image_raw/compressed` on the robot (seen in a bag of 2026-11-11; checked again in setup); the robot can test the code only after the branch is pushed or merged.

## 2026-11-26 | P2 | Rebased onto main; session report tool
- By: Claude Code (agent)
- Changed: branch rebased onto `origin/main` `aa68c2b` (5 incoming commits, perception only; no shared or mission_nav path, incremental build). New `tools/session_report.py`, `test/test_session_report.py`; plan P2 appendix F.
- Why: the owner has robot time in about 2 hours; the tool summarises each session bag:
  - topic rates;
  - gyro yaw and the still holds (P2-H4);
  - each LAUNCH_ALIGN attempt: result, time, error, nudges, non-yaw commands, quiet time after leaving (P2-H1..H3);
  - how often and how late the robot followed launch commands, which checks the simulation's `pulse_w` and delay assumptions.
- Tests: `colcon test --packages-select lite3_launch_seq` on the rebased branch: 217 tests, 0 failures, 0 skipped; `test_session_report.py` 6 passed (incl. a bag written and read back); flake8, pep257 clean.
- Open: the HUMAN tests.

## 2026-11-26 | P2 | Owner override: merged to main before the HUMAN gate
- By: Claude Code (agent), on WS's instruction
- Changed: `launch_seq/sphere-detector` fast-forwarded onto `main`.
- Why: WS decided to merge before the robot session (P1-H1, P2-H1..H4 not yet run) so that the robot and the other sections have the package on `main` before the freeze on 26 Nov. The P2 gate is not passed; AGENTS.md 4.3 override, logged here. Fixes found in the robot session go on a new branch from `main` (`launch_seq/robot-tuning`) and merge before the freeze. Fallbacks if the robot misbehaves: do not start launch_seq or press LAUNCH ALIGN; a config fix; or `git revert` of the launch_seq commits (never a force-push).
- Tests: `origin/main` unchanged since the rebase (`aa68c2b`), so the AUTO tests were not rerun: 217 passed on `32ee6e9` (see the entry above); `c117760` and this entry change docs only.
- Open: P2 HUMAN tests; GATE P2 entry after them.

## 2026-11-26 | P2 | Robot session guide; two AUTO failures on the laptop
- By: Claude Code (agent)
- Changed: new `docs/launch_seq/ROBOT_SESSION_GUIDE.md` (pull `main` on the robot, build, AUTO tests in domain 77 localhost-only, stack and launch_seq, checks, HUMAN tests B-E, session report, every step logged to `~/launch_seq_logs/<date>/`); plan P2 appendix A points to it.
- Why: WS asked for copy-paste commands for the robot, with results saved to log files.
- Tests: the guide's AUTO command run as written on `main` `d136168`: 223 tests, 0 errors, 2 failures, 0 skipped:
  - `test_sphere.py::test_detector_time`: 55.1 ms against 50 ms (sphere backend, not the default; laptop load).
  - `test_closed_loop` P2-A1, bearing +30: ALIGNED in 4.1 s, but the true ball position afterwards was 12.03 px from centre against 12 px. The aligner holds anywhere within `tolerance_px` of its detected centre, so a sub-pixel detector offset at the edge of the band can fail the true-position check. Not changed yet: the test is not loosened; a code fix is for the owner to decide.
- Open: the A1 edge case (proposed: hold only inside a tighter band than `tolerance_px`, report ALIGNED as now); the sphere timing.

## 2026-11-26 | P2 | Pulled, built and AUTO-tested on the robot
- By: Claude Code (agent), over ssh on WS's instruction
- Changed: robot workspace `~/hegotthatdawginhim` fast-forwarded `aa68c2b..d136168` (only launch_seq files; it was clean, on `main`, with no ROS process running). Built `--packages-up-to lite3_launch_seq` (6 packages, 0 failures). Guide step 9: copy whole folders with scp (the `folder/.` form is refused by OpenSSH 8.9 scp).
- Tests: on the robot (ASUS NUC, `main` `d136168`, ROS_DOMAIN_ID 77, localhost only): `colcon test --packages-select lite3_launch_seq`: 223 tests, 0 errors, 0 failures, 0 skipped, 2 min 17 s. The two laptop failures of the guide entry (sphere timing, A1 edge case) did not occur on the robot. Logs: robot `~/launch_seq_logs/20261126/01_pull.log`, `02_build.log`, `03_auto_tests.log`, copied to the laptop `~/sphere_data/robot_logs/20261126/`.
- Open: the HUMAN tests; the A1 edge case seen on the laptop.

## 2026-11-26 | P2 | Camera: compressed, and subscribed only in LAUNCH_ALIGN
- By: Claude Code (agent), on WS's instruction ("this program should do something similar" to perception, which reads only the compressed RGB stream)
- Changed: `align_node.py` subscribes to the camera on entering STATE_LAUNCH_ALIGN and unsubscribes on leaving (frames outside the state are dropped; frame time reset on entry, so the first frames after entry count as fresh, and until they arrive the aligner holds still as SEARCHING, "camera or IMU input stale"). `config/launch_seq.yaml` `image_transport: compressed` (was raw). Tests: `test_align_node.py` publishes JPEG and checks the camera subscription count (0 while IDLE, 1 in LAUNCH_ALIGN, 0 after leaving); `test_align_node_yolo.py` overrides `image_transport: raw`, so the raw path stays tested; `sim_robot.py` also publishes `/compressed`. Guide step 5: checks the compressed camera rate, the IMU rate and that nothing reads the raw camera.
- Why: on the robot, with launch_seq running (raw subscription, about 0.9 MB per frame from the motion board through `lite3_domain_bridge_9`) and a bag recording, `/imu/data` and `/joint_states` fell to 1-14 Hz, the camera to 0.7 Hz, ping to the board 27-97 ms; mission_nav logged "no IMU sample" 22 times. With launch_seq stopped: IMU 200 Hz, joint states 198 Hz, compressed camera 25 Hz, ping 3 ms (`~/launch_seq_logs/20261126/10_rate_test_without_launch_seq.log` on the robot). No alignment was run in that state. The depth topics (3.4 MB per point cloud) had no subscriber and are not used.
- Tests: laptop, `colcon test --packages-select lite3_launch_seq`: 223 tests, 1 failure: `test_sphere.py::test_detector_time` 55.7 ms against 50 ms (sphere backend, not used; passed on the robot). All node, closed-loop (A1-A4) and sweep tests pass with compressed images.
- Open: rerun on the robot after deployment; confirm IMU about 200 Hz with launch_seq running, and in LAUNCH_ALIGN.

## 2026-11-26 | P2 | Merged the camera fix; rates on the robot with it running
- By: Claude Code (agent), on WS's instruction ("Merge to main, pull on robot")
- Changed: `main` fast-forwarded `d136168..96dbe5a` (main had not moved; AUTO tests as in the entry above). Robot pulled `96dbe5a`, rebuilt `lite3_launch_seq`, launch_seq restarted.
- Tests: on the robot, launch_seq running and IDLE, stack up: camera subscriptions raw 0, compressed 0; `/imu/data` 179 Hz, `/joint_states` 175 Hz, compressed camera 16.8 Hz while `ros2 topic hz` itself read it; ping to the board 2-27 ms (`12_rates_with_fixed_launch_seq.log`). Not yet measured: the rates while in LAUNCH_ALIGN (needs `rr launch-align`, which moves the robot: WS).
- Open: P2 HUMAN tests; check `/imu/data` stays near 200 Hz during the first alignment (session report).

## 2026-11-26 | P2 | Robot session 2: launch file forced the raw camera; fixed
- By: Claude Code (agent); robot operated by WS
- Found: the first `rr launch-align` of the session (15:44 UTC) entered LAUNCH_ALIGN. launch_seq stayed SEARCHING "camera or IMU input stale" and reported FAILED at 30 s, with no turn commanded. Cause: `launch/launch_seq.launch.py` declared `image_transport` with default `raw` and passed it after the config, so the config's `compressed` (`96dbe5a`) never applied. Raw frames arrive at about 1 Hz from the motion board, too slow for `input_timeout_s` 0.5. The node tests started the node with the config directly, so they missed it.
- Changed: the launch file passes `image_transport` only when it is given (default empty, so the config decides). New `test/test_launch_file.py` starts the shipped launch file and checks the node's `image_transport` equals the config's. Manual check: no argument gives `compressed`; `image_transport:=raw` gives `raw`.
- Session notes: the bag recording with the camera dropped `/imu/data` to 22 Hz, so recordings now leave the camera out (launch_seq's 2 Hz debug image stays in). `rr manual-mode` and `rr auto-mode` hung at the alias step every time; the `pkill` workaround freed them. An accidental remote e-stop at about 15:52 came before any launch-align, so launch_seq did nothing. A second try with launch_seq restarted with `image_transport:=compressed` (bag `p2_h1_0_2_1551`) is not yet read: the robot was disconnected before the recording was closed.
- Tests: `test_launch_file.py`, flake8 and pep257 pass. Full suite to be run before merging.
- Open: P2 HUMAN tests still to do; read `p2_h1_0_2_1551` (reindex if not closed); merge the launch fix to `main` (owner).

## 2026-11-27 | P1-Y | Y9: colour-blind ball model is the default; camera resubscribe crash fixed
- By: Claude Code (agent), on WS's instruction (ball may be blue, red, green, pink, yellow or white; "Retrain YOLO, colour-blind"; recolour digitally, no footage of other colours)
- Changed:
  - `tools/recolour.py` (Y9a) recolours only the labelled ball (unit tests in `test_tools.py`). `tools/train_ball.py` gains `--init`.
  - New model `models/ball_mc_y11n_416_openvino/`, fine-tuned 25 epochs from `ball_y11n_416` on `~/sphere_data/ds_mc` (868 real plus 504 recoloured training images), val mAP50 0.995. Listed in `tools/models.yaml`.
  - Config: `detector_backend: yolo`, `yolo.model: ball_mc_y11n_416_openvino`.
  - Tests: `test_sphere.py::test_config_selects_colour` became `test_config_selects_colour_blind_yolo` (the default changed by owner decision). `test_align_node.py` (P0-A6) now runs the node with `detector_backend: colour`, because its drawn disc is the colour detector's target; its pass criteria are unchanged, and YOLO in the node stays covered by P1Y-A5 and the closed-loop tests.
  - `align_node.py`: the camera subscription gets its own callback group per entry, and the spin loop continues on `InvalidHandle`. New `test/test_camera_resubscribe.py`: 25 enter/leave cycles at 60 Hz images, then ALIGNING again. It fails on the old node and passes on the fixed one (4 of 4 runs).
- Why: the colour detector cannot follow several colours (any hue: 72-100 % false detections on ball-free clips; plan P1-Y addendum). The crash: on leaving STATE_LAUNCH_ALIGN the camera subscription is destroyed (`96dbe5a`, on `main` and the robot); rclpy's executor could still hold a frame for it, and taking it raised `InvalidHandle` and ended `spin()`, killing align_node. Seen in the full suite after the switch to yolo (slower detection made it likelier).
- Tests:
  - Held-out Arena B clips (`tools/compare_heldout.py`, yolo with Hough refinement), new model against old:
    - real ball: 118/118, 0.59 px (old 118/118, 0.74 px);
    - real ball-free: 0/253 false (old 1/253);
    - recoloured red, green, pink, yellow and white: each 118/118, median error 0.54-0.75 px (old model: red, green and yellow 0/118, pink 17/118, white 118/118);
    - 38-42 ms per frame on the laptop.
  - P1Y-A6, A7 and A8 PASS. Full suite: 231 tests, 1 failure: `test_sphere.py::test_detector_time` 55.2 ms against 50 ms (sphere backend, not used; laptop; it passed on the robot).
- Open:
  - The held-out colours are recoloured by the same method as the training copies, so these numbers are optimistic. Real footage of a non-blue ball, especially white, is the real test.
  - YOLO time on the NUC is not measured.
  - Merge to `main` and pull on the robot (owner).
  - The model adds about 10 MB to git history (committed locally; push on the owner's word).

## 2026-11-27 | P2 | Owner override: merged robot-tuning with two laptop timing failures
- By: Claude Code (agent), on WS's instruction ("Merge now as an override")
- Changed: `launch_seq/robot-tuning-2` (the rebase of `launch_seq/robot-tuning` onto `main` `8c3ff94`; pushed under a new name because the force-push was refused) fast-forwarded onto `main`. It contains the launch-file fix (`image_transport` from the config), the camera-resubscribe crash fix, the colour-blind ball model as default (Y9) and the recolour tool.
- Why: `main` and the robot had the launch-file bug (alignment cannot work on the robot: raw camera at about 1 Hz, "input stale") and the crash on leaving STATE_LAUNCH_ALIGN. Competition day, and the robot was not reachable for the agreed robot test run.
- Tests: laptop, on the merged commit: 231 tests, 2 failures. Both are the 30 s timeout checks, `test_closed_loop.py` P2-A2 (31.76 s against 31.5 s) and `test_closed_loop_yaw_limit.py` P2-A4 (31.78 s).
  - The same two fail on `e667e74`, the pre-rebase code that passed them on 2026-11-27 before the laptop ran on battery: checked in a separate worktree. So neither the merge nor mission_nav's new commits cause them.
  - launch_seq's own log puts FAILED 30.02-30.09 s after entry. Run alone, outside the test chain, it fails at 30.06 s.
  - In the chain the test's "enter" message reached the nodes about 1.5 s after it was sent, and in A4 the probe also fell about 1.6 s behind. Two attempts to change the test harness did not fix it and were undone. The tests are unchanged.
  - The `test_sphere.py::test_detector_time` timing test passed in this run.
- Open: run the AUTO suite on the robot (the owner's verification step; it passed there in 2 min 17 s on 2026-11-26). Then pull `main` on the robot, rebuild, and check launch_seq runs `image_transport` compressed, `detector_backend` yolo, IMU about 200 Hz. Delete the stale remote branch `launch_seq/robot-tuning` after this merge.

## 2026-11-27 | P2 | First alignment on the robot; gyro heading fails P2-H4, orientation heading added
- By: Claude Code (agent); robot operated by WS
- Robot state: `main` `04d60b0` (includes `213a771`), built. AUTO tests on the robot (ROS_DOMAIN_ID 77, localhost only, stack up, perception off): **231 tests, 0 failures, 0 skipped** (2 min 42 s). This is the owner's verification step for the merge override of 2026-11-27.
- Found on the robot:
  - The **front camera now sends 1280x720**, `camera_info` fx 690 (about 86 deg wide), not 640x480 and 69.6 deg (`docs/SPEC.md` 3). The run below used a temporary config copy with `camera_fx_px: 690` (owner approval); the shipped config still has 460.
  - **Perception running** (3 compressed front-camera readers plus side cameras): `/imu/data` 11 Hz, load 13 on 10 cores. With perception stopped: IMU 182 Hz, joint states 177 Hz, camera 27.5 Hz.
  - YOLO (`ball_mc_y11n_416_openvino`) on the NUC: 21-25 ms per frame, model load 0.26-0.84 s. It missed the ball while a person's hand and leg covered it, and found it in every frame once the view was clear (r about 33 px at 1280x720). The colour detector locked onto the ball's floor reflection.
  - `rr manual-mode` / `rr auto-mode` run with `< /dev/null` completed normally. In a terminal, the alias's `bash -ic` was in state T (stopped by job control), so `timeout`'s SIGTERM could not end it.
- **P2-H1 run (ball about 9 deg left, bag `p2_h1_l9_1_2021`):** ALIGNED in 8.5 s, final `error_px` 6, 3 nudges, largest command 0.18 rad/s, yaw only, no launch_seq command after leaving. IMU orientation yaw -4.7 to +3.8 deg (8.5 deg left); about 11 deg commanded.
- **P2-H4 FAILED for the gyro heading:** `angular_velocity.z` integrated over the same run gives +0.7 deg against the 8.5 deg turn (x +1.4, y +2.4 deg). The gyro-integrated heading would not enforce the 60 deg limit.
- Changed:
  - `core/heading.py`: `OrientationHeading` (yaw from the IMU quaternion, unwrapped, relative to entry; the all-zero quaternion is ignored).
  - `align_node`: parameter `heading_source` (`orientation` default, `gyro` kept).
  - The simulated robot publishes its orientation; `offline_loop` uses the orientation heading. Node tests publish a valid level orientation.
  - New tests in `test_heading.py`.
- Tests (laptop, mains): 234 tests; only `test_sphere.py::test_detector_time` failed (52.5 ms against 50 ms, unused backend). Closed loop P2-A1 to A4, including the yaw limit, pass with the orientation heading. flake8 and pep257 clean.
- Open:
  - Repeat P2-H1 on the robot with the orientation heading, and check P2-H4: orientation yaw against the floor-mark angle.
  - Read fx from `camera_info` instead of the config (owner to approve).
  - `docs/SPEC.md` section 3 camera facts are shared: propose the update.
  - Tell perception about the IMU drop while perception runs.

## 2026-11-27 | P2 | Merged the orientation heading to main
- By: Claude Code (agent), on WS's instruction ("Merge and update robot")
- Changed: `launch_seq/robot-tuning-3` (the rebase of `robot-tuning-2` onto `main` `574f118`, perception-only incoming changes) fast-forwarded onto `main`.
- Tests:
  - On the robot, commit `dff97d9`: **234 tests, 0 failures, 0 skipped**.
  - On the laptop, same commit: 2 failures, the known laptop timing ones: P2-A2 and `test_sphere.py::test_detector_time` (see the override entry of 2026-11-27).
  - This entry is docs only, added after those runs.
- Open: repeat P2-H1 and do P2-H4 on the robot with the orientation heading.

## 2026-11-27 | P2 | Robot run with the orientation heading; session ended by owner
- By: Claude Code (agent); robot operated by WS
- Setup: robot on `main` `87b5273`, launch_seq with `heading_source: orientation` and, through a temporary config copy, `camera_fx_px: 690` (camera 1280x720). Detector yolo (`ball_mc_y11n_416_openvino`); the ball looked cyan. Perception off.
- **P2-H1 run (ball about 37 deg left, bag `p2_h1_l37_1_2037`):**
  - ALIGNED, final `error_px` 0.16, 4 nudges, largest command 0.30 rad/s, yaw only, no launch_seq command after leaving.
  - **Time 19.3 s against 15 s: FAIL on time.** The model lost the ball 21 times ("target not detected"); each loss cleared the hold, so reaching the 1 s centred hold took repeated tries.
- **P2-H4 (orientation heading):** orientation yaw -30.2 to +3.8 deg, a 34.0 deg turn. The camera put the start at about 37 deg (525 px at fx 690); the run ended centred. 3 deg apart, within 5 deg: PASS, with the camera as the reference instead of floor marks. In this run `angular_velocity.z` integrated to +34.2 deg, against 0.7 deg in the 9 deg run: the gyro rate is unreliable from run to run, so the orientation stays the heading source.
- Owner decision: stop the session here. Not tuned: `detection_timeout_s` 0.3 to 0.6 s, `yolo.min_score` (check against the ball-free clips), retraining on robot-camera frames.
- Open (for the run):
  - **launch_seq is not started by `rr up`.** Start it by hand with focal length 690 until the config or the camera_info fix is in:
    `sed 's/^\(\s*camera_fx_px:\s*\)[0-9.]*/\1690.0/' install/lite3_launch_seq/share/lite3_launch_seq/config/launch_seq.yaml > /tmp/launch_seq_fx690.yaml && ros2 launch lite3_launch_seq launch_seq.launch.py config:=/tmp/launch_seq_fx690.yaml`
  - Perception running drops the IMU to 11 Hz (tell Anton).
  - P2-H2 and P2-H3 not run on the robot.
- Data on the laptop: `~/sphere_data/launch_seq_logs/20261126/` and `~/sphere_data/launch_seq_bags/` (`p2_h1_l9_1_2021`, `p2_h1_l37_1_2037`, `p2_h1_0_2_1551`).

## 2026-11-27 | P2 | Focal length from camera_info; automatic launch on arrival requested
- By: Claude Code (agent), on WS's instruction (owner: "launch sequence should start when it reaches the end point automatically")
- Found: mission_nav already has `launch_align_on_arrival` in `lite3_mission/config/mission_nav.yaml`, read at start-up, `false` by the owner decision of 2026-11-26. The contract (`docs/SPEC.md` 7.3) says operator command only. Turning it on is mission_nav's file and a shared contract change. Requested in `proposals/2026-11-27_competition_handover/README.md` section 2.0, together with starting launch_seq at `rr up` (section 2.1).
- Changed: `align_node` subscribes to `camera_info_topic` (default `/camera/color/camera_info`) with the camera, only in LAUNCH_ALIGN. Each detection is rescaled to the reference camera (`camera_fx_px` 460, 640 px, the camera the pixel settings were tuned for) by `camera_fx_px / fx`, via `to_reference()`. So the 1280x720 camera (fx 690) needs no config copy any more. Without camera_info the pixels are used as they are. `/launch_seq/status` `error_px` is in reference pixels.
- Tests: new `test_reference_scale.py` (2) and `test_camera_info.py` (fx 920 halves `error_px` 160 to 80): pass. Laptop full suite: the known laptop timing failures only (P2-A2, P2-A4, sphere timing). Robot run to follow.
- Open: the owners' agreement and Luke's change (sections 2.0 and 2.1 of the note).

## 2026-11-27 | P2 | Final handover: automatic alignment on arrival, dashboard button as fallback
- By: Claude Code (agent), on WS's instruction
- Owner decisions: alignment starts automatically on arrival in the final cell (mission_nav's `launch_align_on_arrival: true`); the dashboard's LAUNCH ALIGN button (`rr launch-align`) is the manual fallback. Checked in the dashboard code: its preconditions (mission FINISHING, MANUAL or PAUSED, and launch_seq seen) fit launch_seq as it is, so launch_seq needs no change.
- Changed: `proposals/2026-11-27_final_handover/README.md` (requests to mission_nav and perception, the workflow, known limits). The hand-started launch_seq on the robot was stopped so it cannot clash with one started by `rr up`. Robot left on `main` `b059a81`, mission PAUSED, no local changes.
- Tests: none new.
- Open:
  - Luke: `launch_align_on_arrival: true`; launch_seq in `rr up` / `rr down`; the rr mode hang.
  - All owners: `docs/SPEC.md` 7.3 rows.
  - Anton: IMU load and the camera facts in SPEC 3.
  - launch_seq, not run on the robot (owner's decision): P2-H2, P2-H3, and one alignment with the camera_info scaling.
