# What we tried: approaches that failed, changed or made the cut

The other documents in this folder describe what ran on the robot. This one records the route there: the ideas that were prototyped, how each was tested, why most were dropped or reshaped, and which ones survived. Every result here comes from the section history (`../HISTORY_PERCEPTION.md`) or the test logs (`../logs/`), on the recorded walks A (tuning) and B (held out) unless stated.

## 1. At a glance

| Approach | Outcome | In one line |
|---|---|---|
| VLM boxes placed in 3D by the lidar ("scene boxes") | **Final** | The idea that solved scenes: 4 of 4 scene cells on walk B, against 1 of 4 from whole-cell VLM queries |
| A VLM as the labeller for detector training data | **Final** | 1,821 training frames at about US$0.0004 each; survivor AP50 went from 0.001 (COCO) to 0.744 |
| Mount calibration by aligning lidar depth edges with image edges | **Partly** | The automatic fit worked on the first mounts; on the final mounts it preferred a wrong yaw, so the owner picked angles from sweep collages |
| Survivor checks from geometry (height, cut-off, seen through a gap, above the wall) | **Final** | Built one at a time from real false positives; no real person accepted on the held-out walk |
| Blind-zone fallback: ray-cast to the wall on the SLAM map | **Final** | Placed prints the lidar cannot see; the simpler floor-ray idea put them a cell away |
| Offline hint simulator for tuning | **Final** (tool) | A parameter sweep in seconds instead of a 5-minute replay per setting; false hints halved |
| "People sweep": label only the leftovers | **Final** (tool) | Turned an impossible annotation job (people walking past all the time) into labelling 4 images |
| Bag-first testing against hand-written ground truth | **Final** | Robot time was scarce; every gate from P2 to P6 ran on two recorded walks |
| zxing-cpp for QR | **Final** | The apt OpenCV cannot decode QR at all; zxing matched the best decoder at 1/40 of its cost |
| QR full-frame scan independent of the detector | **Final** | Codes are read even if the detector or its network link fails |
| Detector on the workstation, frames relayed by stamp | **Final** | Freed about 1.2 NUC cores in competition runs |
| Cell-only VLM prompts | Failed | Traded neighbour leaks for missed scenes |
| Whole-cell VLM queries as the main scene source | Demoted | Kept for items and survivors in a cell; scenes moved to scene boxes |
| Per-camera VLM requests instead of one mosaic | Rejected | No more accurate, three times the queries |
| Retrained detector with relabelled stairs (P8s) | Not deployed | Better stairs, worse survivors (the scored class) |
| Six-class detector with "slots" (P8b) | Not deployed | Curtain AP50 dropped 0.051, just past the agreed 0.05 limit |
| Course-VLM-only scene understanding (rate-limited server) | Built, then reverted | Sparse, coverage-selected and targeted queries; 3 of 4 scenes at best; cloud VLM allowed again on the day |
| Asynchronous DDS publishing | Parked | Passed every test, but the gain on the robot was unproven the day before the competition |
| Confirmation dialogs in the dashboard | Removed | They cost seconds in a six-minute run |
| Dual-homed laptop (robot hotspot and course network at once) | Dropped | Windows and WSL routing and DDS discovery over two interfaces, untestable in time |

## 2. The interesting ones

### 2.1 Placing VLM answers with the lidar (final)

**Problem.** Scenes are rooms of miniature props; no detector existed for them and there was no time to train one. The first design asked a VLM about one cell at a time: when the robot passed a cell, a mosaic of its views went to the VLM, which answered "kitchen, utensils, flammable". On walk B the robot passed three of the four scene cells without entering them, and views through doorways showed the neighbour's props. Cell queries resolved one scene of four.

**Idea.** Stop asking the VLM *where* things are; ask it only *what* is in a frame, with a box around each prop, hazard sign and printed person and the scene each suggests. Then send those boxes through the same lidar fusion as the detector's boxes, so every prop lands in the cell where it physically stands, whichever cell the robot was in.

**What it took.**
- A box prompt and reply schema; 3 cameras at 1 Hz, about US$0.09 a minute, 8 workers to keep up with 1-3 s replies.
- Lidar scans kept for 5 s so a late reply still finds the scan of its frame.
- A scene **assignment** over the whole arena, since each scene type occurs once: (votes, cell, scene) in falling order, each cell and scene used once. Without it, a neighbour of the true cell led for a while with up to 11 votes, so a scene needs 4 votes to lead and 15 to be confirmed.

**Result.** On the recorded answers: walk B 4 of 4 scene cells right and walk A 2 of 4, with no false cell; cell queries alone gave 1 and 0. It became the default scene source on 24 Nov and ran at the competition.

### 2.2 A VLM as the annotator (final)

**Problem.** The COCO detector boxes the *person inside* a printed sheet, not the sheet; it knows no QR codes, curtains, stairs or rubble; and it fires on spectators. A fine-tuned model needed thousands of boxes, with two days left.

**Original plan.** Auto-label with an open-vocabulary detector (YOLO-World or Grounding DINO) on the workstation, then check by hand.

**What was done instead.** The cloud VLM drew the boxes (`tools/gemini_label.py`). A 50-image pilot first: the cheap model boxed hazard triangles as QR codes and a stage outside the arena as terrain; a tighter prompt removed most of it. Then the cheap model for 1,821 training frames (about US$0.0004 each) and a stronger one for the 310 held-out frames. Every held-out survivor and QR label was reviewed by hand (`tools/label_review.py`), training labels spot-checked.

**One correction that mattered.** Stairs looked weak (AP50 0.35). The labels, not the model, were at fault: the VLM boxed whole frames on head-on views and tiny distant staircases. Relabelling to one convention (the steps only, nothing under 2% of the image) raised stairs AP50 on walk B to 0.77 *with the same model*.

**Result.** Survivor AP50 0.744 against 0.001, QR 0.995, all classes trained in 1.7 h on a GTX 980. Deployed on 24 Nov.

### 2.3 Calibrating camera mounts from edges (partly)

**Problem.** The side cameras were the team's own, on brackets; a few degrees of error moves a box's lidar points off the object.

**Idea.** No calibration target: project the lidar into the image and search the mount rotation that best aligns lidar *depth* edges (a box in front of a wall) with image edges, over several frames at four standing poses (`tools/overlay.py --fit`). Translation comes from a tape measure, since it is barely constrained at 1-3 m.

**What worked.** On the first mounts (20 Nov) the fit agreed across frames within about 1.5 deg. It also settled a calibration question: three ways to calibrate the right camera's intrinsics were scored by the same edge alignment, and copying the left camera's full-coverage calibration beat the right camera's own fit (its board views could not separate focal length from distortion).

**What failed.** The mounts moved during the 23 Nov walks (each walk now has its own fitted mounts). On the rebuilt mounts of 26 Nov, single-frame fits spread 3-7 deg and the score preferred a wrong right-camera yaw. The fix was human: 3 x 3 collages of pitch and yaw around the fit at four poses, and the owner picked the values where points sat on edges. The fit gave the starting point; a person gave the answer.

### 2.4 Rejecting people who are not survivors (final, built iteratively)

The arena walls are 0.55 m tall, about the side cameras' height, so spectators, marshals and teammates are always in view, and a person detector fires on them. Lidar does not help directly: a person behind a wall is placed *on* the wall. Each check was added after a specific false positive on walk A:

| False positive found | Check added |
|---|---|
| A standing spectator, placed on the wall in front of them | Box top projected to the target's range must be under 0.6 m |
| The legs of a helper standing close (box cut off by the image top, so the top looked low) | Reject boxes touching the image top |
| A person seated outside, seen between two panels; the nearest cluster was a panel edge | At least 35% of the box's lidar points must be near the target's range |
| A head over a panel 0.4 m away (walk B, found late and fixed on walk A data only) | Box bottom at the target's range must be under 0.45 m |

Finding these needed a tool, because people walked past throughout walk A. **The people sweep** turned annotation round: prints are few and their positions known, so every survivor track that would vote and is *not* near a print is a candidate. That left four images to label instead of timing every passer-by. Result on the held-out walk: no real person produced a valid survivor track.

### 2.5 The lidar's blind zone (final, second idea)

The lidar, pitched 15 deg down, sees almost nothing low and close to the side cameras. A print low on a wall 0.35 m away was detected 30 times on walk A and never placed.

- **First idea, rejected:** use the box bottom's floor hit as the position. The box was cut off by the image bottom, so the floor hit was 0.82 m away instead of 0.35 m, past the wall, one cell off.
- **Second idea, rejected:** put it in the robot's current cell. Right here, wrong whenever the robot stands near a cell edge facing a neighbour's wall.
- **Adopted:** the floor hit only *bounds* the distance; a ray along the box's bearing across the SLAM occupancy grid finds the wall it hangs on, and the point is backed off 0.1 m towards the camera so the margin rule keeps it on the right side. On walk A all 40 placements were right; later QR decodes used the same fallback.

### 2.6 Tuning hints offline (final)

Navigation needed curtain, stairs and terrain hints early and few. A replay of walk B takes about five minutes per setting. The **hint simulator** feeds the recorded located detections through the reporter's own tracker and hint logic offline, checked for parity with a live replay (same hint keys, message counts within 5). A sweep over persistence, window and score floors took minutes: 4 sightings and a 0.55 terrain floor halved false hint IDs on walk B (15 to 7) with every true feature still hinted and the first hint at most 1 s later. Five sightings were rejected: fewer false hints, but up to 2.6 s later, about a metre of walking before a stairs or curtain hint.

### 2.7 Living with a rate-limited VLM (built, then reverted)

On 26 Nov the rule changed: only the course VLM server for scene detection. Scene boxes had come from the cloud VLM. The course server took one request at a time per group, refused one starting within about 2 s of the last, answered cell queries in a median of 6.5 s (p95 17-19 s), and kept working on requests a client had abandoned, so a client timeout below its own 30 s limit blocked the next queries. Scene boxes at the old rate were impossible (10-20 times fewer answers). Three ways to spend a small query budget were built and measured:

| Selection | Idea | Walk B scene cells (right / wrong / missing) |
|---|---|---|
| Uniform sparse | Front camera every 2-8 s | 3 / 0 / 1 on every offset; no false cell even at 1 vote |
| Line-of-sight coverage (owner's idea) | Query a camera only when it looks along a grid row or column and adds unseen cells | 2 / 0 / 2 on course answers |
| Targeted (P9b) | When a survivor or QR code is placed in a cell with no scene, send the buffered frame that best views that cell, from any camera | Gain untested: walk B's survivor cells were already found, walk A's pose fails before its survivor |

Uniform sampling of the front camera won, with a request gate (one in progress, 2.5 s apart, box requests first) and a 35 s timeout. A live replay on the course server got 3 of 4 scenes and every task but M01 (walk B's task file used a pre-v6.4 label, `medical_kit`). The course server's boxes were good where it gave them; its missing scene was one no front-camera frame of walk B ever sees.

On the morning of the competition all three owners agreed the cloud VLM could be used again. A standby branch, prepared the day before, restored scene understanding exactly as before 26 Nov in a fast-forward merge. The course-only work (gate, pixel box format, tilt check, pinned scans, targeted queries) did not make the final cut; the benchmark tools and findings remain in `../logs/2026-11-26_COURSE_*`.

## 3. Other experiments, by area

### Detection

- **Lower the threshold instead of fine-tuning.** Considered after the COCO model missed prints on walk A; dropped once the P8 model existed.
- **P8s, relabelled stairs (not deployed).** Rule set before the run: deploy only if at least as good on every class. Stairs AP50 0.77 to 0.88, but survivor 0.744 to 0.690. Survivor is the scored class, and the deployed model already found every head-on staircase on walk B. Kept the old model.
- **P8b, a sixth class "slots" (not deployed).** Slots recall 0.66, precision 0.92, but curtain AP50 dropped 0.051, past the agreed 0.05. The colour-based **tape finder** and the new hint kinds from the same phase did ship.
- **INT8.** As accurate as FP32 (survivor recall 5 points higher) at half the inference time; kept as the onboard fallback behind the workstation detector.
- **Open-vocabulary detector on the robot (YOLO-World, YOLOE).** Rejected before any code: slower on CPU, and fine-tuning covered our classes.
- **Ultralytics on the robot.** Rejected: it pulls in PyTorch, NumPy 2 and pip OpenCV, which would replace the system packages under every ROS node. Our own pre- and post-processing, checked against Ultralytics for parity.

### QR

- **OpenCV `QRCodeDetector`.** The Ubuntu build has no QUIRC: it finds codes and never decodes them. Pip OpenCV with QUIRC decoded 44 of 2,364 frames at 1x; WeChat 133 at 70 ms; **zxing-cpp 133 at 8 ms**, no wrong text from any of them.
- **Decode only when the detector sees a code.** The original design. Replaced by a full-frame scan on every camera, because zxing finds codes by itself, and QR reading should not depend on the detector model or its network link. The detector's boxes became a second path for small codes (crop and upscale).
- **Reading long messages from bag frames.** A 10 cm code with a 27-character message never decoded from the bags' JPEG side frames, whatever the crop, upscale or binariser; one-letter codes did. Live frames are raw, so the bag test is the harder case. It shaped the gate: 10 cm codes only.

### Scenes and the cell map

- **Cell-only prompts (failed).** Two prompt versions asked the VLM to judge only the robot's own cell, then only props within about half a metre. They cut neighbour leaks but missed the real market (2 of 6). Not adopted; the fix moved to geometry (open-view check) and then to scene boxes.
- **Open-view check (final, after two bugs).** A ray along each camera across the occupancy grid drops views that look out through a doorway. Two bugs found from saved mosaics: side frames arrived slightly ahead of the latest TF, so the check failed silently and kept the view; and a prop in the next cell counted as a wall. Fixed with a short TF tolerance and "only the queried cell's walls close a view".
- **One query resolves a scene (changed).** A stress test at 2x speed showed one leaking query was enough to submit a wrong scene; two different queries became the rule, with provisional submissions so one-query scenes are not lost.
- **Pose-jump guard (final).** When SLAM failed on walk A the pose ran 100 m away; the reporter queried about 50 cells like (-99, 16) and submitted a survivor there. A speed check now distrusts the pose until it has been sane for 10 s.

### Infrastructure

- **A ROS action for VLM queries.** The first interface design; replaced in P0 by topics, so the reporter never waits and each backend answers on its own.
- **Launch `respawn` for a dead camera driver.** Useless: the driver does not exit when its device disappears, it only stops publishing. A supervisor that watches each side's `camera_info` replaced it.
- **A camera-status topic for navigation.** Rejected as a contract change close to the freeze; a lost camera's side is requested with the existing SECOND_VIEW request and a target point.
- **Asynchronous publishing (parked).** Proposed after transforms arrived 7-14 s late at the robot while the dashboard was connected over Wi-Fi. Both modes passed the full suites, but the gain was unproven. The dashboard switched to best-effort readers instead; whether that removed the lag was not confirmed on the robot.

### Dashboard

- **Foxglove, a web page, an rqt perspective.** Rejected for PyQt5, already installed: no new dependencies, and ssh commands built in.
- **Publishing commands over DDS.** Rejected: the robot's domain bridge fixes `/simple_cmd`'s durability from its first publisher, so a laptop publisher could break the robot's own commands. Everything goes over ssh.
- **Confirmations and typed GO.** Built, used once on the robot, removed: preconditions now mark a button amber and explain why, but never block.
- **Reliable subscriptions for TF and the map.** Changed to best effort after the late-transform symptom above; the latched map is fetched once with a reliable subscription that is then dropped.

## 4. Design ideas dropped before code

From the spec's list of rejected designs (`../SPEC_PERCEPTION.md` section 17), with the original reasons:

| Idea | Why not |
|---|---|
| VLM queries triggered by detected toy furniture | One scene per cell makes the cell the query unit; needs a detector class for every prop |
| Scenes from detected object classes via a lookup table | About 20 box-labelled classes from arena data that did not exist yet |
| A local scene classifier, or CLIP zero-shot | Another model to train; CLIP heavier on CPU and unproven on toy props (kept as plan B, never needed) |
| Reading the task text with a VLM at run time | Targets are written into the config before the run, which the organisers allowed |
| Room polygons, a per-room Bayes filter | Replaced by the cell grid and votes |
| Depth-consistency test for survivors | Deferred behind the height checks and the VLM's printed-person flag; never needed |
| Pausing the robot to take frames | Global-shutter side cameras and the front camera give usable frames while walking; frames are picked by lowest IMU rate instead |
| Moving fusion, QR or the reporter to the workstation | They need the lidar cloud, full-resolution frames or frame buffers, too large for Wi-Fi |
| Local standby detector with automatic failover | About half a day of work; the detection-loss alert and a manual relaunch were enough |

## 5. What the experiments taught

- **Measure on recorded data before deciding.** Nearly every choice above was settled by a number on walk A or B, not by argument: decoders, prompts, mosaic layouts, thresholds, models.
- **Set the deployment rule before training.** "At least as good on every class" kept two tempting models off the robot, both for good reasons.
- **Geometry beats prompting for "where".** Asking the VLM to place things failed twice; asking it "what" and letting the lidar answer "where" worked.
- **Keep a person in the loop where the score is weak.** The mount fit and the VLM labels both needed a human pass; tooling made that pass minutes instead of hours.
- **Prepare the fallback branch before you need it.** The cloud VLM came back on competition morning as a fast-forward merge, not a rewrite.
