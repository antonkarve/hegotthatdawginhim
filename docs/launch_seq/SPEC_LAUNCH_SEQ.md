# Launch_seq Section Specification

Owner: WS. Section spec for launch alignment. The shared contract (`docs/SPEC.md` section 7) wins over this file wherever they differ. `UNVERIFIED` marks a fact not yet checked on the robot or against the real target.

## 1. Scope

**Scope decision (owner, 2026-11-25):** launch_seq ignores the drone. Its only job is to turn the robot on the spot, in the final cell, until the **sphere** that marks the target is centred horizontally in the front colour image, and then to report that it is aligned. No flight, launcher or Raspberry Pi work is part of this section.

In scope:

- Detecting the sphere in the front colour image (`/camera/color/image_raw`).
- Turning the robot about its vertical axis (yaw only) through mission_nav's velocity mux (`/launch_seq/cmd_vel`) until the sphere's centre is at the image centre.
- Reporting progress and the result on `/launch_seq/status` (`lite3_interfaces/LaunchStatus`).
- A debug image for the laptop.

Out of scope: reaching the final cell, facing its opening, entering and leaving STATE_LAUNCH_ALIGN, the velocity mux, gaits (all mission_nav); the drone.

## 2. The target

| Property | Value | Status |
|---|---|---|
| Object | A round sphere (globe) on a thin tripod stand, beyond the final cell's opening | Owner, 2026-11-26 (photo in the hall, `test/fixtures/sphere_hall_640.jpg`) |
| Colour | Glowing **blue**, guaranteed in the competition (light inside; HSV about (120, 100, 228) in the owner's arena clips) | Owner, 2026-11-26 |
| Size | 1.2 m diameter | Owner, 2026-11-26 |
| Distance from the launch box | About 20 m; the robot stops on the launch box within 0.3 m. Ball radius in the robot camera about 14 px (fx 460, computed); 31 px in the owner's phone clips from the launch box | Owner, 2026-11-26; robot size UNVERIFIED |
| Height above the floor | TODO(launch_seq) | UNVERIFIED |
| Number of balloons in view | Assumed one target balloon; other balloons or objects of the same colour may be in view | UNVERIFIED |
| Motion | May sway (indoor air currents, booklet v6.4 J.4); assumed tethered | UNVERIFIED |

Geometry check for the starting values below: at 640 x 480, colour HFOV 69.6 deg (`docs/SPEC.md` section 3), fx is about 460 px, so 1 deg of yaw near the centre is about 8 px. A 0.3 m balloon at 5 m is about 28 px wide.

## 3. Package and code layout

```
src/launch_seq/
  lite3_launch_seq/                 ament_python
    lite3_launch_seq/
      core/                         pure Python, no rclpy
        sphere.py                   detector by shape (default): BGR image -> Detection or None
        balloon.py                  colour detector (alternative, detector_backend: colour)
        aligner.py                  state machine and yaw controller
        heading.py                  yaw since entry from gyro integration
        images.py                   image buffer decoding (no cv_bridge)
      align_node.py                 thin ROS wrapper
      contract_qos.py               QoS fixed by docs/SPEC.md 7.1
    config/launch_seq.yaml          every threshold, rate and topic name
    launch/launch_seq.launch.py
    tools/                          plain scripts, run from the package folder
      balloon_tune.py               offline HSV tuning on images, a folder or a bag
      bag_eval.py                   detector metrics against labels, overlay video
      models.yaml                   empty unless a trained model is ever used
    models/.gitkeep
    test/                           pytest (core), launch_testing (node), lint
    test/fixtures/                  a few images, small enough for git
```

## 4. Detector

`detector_backend` selects `colour` (default since 2026-11-26), `sphere` or `yolo` (plan P1-Y). Classical OpenCV, no trained model. A trained model (OpenVINO, `models/*_openvino/`) is a fallback only if the chosen detector fails its P1 gate.

**Default: colour (2026-11-26).** The owner then set the ball to blue, guaranteed. On the owner's 4 arena clips from the launch box (every 3rd frame), shape alone fired on chair-back holes, ceiling lights, a round logo and heads in 19/32 and 23/39 ball-free frames and found the ball in 2 of 137 frames of one ball clip (soft edge against a bright wall). The colour detector set to blue (section 4.2) found it in 71/74 and 123/137 and fired in 0/71 ball-free frames.

### 4.1 Sphere detector (`core/sphere.py`), shape only

Owner decision, 2026-11-26 (superseded the same day, see above): the sphere's light and the room lighting change, so the outline is the only consistent cue. Built from the Hough idea in a script supplied by a friend of the owner (`tune_ball.py`), which on its own picked the largest circle and missed the sphere in the hall photo.

1. Brightest channel per pixel (HSV value), so a lit sphere of any hue stands out; plain grey can match the background (green on grey). Optional downscale (`detect_width_px`, 0 = full resolution) and blur.
2. `cv2.HoughCircles` with `HOUGH_GRADIENT_ALT` proposes circles with radius in [`min_radius_px`, `max_radius_px`]. The classic `HOUGH_GRADIENT` ranked the sphere 122nd of 1601 proposals in the hall photo; ALT gives about 15, with the sphere in the top 3.
3. Each of the first `max_candidates` proposals is checked:
   - Edge points: at `edge_samples` points around the circle, the strongest edge facing along the radius within 15 % of r. The circle is refitted to them (least squares).
   - On the refitted circle, within 5 % of r and 25 deg of the radius: the fraction of samples with a Sobel edge of at least `edge_grad_min` is the edge support; at least `min_edge_support`.
   - Those edges must face at least `min_orientation_cover` of 8 direction bins. A circle drawn inside a box touches its sides, but those edges face only 2 directions.
   - abs(mean inside 0.7 r minus mean of the ring 1.2-1.5 r) at least `min_contrast`. Rejects drawn ring outlines.
   - Uniformity = 1 - std inside / `max_interior_std`, floored at 0.
4. Score = edge support x uniformity, times `track_bonus` within `track_gate_px` of the previous detection. Keep the best.
5. Confidence 0.5 at `min_edge_support`, rising to 1 at full support. `Detection.circularity` carries the edge support, `solidity` the uniformity.

Limitation: a sphere of the same brightness as what is behind it has no edge and is missed. Full resolution costs about 40 ms per frame on the dev machine (hall photo), hence `detect_rate_hz` 10; at 480 px width a drawn ring outline passed (2026-11-26).

### 4.2 Colour detector (`core/balloon.py`), default

Blue: hue 116-140, saturation at least 30, value at least 190, area at least 120 px. Tuned on the owner's Arena A clips, checked on Arena B (2026-11-26): ball in 118/118 and 122/123 frames, 0 of 253 ball-free frames fired. The first setting (hue 105-150, S 40, V 120) fired on jeans, window glass and blue floor items in 17-19 % of the longer ball-free clips.


1. Optional downscale (`detect_width_px`) and blur.
2. HSV threshold: one or two hue ranges (two for red, which wraps at 0/180), plus minimum saturation and value.
3. Morphological open, then close.
4. External contours. Each is a candidate if its area is between `min_area_px` and `max_area_frac` of the image, its circularity `4 pi A / P^2` is at least `min_circularity`, its solidity (area / convex hull area) is at least `min_solidity`, and the aspect ratio of its minimum-area rectangle is within `max_aspect`, and it fills at most `max_rect_fill` of that rectangle (a disc fills pi/4 = 0.785; rectangles such as signs, boxes and tape fill about 0.9-1.0, measured on synthetic images, 2026-11-25).
5. Score each candidate by `area^0.5 * circularity * solidity`, times `track_bonus` if its centroid is within `track_gate_px` of the previous frame's detection. Keep the best.
6. Return the centroid (image moments, full-resolution pixels), equivalent radius, and a confidence in 0-1 from circularity and solidity.

The detector is stateless apart from the optional previous centroid passed in by the caller.

## 5. Aligner (`core/aligner.py`)

A pure function of its inputs and its own state, stepped by the node at `control_rate_hz`.

Inputs per step: time now; mission state; latest detection (`error_px`, confidence, camera stamp) or none; yaw since entry from `core/heading.py`.

States map one to one to `LaunchStatus`:

| Status | Entered when | Command |
|---|---|---|
| IDLE | Mission state is not LAUNCH_ALIGN | None published |
| SEARCHING | In LAUNCH_ALIGN, no detection younger than `detection_timeout_s` with confidence at least `min_confidence` | Zero |
| ALIGNING | In LAUNCH_ALIGN, fresh detection | P control, below |
| ALIGNED | abs(`error_px`) at most `tolerance_px` continuously for `hold_s` | Zero, then stop publishing after `zero_burst_s` |
| FAILED | `max_align_s` (30 s) spent in SEARCHING or ALIGNING, or abs(yaw since entry) at least `max_yaw_deg` (60 deg), or a fault | Zero, then stop publishing after `zero_burst_s` |

Control (changed 2026-11-26, owner approval in the history):

- **Far** (abs(`error_px`) above `near_px`): `angular.z = clamp(-kp * error_px / (image_width / 2), max_w)`. A nonzero command smaller than `min_w` is raised to `min_w`, because the robot may not turn at very low rates (UNVERIFIED).
- **Near** (above `tolerance_px`, at most `near_px`): a nudge. One pulse at `pulse_w`, lasting `pulse_gain * (abs(error_px) / fx_px) / pulse_w` (at most `pulse_max_s`). Then zero until a frame received at least `settle_s` after the pulse ends; that frame's error decides the next nudge. A pulse stops early if a frame shows the target on the side it turns away from.
- **Centred** (at most `tolerance_px`): zero. The hold time counts only frames received after the last nudge settled.
- `error_px` positive means the target is right of centre, so the robot turns clockwise (negative `angular.z`, REP 103).
- Within `yaw_margin_deg` of the yaw limit, a command (or nudge) that turns further out is zero; turning back in is allowed.

Why the nudge: camera, detection and robot delays (about 0.3 s) make a continuous command overshoot near the target, and a robot that ignores slow rates stalls there. In the simulation sweep (P2-A5: robot delay 0.1-0.4 s, smallest rate followed 0.05-0.15 rad/s, gyro bias +-0.5 deg/s, ball radius 14 and 30 px, starts at -30, +8, +30 deg), the proportional law alone aligned in 44 of 108 cases; with the nudge, 108 of 108, median 3.6 s.

ALIGNED and FAILED are latched until the mission state leaves LAUNCH_ALIGN. Re-entry resets everything, including the heading at entry (`docs/SPEC.md` 7.3, alignment done).

Contract limits enforced here (`docs/SPEC.md` 7.3): only `angular.z` nonzero; abs(`angular.z`) at most 0.3 rad/s; published at 10 Hz or more while commanding; yaw within 60 deg of the heading at entry; zero whenever the target is not detected; at most 30 s in SEARCHING or ALIGNING. **Consequence:** there is no search sweep. If the balloon is not in the camera's view when the state is entered, launch_seq stays in SEARCHING and fails after 30 s. Mission_nav faces the opening first, and the balloon is beyond it, so it is expected to be in view.

## 6. Heading (`core/heading.py`)

Yaw since entry, from trapezoidal integration of `angular_velocity.z` of `/imu/data` (`sensor_msgs/Imu`, frame `base_link`, about 26 Hz, `docs/SPEC.md` section 3), minus a fixed bias `gyro_bias_z` from config (measured on the robot in P2). A bias estimated at entry was rejected: the robot starts turning as soon as it sees the balloon, so there is no still window. A bias of 0.1 deg/s gives 3 deg over 30 s, small against the 60 deg limit. Gaps longer than `gyro_max_dt_s` are not integrated; a silent IMU is an input fault (section 7). Whether `/imu/data` reports the yaw rate while the robot turns is UNVERIFIED (the only bag was hand-carried). Alternative if it does not: yaw of TF `odom -> base_link`.

## 7. Node (`align_node.py`)

- Subscribes: `/mission/state` (contract QoS), the front colour image (raw on the robot; `<topic>/compressed` for bags, by parameter `image_transport`), `/imu/data`.
- Publishes: `/launch_seq/cmd_vel`, `/launch_seq/status` (contract QoS), `/launch_seq/debug/image/compressed` (downscaled overlay at `debug_rate_hz`, only while not IDLE).
- Detection runs only while the mission state is LAUNCH_ALIGN, at most `detect_rate_hz`, on the newest frame; older frames are dropped. The control timer runs in its own callback group, so a slow frame never delays a command.
- Status is published on every change and at `status_rate_hz` (at least 1 Hz) while not IDLE.
- If the image or IMU stops for longer than `input_timeout_s` while in LAUNCH_ALIGN: zero command; FAILED with a reason if it lasts past `max_align_s`.

## 8. Configuration

All values in `config/launch_seq.yaml`, declared typed with no defaults in code. Starting values, to tune in P1/P2:

| Parameter | Start |
|---|---|
| `control_rate_hz` | 20 |
| `detect_rate_hz` | 10 |
| `status_rate_hz` | 2 |
| `debug_rate_hz` | 2 |
| `kp` | 0.6 |
| `max_w` | 0.3 (contract cap) |
| `min_w` | 0.18 (= `pulse_w`; UNVERIFIED) |
| `tolerance_px` | 12 (about 1.5 deg) |
| `hold_s` | 1.0 |
| `detection_timeout_s` | 0.3 |
| `min_confidence` | 0.5 |
| `max_align_s` | 30 (contract) |
| `max_yaw_deg` | 60 (contract) |
| `zero_burst_s` | 0.5 |
| `near_px`, `pulse_w`, `pulse_gain`, `pulse_max_s`, `settle_s`, `camera_fx_px` | 60, 0.18 (UNVERIFIED: the robot must follow it), 0.8, 0.5, 0.6, 460 |
| `yaw_margin_deg` | 5 (no outward turn this close to the yaw limit) |
| `gyro_bias_z`, `gyro_max_dt_s` | 0.0, 0.2 |
| `input_timeout_s` | 0.5 |
| `detector_backend` | `colour` |
| `sphere.*` | See config; radius range 10-150 px UNVERIFIED until P1 |
| HSV ranges, `min_area_px`, `max_area_frac`, `min_circularity`, `min_solidity`, `max_aspect`, `max_rect_fill`, `track_gate_px`, `track_bonus` | Red defaults in config; set in P1 from recordings |

## 9. Phases and gates

Test types as in `docs/perception/SPEC_PERCEPTION.md` section 15: **AUTO** (the agent runs it), **HUMAN** tagged **ROBOT** (needs the robot), **REVIEW** (owner judges agent output) or **NET**. A skipped test does not pass.

### P0: package, detector, aligner, node (no robot)

| ID | Type | Test | Pass |
|---|---|---|---|
| P0-A1 | AUTO | `colcon build --packages-up-to lite3_launch_seq` | Builds |
| P0-A2 | AUTO | `colcon test --packages-select lite3_launch_seq`: flake8, pep257 | Pass |
| P0-A3 | AUTO | Detector on synthetic images: a balloon-coloured ellipse at 3 sizes and 5 positions on a cluttered background with noise | Detected in all; centroid within 3 px of truth |
| P0-A4 | AUTO | Detector negatives: no balloon; a balloon-coloured rectangle; a thin balloon-coloured strip | No detection |
| P0-A5 | AUTO | Aligner unit tests, one per contract limit in section 5: only `angular.z`; abs at most 0.3; zero with no or stale detection; FAILED at the yaw limit and at 30 s; ALIGNED after the hold, then zero and no re-align; IDLE outside LAUNCH_ALIGN; reset on re-entry; turn direction matches the sign of `error_px` | All pass |
| P0-A6 | AUTO | Node launch_test (`ROS_LOCALHOST_ONLY=1`, test domain): fake `/mission/state`, synthetic images, fake IMU | Status transient local; at least 1 Hz in LAUNCH_ALIGN; cmd at least 10 Hz while commanding; no cmd when not in LAUNCH_ALIGN; IDLE and silence within 0.5 s of leaving the state |
| P0-A7 | AUTO | Detector time on a 640 x 480 frame, dev machine | Median at most 10 ms (target) |

### P0-S: sphere detector (no robot), added 2026-11-26

| ID | Type | Test | Pass |
|---|---|---|---|
| P0-S1 | AUTO | Sphere detector on synthetic spheres: lit in 5 colours and unlit white, 3 radii, 5 positions, on clutter with noise | All detected; centre and radius within 3 px |
| P0-S2 | AUTO | Decoys: clutter alone (8 seeds), white square, red rectangle, drawn ring outline, arc, strip | No detection |
| P0-S3 | AUTO | Hall photo fixture (phone, not the robot camera), 640 x 480 | Centre within 3 px of (285, 204), radius within 3 px of 25 |
| P0-S4 | AUTO | Two equal spheres | The one near the previous detection wins |
| P0-S5 | AUTO | Detector time on the hall photo, dev machine | Median at most 50 ms (target) |

P0-A3, A4, A6, A7 and A8 test the colour detector, now with a blue target; the red balloon is the other-colour decoy and the synthetic clutter has red boxes instead of blue (2026-11-26). Pass criteria unchanged.

### P1: the real sphere (robot standing, no motion)

| ID | Type | Test | Pass |
|---|---|---|---|
| P1-H1 | ROBOT | Record `sphere_A_<date>` and `sphere_B_<date>` from the final cell (procedure in the P1 plan). Robot powered and standing; launch_seq not running | Bags recorded with the sphere in view at headings across +-35 deg, in at least two light colours and with the light off, and stretches without it |
| P1-A1 | AUTO | `tools/bag_eval.py` (configured detector) on `sphere_B` (tune on A, gate on B) against hand labels | Detected in at least 90 % of labelled frames; false detections in at most 1 % of frames without the balloon; centroid error at most 10 px median (targets) |
| P1-R1 | REVIEW | Owner checks the overlay video from `sphere_B` | Owner accepts |

### P2: closed loop on the robot

| ID | Type | Test | Pass |
|---|---|---|---|
| P2-H1 | ROBOT | Robot in the final cell, started at about -30, 0 and +30 deg from facing the balloon; STATE_LAUNCH_ALIGN entered by mission_nav's operator command | ALIGNED within 15 s each time (target); final abs(`error_px`) at most `tolerance_px`; no translation seen |
| P2-H2 | ROBOT | Balloon hidden at entry | SEARCHING, robot still, FAILED at 30 s |
| P2-H3 | ROBOT | Teleop takeover during ALIGNING | Launch_seq reports IDLE and stops publishing; robot obeys teleop |

## 10. Open questions

| Question | Owner |
|---|---|
| Sphere size, distance and height from the final cell; are other round objects of similar size visible from it? | WS |
| Detector CPU on the NUC (about 40 ms per frame here) alongside perception | WS (P1) |
| Contract: no search sweep is allowed (zero velocity when not detected). Propose a slow sweep within the 60 deg limit if P1 shows the balloon can start out of view | WS, then all owners |
| Does `/imu/data` give the yaw rate while turning, or is TF `odom -> base_link` needed? | WS (P1/P2) |
| Smallest turn rate the robot actually follows (`min_w`) | WS with mission_nav (P2) |
| Mission_nav's operator command for manual entry to LAUNCH_ALIGN (name, type) | Luke |
