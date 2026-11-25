# Launch_seq Section Specification

Owner: WS. Section spec for launch alignment. The shared contract (`docs/SPEC.md` section 7) wins over this file wherever they differ. `UNVERIFIED` marks a fact not yet checked on the robot or against the real target.

## 1. Scope

**Scope decision (owner, 2026-11-25):** launch_seq ignores the drone. Its only job is to turn the robot on the spot, in the final cell, until the **balloon** that marks the target is centred horizontally in the front colour image, and then to report that it is aligned. No flight, launcher or Raspberry Pi work is part of this section.

In scope:

- Detecting the balloon in the front colour image (`/camera/color/image_raw`).
- Turning the robot about its vertical axis (yaw only) through mission_nav's velocity mux (`/launch_seq/cmd_vel`) until the balloon's centroid is at the image centre.
- Reporting progress and the result on `/launch_seq/status` (`lite3_interfaces/LaunchStatus`).
- A debug image for the laptop.

Out of scope: reaching the final cell, facing its opening, entering and leaving STATE_LAUNCH_ALIGN, the velocity mux, gaits (all mission_nav); the drone.

## 2. The target

| Property | Value | Status |
|---|---|---|
| Object | A balloon beyond the final cell's opening | Owner, 2026-11-25 |
| Colour | TODO(launch_seq): owner to supply | UNVERIFIED |
| Size | TODO(launch_seq) | UNVERIFIED |
| Distance from the final cell | TODO(launch_seq) | UNVERIFIED |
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
        balloon.py                  detector: BGR image -> Detection or None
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
    test/fixtures/                  a few PNGs, small enough for git
```

## 4. Detector (`core/balloon.py`)

Classical OpenCV, no trained model. A trained model (OpenVINO, `models/*_openvino/`) is a fallback only if the classical detector fails its P1 gate.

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

Control: `angular.z = clamp(-kp * error_px / (image_width / 2), max_w)`. `error_px` positive means the target is right of centre, so the robot turns clockwise (negative `angular.z`, REP 103). Below `tolerance_px` the command is zero. A nonzero command smaller than `min_w` is raised to `min_w`, because the robot may not turn at very low rates (UNVERIFIED). Within `yaw_margin_deg` of the yaw limit, a command that turns further out is zero; turning back in is allowed.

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
| `detect_rate_hz` | 15 |
| `status_rate_hz` | 2 |
| `debug_rate_hz` | 2 |
| `kp` | 0.6 |
| `max_w` | 0.3 (contract cap) |
| `min_w` | 0.08 (UNVERIFIED) |
| `tolerance_px` | 12 (about 1.5 deg) |
| `hold_s` | 1.0 |
| `detection_timeout_s` | 0.3 |
| `min_confidence` | 0.5 |
| `max_align_s` | 30 (contract) |
| `max_yaw_deg` | 60 (contract) |
| `zero_burst_s` | 0.5 |
| `yaw_margin_deg` | 5 (no outward turn this close to the yaw limit) |
| `gyro_bias_z`, `gyro_max_dt_s` | 0.0, 0.2 |
| `input_timeout_s` | 0.5 |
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

### P1: the real balloon (robot standing, no motion)

| ID | Type | Test | Pass |
|---|---|---|---|
| P1-H1 | ROBOT | Record `balloon_A_<date>` and `balloon_B_<date>` from the final cell (procedure in the P1 plan). Robot powered and standing; launch_seq not running | Bags recorded with the balloon in view at headings across +-35 deg, and stretches without it |
| P1-A1 | AUTO | `tools/bag_eval.py` on `balloon_B` (tune on A, gate on B) against hand labels | Detected in at least 90 % of labelled frames; false detections in at most 1 % of frames without the balloon; centroid error at most 10 px median (targets) |
| P1-R1 | REVIEW | Owner checks the overlay video from `balloon_B` | Owner accepts |

### P2: closed loop on the robot

| ID | Type | Test | Pass |
|---|---|---|---|
| P2-H1 | ROBOT | Robot in the final cell, started at about -30, 0 and +30 deg from facing the balloon; STATE_LAUNCH_ALIGN entered by mission_nav's operator command | ALIGNED within 15 s each time (target); final abs(`error_px`) at most `tolerance_px`; no translation seen |
| P2-H2 | ROBOT | Balloon hidden at entry | SEARCHING, robot still, FAILED at 30 s |
| P2-H3 | ROBOT | Teleop takeover during ALIGNING | Launch_seq reports IDLE and stops publishing; robot obeys teleop |

## 10. Open questions

| Question | Owner |
|---|---|
| Balloon colour, size, distance, height; is anything else of the same colour visible from the final cell? | WS |
| Contract: no search sweep is allowed (zero velocity when not detected). Propose a slow sweep within the 60 deg limit if P1 shows the balloon can start out of view | WS, then all owners |
| Does `/imu/data` give the yaw rate while turning, or is TF `odom -> base_link` needed? | WS (P1/P2) |
| Smallest turn rate the robot actually follows (`min_w`) | WS with mission_nav (P2) |
| Mission_nav's operator command for manual entry to LAUNCH_ALIGN (name, type) | Luke |
