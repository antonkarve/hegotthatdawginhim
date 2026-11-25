# Plan P0: launch_seq package, detector, aligner, node

Status: approved by WS 2026-11-25; gate passed on `371ca96` (see `HISTORY_LAUNCH_SEQ.md`); not merged.

## Goal and scope

From `docs/launch_seq/SPEC_LAUNCH_SEQ.md` section 9, P0: "package, detector, aligner, node (no robot)". Everything needed to align on a balloon, tested on synthetic data without the robot. Tuning on the real balloon is P1; closed loop is P2.

## Tasks

| # | Task | Tests run after it |
|---|---|---|
| T1 | Package skeleton: `src/launch_seq/lite3_launch_seq/` (`package.xml`, `setup.py`, `setup.cfg`, `resource/`, `models/.gitkeep`, `tools/models.yaml` empty), `config/launch_seq.yaml`, `contract_qos.py`, lint tests | A1, A2 |
| T2 | `core/balloon.py` and synthetic image generator in `test/` | A3, A4, A7 |
| T3 | `core/heading.py`: gyro integration with bias window | unit tests |
| T4 | `core/aligner.py`: states, P control, limits | A5 |
| T5 | `align_node.py`, `launch/launch_seq.launch.py`, debug overlay | A6 |
| T6 | `tools/balloon_tune.py` (HSV sliders on images or a bag) and `tools/bag_eval.py` skeleton, ready for P1 | runs on fixtures |
| T7 | Gate run on the branch rebased onto `origin/main` (clean build: shared interfaces changed on 2026-11-25) | all |

Commit after each task: `launch_seq: <summary>`.

## Files

Create: everything under `src/launch_seq/lite3_launch_seq/` (spec section 3). Change: this plan, `docs/launch_seq/HISTORY_LAUNCH_SEQ.md`. No shared or other-section files.

## Gate tests

From the spec, all AUTO:

- **P0-A1** `colcon build --symlink-install --packages-up-to lite3_launch_seq`: builds.
- **P0-A2** `colcon test --packages-select lite3_launch_seq`: flake8 and pep257 pass.
- **P0-A3** Detector on synthetic balloons, 3 sizes x 5 positions, clutter and noise: all detected, centroid within 3 px.
- **P0-A4** Detector negatives (none, rectangle, strip): no detection.
- **P0-A5** Aligner: one test per contract limit (spec section 5).
- **P0-A6** Node launch_test on a test domain with `ROS_LOCALHOST_ONLY=1`: status QoS and rates, cmd rate, silence outside LAUNCH_ALIGN.
- **P0-A7** Detector median time at most 10 ms per 640 x 480 frame (target).

Added here:

- **P0-A8** (AUTO) Detector with two balloon-coloured circles, one twice the area: picks the larger, and keeps the tracked one when the other appears at similar size.
- **P0-A9** (AUTO) Aligner with a detection that flickers (every other frame missing for 0.2 s): no switch to SEARCHING within `detection_timeout_s`; command never exceeds the cap.

No HUMAN tests in P0.

## Facts to verify

- `lite3_interfaces/LaunchStatus` and `MissionState.STATE_LAUNCH_ALIGN` build and match `docs/SPEC.md` 7.2: check with `ros2 interface show` after the clean build.
- Front image encoding on the robot (`bgr8` or `rgb8`) UNVERIFIED: the node converts by the message's `encoding` field, so either works.
- `/imu/data` yaw rate while turning: UNVERIFIED, checked in P1/P2.
- `cv_bridge` availability on the robot: UNVERIFIED; the node decodes images with numpy and OpenCV directly to avoid it.

## Risks and open questions

- **Balloon colour unknown.** P0 tests use a parameterised colour (red by default, covering the hue wrap). Real thresholds come from P1 recordings. Answer needed from the owner before P1.
- **No search sweep in the contract.** If the balloon is out of view at entry, alignment fails after 30 s.
- **Mission_nav dependency.** Without mission_nav's LAUNCH_ALIGN state and mux input, P2 cannot run. Raise with Luke now.
- **Time.** Freeze is 26 Nov. P0 is sized to finish today; P1 recording needs about 15 min at the practice arena.
