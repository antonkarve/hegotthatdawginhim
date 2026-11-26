# Plan P1-Y: ball-only YOLO11n, trained from Hough labels

Status: approved by WS 2026-11-26; Y1-Y8 done; P1Y-A3 passed, P1Y-A4 failed (colour stays the default). Model not committed (owner to decide).

## Goal and scope

Owner request (WS, 2026-11-26): a YOLO11n model that detects only the target sphere ("ball"), separate from perception's models, active only in STATE_LAUNCH_ALIGN; combined with the Hough sphere detector (`core/sphere.py`).

- Training data first from the owner's phone (no robot access now), then from the robot's front camera when available.
- Hough labels the training frames; the owner reviews them.
- On the robot: YOLO finds the ball; Hough, run only inside YOLO's box, gives the precise centre.

Out of scope: perception's detector and its behaviour in LAUNCH_ALIGN (Anton; handover proposal sent separately), the shared contract.

## Findings that shape this plan (2026-11-26)

- Pretrained YOLO11n (COCO) does not detect the sphere: nothing near it at confidence 0.05 in the hall photo; "sports ball" at most 0.11 on an enlarged crop. Fine-tuning is required.
- YOLO11n at 416, OpenVINO CPU, 2 threads: compile 0.4 s, inference about 46 ms per frame on the dev machine.

## Tasks

| # | Task | Tests after it |
|---|---|---|
| Y1 | `tools/_common.frames()` reads video files (mp4, mov) and crops any frame to 4:3, 640 x 480, like the robot camera | unit test on a generated video |
| Y2 | `tools/autolabel.py`: run the Hough detector over videos or images, write a YOLO dataset (one class `ball`; frames without a detection kept as negatives only if the owner marks the clip as ball-free), plus a contact sheet for review | runs on synthetic video |
| Y3 | Owner films and reviews the labels (HUMAN) | label review |
| Y4 | Train YOLO11n, one class, imgsz 416, from `yolo11n.pt`, train/val split by clip (not by frame) | val mAP reported |
| Y5 | Export to OpenVINO into `models/ball_y11n_416_openvino/`, list it with checksums in `tools/models.yaml`; `.pt` and dataset not committed | checksum test |
| Y6 | `core/ball_yolo.py`: OpenVINO inference, letterbox, NMS, ball class only; Hough refines the centre inside the box, box centre if Hough finds nothing | unit tests with the exported model |
| Y7 | `align_node`: `detector_backend: yolo`; model compiled on entering LAUNCH_ALIGN, released on leaving; detection runs in its own callback group so loading never delays the control timer | node launch test |
| Y8 | Compare Hough-only and YOLO+Hough on held-out clips | gate below |

Commit after each task. The Hough detector stays the default until Y8 passes.

## Files

Create: `core/ball_yolo.py`, `tools/autolabel.py`, `tools/train_ball.py` (wraps the Ultralytics train and export commands so they are reproducible), `models/ball_y11n_416_openvino/`, tests. Change: `align_node.py`, `config/launch_seq.yaml`, `tools/_common.py`, `tools/models.yaml`, `setup.py` if needed, spec sections 3, 4, 8, 9, history. No shared or other-section files.

## Gate tests

- **P1Y-A1** (AUTO) Build, flake8, pep257, all existing tests pass.
- **P1Y-A2** (AUTO) Model files match `tools/models.yaml` checksums.
- **P1Y-A3** (AUTO) On held-out phone clips (clips never used in training), against owner-reviewed labels: detected in at least 90 % of frames with the ball; false detections in at most 1 % of ball-free frames; median centre error at most 10 px (P1-A1 targets).
- **P1Y-A4** (AUTO) YOLO+Hough at least as good as Hough alone on the same held-out clips on all three numbers; otherwise Hough stays the default.
- **P1Y-A5** (AUTO) Model compiles on entering LAUNCH_ALIGN and is released on leaving (node test); no detection or model memory outside the state.
- **P1Y-A6** (AUTO) Median time per frame, YOLO+Hough, at most 60 ms on the dev machine (target; NUC measured in P1).
- **P1Y-R1** (REVIEW) Owner checks the auto-labels before training and the overlay video of a held-out clip.

Robot-camera footage replaces the phone clips for the P1 gate (P1-H1, P1-A1) when the robot is available.

## Facts to verify

- Phone footage is a stand-in: different lens, field of view and colour from the robot camera. Results on it do not pass P1.
- Video decoding: OpenCV 4.5.4 here may not read HEVC (iPhone "High Efficiency"); check per file.
- Training on this laptop's CPU: time unknown (estimate 1-2 h for about 1000 frames, 50 epochs).

## Installs (owner approval needed)

- Ultralytics and PyTorch CPU-only, in the venv `~/venvs/launch_seq-train` (approved by WS 2026-11-26 as a user install; a venv keeps their numpy and OpenCV from shadowing the system ones ROS uses), only on this laptop for training and export (about 1 GB). The robot needs only OpenVINO (already pinned by perception at 2026.4.1, installed here 2026-11-26).

## Risks and open questions

- Hough labels inherit Hough's mistakes; the owner's review (Y3) is what keeps them out.
- With only one ball and one hall, the model may learn the room rather than the ball: clips with the ball in different places and the ball-free clips reduce this; held-out clips measure it.
- Time: competition 27 Nov. If training does not finish or fails A3/A4, the robot runs Hough only.
- Perception's detector still runs in LAUNCH_ALIGN (checked on main, 2026-11-26): two models on the NUC at once unless Anton changes it.
