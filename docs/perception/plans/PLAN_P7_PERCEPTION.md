# Plan P7 | Integration with mission_nav | perception side

Status: written 2026-11-24 by Claude during the unattended session (Anton's instruction: finish development and bag testing before integration on the robot). P7 is a shared phase; its gate is agreed with Luke. This plan covers the perception side: the AUTO tests built and run, and the procedures for the ROBOT tests. Open for Anton's and Luke's review.

## Goal and scope (spec 15, P7)

> Shared phase; gate agreed with the mission_nav owner. Also the compute fallback (6.7, 6.8): built as a task in whichever of the P3-P6 plans has room, its AUTO tests can run as soon as it exists, and they are gated here.

## Done (2026-11-24)

- Compute fallback built: `image_relay` node, `perception_workstation.launch.py`, `compute:=onboard|workstation` and `detector_model:=` launch arguments (also through `perception_bag.launch.py`), `build_commit` check, detector boxes scaled to `camera_info` size, detection latency in lidar_fusion and qr_reader stats.
- Tests: `test_relay_scaling.py`, `test_relay_config.py`, `test_latency.py`, `test_bag_compute_fallback.py`, `test_bag_joint_launch.py`.

## Gate tests

| Type | Test | Pass when | Status |
|---|---|---|---|
| AUTO | Perception plus mission_nav launched together on bags (`test_bag_joint_launch.py`, walk B) | Both sections start; contract topics connected (`ros2 topic info -v`) | PASS 2026-11-24 on `08273f1` (before the rebase): every contract topic has its producer with the contract reliability and durability; hints, attention and mission state reach the other section. Depth is not visible in the graph on Humble; `test_contract.py` checks it |
| AUTO (added) | `pytest` for box scaling from relay frames (6.1) (`test_relay_scaling.py`) | Boxes on a downscaled frame map to `camera_info` pixels within 1 px | PASS |
| AUTO (added) | Compute fallback on one machine (`test_bag_compute_fallback.py`, walk B) | No detector in the NUC launch; detections at >= 90% of the configured rates; located share within 5 points of `compute:=onboard`; a commit mismatch raises an alert; stopping the workstation launch raises the detection-loss alert within `detections_timeout_s` + 1 s | PASS 2026-11-24 on `99d8252`: front 9.69 Hz, sides 3.00 Hz; located 0.660 vs 0.686; loss alert after 3.1 s; mismatch alert |
| ROBOT | Lab run on the real robot over marked cells | `arena` frame correct at the start cell; hints and requests received and acted on; all tasks submitted (`dry_run`); NUC CPU and RAM recorded with both sections running | Procedure R1 below |
| ROBOT (added) | Compute fallback live | Detection latency p95 < 0.5 s (target), median and p95 recorded; relay bandwidth and NUC CPU recorded; loss alert when the workstation launch stops | Procedure R2 below |
| ROBOT (moved from P4) | Dual-homed network | Cloud queries continue through the hotspot when RI_network loses its uplink; scoring server and laptop reachable; switch-over time | Procedure R3 below (needs the shared network setup) |

## Procedures (HUMAN, ROBOT)

All on the branch Anton chooses after review (`perception/p6-reporter-rebased` unless told otherwise); record `git rev-parse --short HEAD` on the NUC and the workstation. `ROS_DOMAIN_ID=9`. Motion is commanded only by mission_nav or the remote, by Anton or Luke.

Before any of them: recalibrate the side-camera mounts once the cameras are fixed securely (Anton, 2026-11-24): record a still bag at 3-4 poses (as `p2_overlay_2026-11-20`), then
`python3 tools/overlay.py <bag> --camera left --calibration config/calibration/cam_left.yaml --fit --times <still frames> --out <dir>` (and right), check the overlays, and only then add `--write`. Start the fit from the expected pitch (about 10 deg down) by editing `rpy_deg` first: the fit is a local search in 2 deg steps.

### R1 Lab run (with Luke)
- Setup: robot in the lab over marked cells (taped 1.02 m grid), mission_nav and perception on the NUC; laptop on RI_network with RViz (`/reports/markers`) and `ros2 topic echo /perception/alerts`.
- Steps: start `lite3_launcher` (SLAM), `tools/arena_frame.py` (`--base-height 0.34`) with the robot still on the start cell for 20 s, `side_cameras.launch.py`, `perception.launch.py dry_run:=true`, then mission_nav. Let mission_nav run its mission through at least 4 cells with a print, a QR code and a curtain or stairs.
- Pass: `ros2 run tf2_ros tf2_echo arena base_link` shows (0, 0) +-0.1 m at the start; `/perception/hints` and `/perception/attention` are echoed by mission_nav's log as received; all five `TaskSubmission`s logged as DRY_RUN; `tools/proc_monitor.py` CPU and RAM for both sections recorded.
- Record: the bag (`walk_cells` topics), `top` during the run, the reporter and scoring logs.

### R2 Compute fallback live
- Setup: robot on RI_network, standing or walked with the remote; workstation on RI_network, same commit.
- Steps: NUC `ros2 launch lite3_perception perception.launch.py compute:=workstation dry_run:=true`; workstation `ros2 launch lite3_perception perception_workstation.launch.py`. Wait 60 s; read the `lidar_fusion:` and `qr_reader:` stats lines (latency) and the `image_relay:` line (MB/s); `top` on the NUC. Stop the workstation launch with Ctrl-C.
- Pass: latency p95 < 0.5 s (target); `image_relay: detector runs the same commit` in the NUC log; the reporter's detection-loss alert within 4 s of the stop.
- Record: three stats lines of each node, NUC CPU, the alert times.

### R3 Dual-homed network
Procedure to be written with the shared network setup (`docs/SPEC.md` section 3, TODO). Not started.
