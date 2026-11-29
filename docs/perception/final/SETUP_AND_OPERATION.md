# Setup and operation

The step-by-step guides used on the day are `../plans/BRINGUP_QUICK.md` (terminals) and `../plans/BRINGUP_WORKSTATION_DASHBOARD.md` (dashboard, workstation detector); mission_nav's `ROBOT_GUIDE_INTEGRATED.md` covers the robot side. This page explains how the pieces fit.

## 1. Machines

| Machine | Runs | Notes |
|---|---|---|
| NUC (robot) | Navigation, perception (all nodes but the detector in competition runs), side-camera drivers | No internet: code arrives by `git pull` from the laptop's deploy script; models are committed so they arrive the same way |
| Workstation (course network) | The detector alone (`bringup.sh workstation`) | Same commit as the NUC, checked at start-up |
| Laptop | The operator dashboard; RViz | ssh to the NUC over its hotspot or a cable |
| Dev machine (WSL2) | Development, training, every bag replay and test | Not on the course network, so NET tests were run by the owner |

All machines use `ROS_DOMAIN_ID` 9 on the course network, which other teams share. Local tests use another domain with `ROS_LOCALHOST_ONLY=1`.

## 2. Build and dependencies

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_perception lite3_dashboard
source install/setup.bash
```

- Python dependencies outside apt are pinned in `requirements.txt` and installed with `pip --user`: `zxing-cpp==3.1.1` and the OpenVINO runtime. Nothing replaces the system NumPy or OpenCV that ROS uses. Ultralytics lives only in a separate venv for export and parity checks.
- Models: `models/<name>_openvino/` directories with sha256 sums in `tools/models.yaml`; the deployed one is `lite3_p8_y11n_416_openvino` (`model_path` in `perception.yaml`, or `detector_model:=` at launch).

## 3. Configuration

| File | Holds |
|---|---|
| `config/competition.yaml` | Group ID, scoring endpoints per arena, VLM servers, vocabularies, the M01-M05 targets |
| `config/perception.yaml` | Every node's parameters: rates, thresholds, weights, topics |
| `config/cameras.yaml` | Camera names, topics, rates, fields of view |
| `config/side_cameras.yaml`, `side_camera_supervisor.yaml` | Side-camera driver settings; supervisor timeouts and backoff |
| `config/calibration/` | `cam_left.yaml`, `cam_right.yaml`, `extrinsics.yaml` (side-camera mounts) |
| `config/classes.yaml` | Model classes to our classes, one map per model |
| `config/prompts.yaml` | VLM prompts (vocabularies inserted at start-up) |

The cloud VLM key is read from an environment variable named in `competition.yaml` (on the robot, from `~/.config/lite3/cloud_vlm.env`) and never logged or committed.

## 4. Bring-up

`tools/bringup.sh` wraps mission_nav's run script (`rr`) in the order the integrated guide prescribes, with perception's checks around it:

1. **Preflight, before anything starts:** domain 9, no stale workspace overlay, the contract's `Hint` type up to date, both side-camera devices open read-write, the cloud key loaded, course VLM and scoring server healthy, and in workstation mode the remote detector present on the same commit.
2. **Navigation first** (`rr up`), which publishes the map and the arena frame where the robot stands. The robot must stand still on the start cell.
3. **Perception** (side cameras, then `perception.launch.py`), dry run unless `-- dry_run:=false arena:=A|B` is given.
4. **Checks after start:** located detections flowing, `arena -> base_link` available, navigation subscribed to the hints. Ends with `ALL UP` or `NOT READY`.

It never starts the run: auto mode, recording and GO stay with the operator. Other subcommands: `down`, `status`, `check`, `reporting on|off`, `finish` (final submissions, then navigation's finish), `reset` (a clean slate in the start cell), `reset --after-run` (a new attempt).

## 5. A run

```
laptop dashboard            NUC                               workstation
----------------            ---                               -----------
                                                              bringup.sh workstation
bringup up, workstation --> preflight, rr up, perception up
(LIVE, arena A or B)        ALL UP
carry robot in, stand it
RESET start cell ---------> perception down, rr restart, perception up (same options)
GO ----------------------> rr go: /mission/start, reporting gate opens
watch map, tasks, alerts    exploring; hints and requests to mission_nav
(Reporter OFF / ON while carrying, if it falls)
                            FINISHING: final submissions
FINISHED (if needed) -----> /perception/finish, then rr finish
after the run: copy logs
```

Each restart is a new attempt with cleared submissions, so perception is relaunched for every attempt (`bringup.sh reset --after-run`): every task, vote, QR tally and accepted payload starts empty.

## 6. When something fails

| Failure | What happens | Operator action |
|---|---|---|
| A side camera stops | Supervisor restarts its driver; front camera takes its frame budget; alert | None, unless it never returns: `bringup.sh up --no-side-cameras` next attempt |
| Workstation link drops | Detection-loss alert; QR full-frame scan and VLM continue; no new survivors or hints | Relaunch with `compute:=onboard` (or INT8) next attempt |
| A VLM backend is slow or down | Its circuit breaker opens, requests are dropped without waiting, the other backend continues; alert | None |
| Scoring server unreachable | Payloads retried with backoff; the latest per task is kept | None; the log keeps every exchange |
| A payload is rejected | Alert; no retry | Check vocabularies before the next attempt |
| Robot carried by hand | People would become survivors | Reporter OFF, then ON when it is down again |
| No FINISHING from navigation | Final submissions at 300 s anyway | FINISHED button |
| SLAM pose jumps | Pose marked untrusted: no queries, votes or hints until 10 s without a jump; alert | None |
