# PLAN P6 | Reporter | perception

Status: draft for approval (2026-11-21). Started before the P2 gate has passed, by Anton's decision (2026-11-21).

## Goal and scope

From spec 15, P6, and sections 6.5, 10 and 11: the reporter node, which covers:
- cell triggers, frame buffers and mosaics, the open-view check;
- votes, scene resolution, tasks with the submit and overwrite rules, and final submissions;
- hints, attention requests, the debug display, and the detection-loss alert.

## Branch

`perception/p6-reporter`, stacked on `perception/p4-scene`. Rebased onto `main` as earlier phases merge.

## Tasks

1. **`core/cell_map.py`.** Per-cell hypothesis scores (scene, object and hazard labels, survivor), with VLM votes once per backend per request at confidence >= `vlm_min_conf`, local survivor votes once per pass or after `min_viewpoint_change_m`. Scene resolution (`scene_min_score`, strictly above the second, `overwrite_margin` to change; `none` allowed). pytest.
2. **`core/tasks.py`.** Candidates per 11.2 (object and hazard: label score with a resolved scene; survivor: survivor score, YAML order, distinct cells, `from_qr` with `any` and `wait` fallbacks; QR: most frequent text, first decoded wins ties); submit at `submit_threshold`; overwrite only on a lead of `overwrite_margin`; a changed submitted hypothesis counts as a new candidate; QR overwrite by decode count; final submissions on FINISHING at `finishing_min_score`. pytest.
3. **`core/cell_trigger.py`.** Passes and the query moment per 10.1 (`query_min_inside_m`, `query_centre_radius_m`, closest approach with `query_retreat_m`, `max_queries_per_cell`, unresolved-only re-queries, no queries in ON_STAIRS, ON_TERRAIN or PUSHING_CURTAIN at the frame time). pytest on synthetic pose tracks.
4. **`core/frames.py` (rest).** Per-camera ring buffers (`frame_buffer_s`); frame choice within `frame_window_s` by lowest IMU angular rate, ties by Laplacian variance; open-view check by ray-casting the occupancy grid along each camera's optical axis (`wall_max_range_m`, `exclude_open_views`). pytest.
5. **`core/hints.py` and `core/attention.py`.** Hints from persistent stairs, terrain and curtain tracks with stable `hint_id`, cells from `cells.py`, at most `hint_rate_hz`, stamp = newest frame; curtain hints at `curtain_hint_min_score`. Requests: SECOND_VIEW (votes but unresolved after the robot leaves), APPROACH (from P8, wired but idle), ids, `request_ttl_s` expiry, cancel, priorities, no more than one resend. pytest.
6. **`nodes/reporter_node.py`.** Wiring of the above. It subscribes to located, QR, scene results, task status, camera images, IMU, `/mission/state`, the map and TF, and publishes requests, submissions, `/reports`, markers, alerts, hints, attention and the cell-map debug markers. It also raises the detection-loss alert per camera (`detections_timeout_s`). The map topic is `/map` (`nav_msgs/OccupancyGrid`, as recorded in walk A from slam_toolbox), a parameter pending mission_nav's confirmation.
7. **Launch test** (`test_reporter_node.py`): scripted located, QR, scene results, mission state, mock backends (P4) and `dry_run` scoring (P5): the rows of R3.
8. **QoS test** of contract topics against `docs/SPEC.md` 7.1 (extends `test_contract.py`).
9. **Mission replay** (`test_bag_mission.py`). All perception nodes run on the bag, with:
   - the `replay` VLM backend serving the saved cache;
   - `/mission/state` injected from the truth.yaml feature stops, and FINISHING at the end;
   - `dry_run` scoring and the truth arena.

   The submissions and the cell map are checked against `truth.yaml`. Development run on walk A, with the Gemini replies from P4 as the cloud cache; the course backend has no cache there.
10. **Docs:** spec 10-11 as built, section 3, the history, the gate entry.

## Files

- `core/cell_map.py`, `core/tasks.py`, `core/cell_trigger.py`, `core/hints.py`, `core/attention.py` (new); `core/frames.py`; `nodes/reporter_node.py`; `config/perception.yaml`
- `test/test_cell_map.py`, `test/test_tasks.py`, `test/test_cell_trigger.py`, `test/test_hints.py`, `test/test_reporter_node.py`, `test/test_bag_mission.py` (new); `test/test_frames.py`, `test/test_contract.py`
- Docs as above

## Gate tests

R1-R6 are from spec 15, P6; R7 is added.

| # | Type | Test | Pass when |
|---|---|---|---|
| R1 | AUTO | `pytest` for `cell_map.py` and `tasks.py` | Votes, scene resolution and overwrite margin; survivor assignment for M03 then M05 with distinct cells, `from_qr` and both fallbacks; final submissions; ties keep the submitted hypothesis |
| R2 | AUTO | `pytest` for the cell-query trigger (10.1) on synthetic pose tracks | A pass through the centre queries at the 0.25 m point; a pass that never comes within 0.25 m queries once at its closest approach, with frames from that moment; one query per pass; no query outside the inner region; `max_queries_per_cell` respected |
| R3 | AUTO | `launch_testing` with scripted inputs, mock backends and `dry_run` scoring | Expected `TaskSubmission` sequence; no queries in ON_STAIRS; FINISHING submits remaining tasks; requests issued and cancelled; scripted hints published with stable `hint_id`; detection-loss alert raised after `detections_timeout_s` and cleared on resumption |
| R4 | AUTO | QoS check on contract topics | Matches `docs/SPEC.md` section 7.1 |
| R5 | AUTO | Mission replay on `walk_cells_B` with the P4 cache, injected `/mission/state` and FINISHING, `dry_run` (`test_bag_mission.py`) | Every resolved cell's scene matches `truth.yaml` (leading scenes too, from FINISHING); >= 80% of scene cells resolved (target; from FINISHING a cell's leading scene counts, as the final submissions use it, added by Anton 2026-11-25); the blocked-centre cell queried once at its closest approach; no query during injected ON_STAIRS or ON_TERRAIN; every task's last submission matches `truth.yaml` tasks; zero wrong submissions at any time; time to first submission recorded |
| R6 | NET | The same replay with both live backends, display on the laptop | Owner reviews the display; any wrong submission recorded and explained |
| R7 | AUTO (added) | P0-P5 regression | All pass |

## Facts to verify

- The map topic and type mission_nav will publish (TODO(mission_nav)); `/map` is in walk A.
- Whether 0.35-0.5 m walls appear in the occupancy grid (spec 16): checked on walk A's `/map`, in the first 76 s, when SLAM was still good.

## Risks and open questions

- **Expected answers for walk A:** truth.yaml has no `tasks`. Please give the expected answer for M01-M05 under walk A's layout, or confirm my reading:
  - M04 is "My friend is in the market." (q3);
  - M05 (`from_qr` market) is a survivor in cell (0, 1), at pos [0.0, 1.02];
  - M01-M03 have no answer in layout A (no medical kit, no high-voltage sign, no kitchen).
- **SLAM:** walk A's poses are lost after 76.6 s, so the replay is only meaningful before then; pose-dependent checks are limited to that window.
- **Size:** the largest phase. I will commit task by task, running the AUTO tests after each.

## Added 2026-11-23: side-camera loss fallback

Anton asked for options 1, 3 and 4 of the fallback discussion (session 2026-11-23): the side-camera connection is spotty, probably a USB re-enumeration under gait vibration (UNVERIFIED), and a lost camera must not stop the run. Spec 5 (supervision), 6.1 and 6.3 (lost cameras), 10.7 (lost camera's side).

Tasks (done, one commit each):

11. **Driver supervisor** (option 1): `core/camera_supervision.py`, `nodes/side_camera_supervisor_node.py`, `config/side_camera_supervisor.yaml`; `side_cameras.launch.py` runs it by default (`supervise:=false`: drivers directly).
12. **Fallback rates** (option 3): `core/camera_health.py`; the detector and qr_reader raise the front camera's rates while side cameras send no images.
13. **Lost camera's side** (option 4): `core/frames.py` (`blind_point`, `point_in_view`), `core/hints.py` (`blind_view` kind), `nodes/reporter_node.py`.

Gate tests (added; spec 15, P6):

| # | Type | Test | Pass when |
|---|---|---|---|
| R3 (extended) | AUTO | `test_reporter_node.py` | Also: a lost side camera gives a SECOND_VIEW with its wall point, cancelled by a later view with the point in its HFOV, kept by one without it, none while it sends |
| R8 | AUTO | `test_camera_supervision.py`, `test_side_camera_supervisor_node.py`, `test_side_cameras_launch.py` | As spec 15, P6 |
| R9 | AUTO | `test_camera_health.py`, `test_detector_node.py`, `test_qr_reader_node.py` | As spec 15, P6 |
| R10 | HUMAN | Side-camera loss on the standing robot | As spec 15, P6; procedure below |

Test changes (approved by Anton, 2026-11-23):
- `test_side_cameras_launch.py::test_launch_file_creates_two_v4l2_camera_nodes` (P1 G5) now passes `supervise:=false`, since the default launch runs the supervisor; its checks are unchanged, and a new test covers the default.
- `test_detector_node.py`: the two existing detector instances run with `fallback_camera: ""`, because the test never sends right-camera frames and the fallback would otherwise raise the front rate under `test_front_detections_copy_header`; their pass criteria are unchanged. A third instance tests the fallback.

Facts to verify:
- What `v4l2_camera` does live when its USB device goes away (exit, hang, error loop); assumed from its strings: error loop. R10 shows it.
- Whether a replugged camera works again in the container without a restart (same device number) or needs staff. R10 records `ls -l /dev/camera*` before and after.
- Whether mission_nav turns towards a SECOND_VIEW `point`; ask Luke.
- Fallback rates 13/16 Hz (detector) and 3/5 Hz (front scan) are provisional; the NUC's CPU with one side lost is not measured.

## Added 2026-11-24: booklet v6.4 missions

Status: draft for approval (2026-11-24). Anton approved the design in session (2026-11-24): the v6.4 config (vocabulary and tasks) and the QR-to-survivor link by snapped cell with an adjacent-cell tolerance.

Booklet v6.4 (`docs/perception/SUTD_Legged_Robot_Challenge_Booklet_2026_v6.4.pdf`, pp. 13-15, FAQ 4-11) fixes the missions for practice, prelims and finals:
- M01: object, label `hand_tools` (fixed); its scene may vary.
- M02: hazard; the hazard type may vary between arenas.
- M03: the conscious survivor, beside the one QR code; report its scene and cell.
- M04: that QR code's message, exactly as decoded.
- M05: the other survivor (no QR code); report its scene and cell.

Exactly two survivors per arena, at most one per cell, exactly one QR code, on the nearer half of a wall of the survivor's cell and readable from the neighbouring cell. Vocabulary: 8 scene types (`clothes_shop`, `fitness_centre`, `furniture_shop` added); `medical_kit` becomes `medical_equipment`. The QR message no longer names a scene, so `from_qr` has nothing to read.

Tasks (one commit each; unit tests and lint after each):

14. **Competition schema** (`core/competition.py`). Hazard tasks accept `label: any`; object tasks keep a fixed label. Survivor tasks take `scene_type` (a scene or `any`) and `qr: with | without`. `from_qr` and `fallback` are removed. `test_competition.py`.
15. **Hazard `any`** (`core/tasks.py` `_items`). For `label: any`, every hazard label in every scene cell is a hypothesis (label, cell, scene) scored by that cell's label score. The submitted label is the one found. The overwrite rules are unchanged: a different label is a different hypothesis. `test_tasks.py`.
16. **QR decodes placed by lidar**:
    - qr_reader also publishes each decode as a `vision_msgs/Detection2DArray` on `/perception/qr_boxes/<camera>`: class `qr`, the decoded text in the detection `id`, header from the image.
    - lidar_fusion subscribes to those topics and places them like other prints: the 8.1 margin rule, the blind-zone fallback (9.4; `qr` added to `blind_zone_classes`), and no height check.
    - The reporter keeps, per decoded text, its sightings: cell, raw arena point and camera position.
    - Placed `qr_code` detector boxes (no text) are kept too, as evidence that a cell holds a code.
    - Tests: `test_qr_reader_node.py`, `test_fusion.py`, `test_reporter_node.py`.
17. **QR-linked survivors** (`core/tasks.py`).
    - **QR cell:** the cell with the most placed sightings of the mission text (task 18).
    - **M03 (`qr: with`):** the survivor cell equal to the QR cell. If that cell has no survivor score, a cell sharing a side with it is used instead, when that survivor score is enough and at least `qr_link_band_m` (0.15, the margin band) of the code's raw sightings lie within that distance of their shared boundary. This covers a code near a doorway that was read from outside and pushed across the boundary by the margin bias.
    - **M05 (`qr: without`):** the best survivor cell other than the linked cell.
    - **Precedence over `survivor_tasks_distinct_cells`:** the link wins. A cell M05 has already submitted is released when it becomes the linked cell, and M05 moves to another survivor cell (only the latest submission counts).
    - **Before any link:** M03 submits nothing. M05 takes the best survivor cell, provisionally, so an early guess is in.
    - **At FINISHING with two survivor cells and no link:** M03 takes the cell with more code evidence (placed `qr_code` boxes, then the VLM's `qr_visible` votes, which the cell map starts keeping). If there is no code evidence at all, the cell with the higher survivor score goes to M05 and the other to M03. A wrong valid submission scores the same as none.
    - Tests: the cases below (R1).
18. **M04 message** (`core/tasks.py` `QrTally`, `core/qr_text.py`).
    - **The rule:** the most-decoded text among texts placed in or next to a survivor cell, with the first decoded winning ties. Before any such text, nothing is submitted. At FINISHING, the most-decoded text not on the stray list.
    - **Stray list:** `qr_ignore_texts` (`["J", "I", "27199"]`, the practice-arena codes; Anton 2026-11-21).
    - **Retired:** `qr_message_min_words`, which would block a short real message ("Help!"), and `scene_in_message`.
    - **Exactly as decoded:** the text is submitted with no trimming or case change; a test pins it.
19. **Config and fixtures**:
    - `config/competition.yaml`: v6.4 vocabulary, `scene_synonyms` for the new scenes, the five tasks above (M01 `hand_tools`, M02 `any`, M03 `any`/`with`, M04, M05 `any`/`without`).
    - `samples/contract/` (reports and README), `test_contract_samples.py`, `test_vlm_backends.py`, `tools/score_check.py`: the v6.4 p. 14 examples (M01 workshop `hand_tools` [3.06, 2.04]; M04 "Please help me.").
    - Spec 11.1, 11.2, 11.3 rule 5, 14 and 15 P5/P6 brought to v6.4; spec 1 source line.
    - Walks A and B: their own `competition.yaml` keep the v5.1 vocabulary of their layouts, and M03/M05 are rewritten in the new form. Their `tasks.csv` expected answers follow from it; check with Anton.
20. **Replays.** R5 on walk B (replay of the 2026-11-24 box recording, no API spend), then walk A to 92 s; compare with the pre-change results logged on 2026-11-24.

Files: `core/competition.py`, `core/tasks.py`, `core/qr_text.py`, `core/cell_map.py` (`qr_visible`, code evidence), `core/fusion.py`, `nodes/qr_reader_node.py`, `nodes/lidar_fusion_node.py`, `nodes/reporter_node.py`, `config/competition.yaml`, `config/perception.yaml`, `samples/contract/`, `tools/score_check.py`, the tests named above, `SPEC_PERCEPTION.md`, `HISTORY_PERCEPTION.md`. No shared or contract files.

Gate tests:

| # | Type | Test | Pass when |
|---|---|---|---|
| R1 (changed, needs Anton's approval) | AUTO | `pytest` for `cell_map.py` and `tasks.py` | As before, with "`from_qr` and both fallbacks" replaced by: M03 is the survivor in the QR cell; a code placed one cell outside its survivor's cell, within the band of their shared boundary, still links; one outside the band does not; before a link M03 submits nothing and M05 takes the best survivor; a link arriving later moves M05 off the linked cell; at FINISHING with no link both survivors are submitted to different tasks; hazard `any` submits the label found; stray texts are never submitted; the M04 text is submitted byte for byte |
| R11 (added) | AUTO | `test_competition.py` | The v6.4 `competition.yaml` loads; `label: any` is rejected for object tasks; `qr` is required on survivor tasks and only allowed there; `from_qr` is rejected |
| R12 (added) | AUTO | `test_fusion.py`, `test_qr_reader_node.py` | A decode is published as a `qr` detection with its text and image header, and placed with the margin rule; a code low on a wall in the blind zone is placed by the map ray-cast |
| R5 | AUTO | As before, walk B with its rewritten `competition.yaml` | Criteria unchanged |
| R7 | AUTO | P0-P5 regression | All pass, with P5's "booklet examples (p. 12)" read as the v6.4 examples (p. 14) |

Facts to verify:
- Where the codes sit relative to the survivors in walks A and B. The practice layouts followed booklet v5.1, so a code may not be beside a survivor; then R5 cannot exercise the link, and a recording of the v6.4 placement is needed.
- Whether the course VLM's `qr_visible` is reliable enough to order the no-link fallback (it is in every reply; never scored).
- Whether a 12 cm code read through a doorway decodes from the neighbouring cell (FAQ 4; P3 measured 10 cm codes from inside the cell).

Risks and open questions:
- **Restarts (not in this plan; Anton to choose).** Each v6.4 restart is a new attempt with cleared submissions. The scoring client never resends a payload it has already had accepted, so an attempt that reports the same result as the one before would send nothing. Options: relaunch perception per attempt (no contract change; recommended), or a reset message from mission_nav (contract change, Luke).
- **MANUAL state** (spec 10.8): v6.4 caps missions reached under manual control at 8 points instead of 0, so perception keeps reporting under MANUAL. A spec edit only; included in task 19.
- **Scene uniqueness:** `box_min_frames` and the one-cell-per-scene assignment (10.9) were tuned with 5 scene types. With 8, more scenes are on offer to the VLM; check on the replays (task 20).

## Procedures

### R10: side-camera loss on the standing robot (HUMAN)

**Setup:** robot standing or lying still, powered, no motion command and no navigation running; the NUC on branch `perception/p6-reporter` at the commit I name, built; both `ls -l /dev/camera1 /dev/camera2` show `crw-rw-rw-`.

**Steps:**

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
OUT=~/perception_logs/$(date +%F)_P6_R10 && mkdir -p $OUT
ls -l /dev/camera1 /dev/camera2 | tee $OUT/nodes_before.txt
# T1: cameras under the supervisor
ros2 launch lite3_perception side_cameras.launch.py 2>&1 | tee $OUT/side_cameras.log
# T2: the perception nodes (dry_run, VLM disabled)
ros2 launch lite3_perception perception.launch.py dry_run:=true vlm_mode:=disabled 2>&1 | tee $OUT/perception.log
# T3: alerts
ros2 topic echo /perception/alerts std_msgs/msg/String | tee $OUT/alerts.txt
```

1. Wait until T1 logs `driver publishing` for both sides.
2. Unplug the left camera. Wait 10 s. Plug it back in. Wait 30 s.
3. `ls -l /dev/camera1 /dev/camera2 | tee $OUT/nodes_after_left.txt`.
4. Repeat 2-3 for the right camera (`nodes_after_right.txt`).
5. Stop all terminals.

**Pass:** within `stale_s` + 1 s (4 s) of each unplug, T3 shows `side_cameras: <side> (...): no frames for 3 s; restarting the driver`, the detector logs `no frames from <side>: front at 13 Hz`, qr_reader `front scan at 3 Hz`, and the reporter `detections from <side> stopped`; no node exits.

**Record:** whether each side published again after replugging (`driver publishing again`) or stayed down; the device lines before and after; copy `$OUT` to `docs/perception/logs/<date>_P6_R10/`.


### R6: mission replay with both live backends (NET)

**Setup:** the laptop or NUC on RI_network, branch `perception/p6-reporter` at the commit I name, built; the walk bag and its `truth.yaml` (walk B when it exists); the Gemini key in the environment (`. ~/.config/lite3/cloud_vlm.env`). Nothing moves; scoring is `dry_run`.

**Steps** (in one terminal; RViz on the laptop for the display: `/reports/markers`, `/perception/debug/cell_map`, frame `arena`):

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
. ~/.config/lite3/cloud_vlm.env
OUT=~/perception_logs/$(date +%F)_P6_R6 && mkdir -p $OUT
cd src/perception/lite3_perception
LITE3_VLM_MODE=live LITE3_BAG_WALK_CELLS=<bag> LITE3_TRUTH=<truth.yaml> LITE3_REPLAY_CACHE=$OUT/run \
  python3 -m pytest -s -q test/test_bag_mission.py 2>&1 | tee $OUT/r6.txt
```

**Pass:** you review the display and the printed submissions; any wrong submission is recorded and explained. **Record:** copy `$OUT` to `docs/perception/logs/<date>_P6_R6/`.
