# Plan P9b: scene queries targeted at survivor and QR cells

Branch `perception/targeted-boxes`, from `main` at `04d60b0`. Out-of-phase work on the owner's instruction (Anton, 2026-11-27), after the course-VLM-only merge.

## Goal and scope

Owner's rule (2026-11-27): a cell holding a QR code and/or a survivor always holds a scene; scenes can also be without them. Owner's decision on the camera: the best view of the cell, not strictly "the other camera".

So: when the local detector places a persistent survivor or a QR code in a cell whose scene is not known, spend one of the course server's scarce queries on that cell. Send the buffered or new frame, from any camera, that best looks at the cell. The other camera than the one that detected it wins a tie, for a second viewpoint. The box answer is placed by lidar like every scene box (10.9).

Why it pays, on the walks: walk A's cleaning room (4, -1) holds a survivor, and front-camera sampling missed it in every course test (experiment 2, both offsets). Walk B's survivor cells (workshop, kitchen) were already found; its missed market has neither survivor nor QR, so this rule cannot reach it.

Out of scope: turning the robot towards a cell (mission_nav's), and coverage-selected side views (dropped after experiment 2).

## Design

1. **Anchors** (reporter). An anchor is a (cell, kind, stamp, camera): a persistent valid survivor placed in a cell (the same event that adds a local survivor vote today), a placed `qr_code` detection, or a placed QR decode.
2. **Trigger** (`core/target_queries.py`, new, ROS-free). On an anchor for cell C, open a target for C if all hold: `target_queries` is on; C's scene is not known (`CellMap.scene_known`); fewer than `target_max_per_cell` (2) requests were sent for C; no target is open for C; at least `target_min_gap_s` (4) since the last request for C, so a second view differs. A target stays open for `target_wait_s` (10) and closes when a frame is sent, when C's scene becomes known, or at the timeout.
3. **View choice** (same module, pure). For each candidate frame (buffered frames of every camera in `frame_buffer_s`, then new ones while the target is open), with the camera's arena pose at its stamp:
   - C's centre within `target_fov_frac` (0.8) of the half HFOV;
   - camera to C's centre `target_min_range_m` (0.7) to `target_max_range_m` (3.0);
   - camera not inside C;
   - no wall between: the map ray cast from the camera towards C's centre hits nothing before C's near edge (`view_is_open` style, existing map);
   - body level (`scene_box_max_tilt_deg`, as for clock boxes).

   Score: angular offset from the optical axis (fraction of the half HFOV) plus `target_range_weight` x distance beyond 1.5 m. The best frame is sent once the open target has seen frames for at least `target_settle_s` (1.0) or at once if the best score is below `target_good_score`. A frame from a camera other than the anchor's wins when within `target_prefer_other_margin` (0.1) of the best.
4. **Request.** A `SceneBoxRequest` with a new field `uint8 priority` (0 clock, 1 targeted; `lite3_perception_interfaces`, perception's own package). The reporter logs `target cell (x, y) <kind>: <camera> frame <t>, offset, range`.
5. **scene_query.** Targeted requests go to their own box worker, gate priority 2, above clock boxes (1) and cell queries (0); `target_max_queue` 2, so a new target does not push out another.
6. **lidar_fusion.** Targeted frames can be up to `frame_buffer_s` (5 s) old when their request is published, so `scene_box_pin_lag_s` goes from 5 to 8 s (about 80 scans in the short buffer, about 20 MB).
7. **Assignment tie-break** (`core/cell_map.py`). In the scene assignment (10.9), a tie between cells for a scene goes to the cell holding a survivor or QR code, before the existing "held before" rule.

## Tasks (in order, each tested)

1. `core/target_queries.py`: view scoring and choice, pure; unit tests.
2. Trigger bookkeeping in the same module; unit tests.
3. `SceneBoxRequest.priority`; scene_query targeted worker at priority 2; node test (targeted before clock box before cell; `max_concurrent` 1).
4. Reporter: anchors from survivors, `qr_code` detections and placed decodes; open targets; candidate frames from the ring and new frames; send; parameters in `perception.yaml`; node test.
5. lidar_fusion `scene_box_pin_lag_s` 8; `CellMap` tie-break and test.
6. Full AUTO suite; offline replays (T8); spec 10.9 and 12.4, history.

## Files

- New: `lite3_perception/core/target_queries.py`, `test/test_target_queries.py`.
- Changed: `lite3_perception_interfaces/msg/SceneBoxRequest.msg`; `nodes/reporter_node.py`, `nodes/scene_query_node.py`; `core/cell_map.py`; `config/perception.yaml`; tests `test_reporter_node.py`, `test_scene_query_node.py`, `test_cell_map.py`; spec, history.

## Gate tests

| # | Type | Test | Pass when |
|---|---|---|---|
| T1 | AUTO | `test_target_queries.py`: view choice | in-FOV and range limits; a frame through a map wall rejected; a camera inside the cell rejected; the best of several frames chosen; the other camera wins within the margin; a tilted frame rejected |
| T2 | AUTO | `test_target_queries.py`: trigger | one target per anchor cell; none for a cell with a known scene; at most 2 per cell, `target_min_gap_s` apart; closed when the scene becomes known; closed with no request after `target_wait_s` |
| T3 | AUTO | `test_reporter_node.py` | a persistent left-camera survivor in a cell with no scene, with front and left frames facing it, gives one `SceneBoxRequest` with priority 1 from the better-facing camera; none for a cell with a known scene |
| T4 | AUTO | `test_scene_query_node.py` | with a cell query, a clock box and a targeted box waiting: sent targeted, clock box, cell; one request in progress at a time |
| T5 | AUTO | `test_cell_map.py` | a tied scene goes to the cell with survivor or QR evidence |
| T6 | AUTO | full `colcon test` of perception and dashboard | 0 failures |
| T7 | AUTO (dev machine, bags) | R5 mission replays of walks B and A with the recorded Gemini answers for all three cameras (`2026-11-24_R5_B_boxes2`, and walk A's `scene_boxes_A` converted), `box_format` box2d, `box_replay_tolerance_s` 1.0, with and without `target_queries` | targeted requests only for anchor cells, at most 2 per cell; no wrong scene and no wrong submission in either; the scene cells found with and without are reported (development measure: Gemini answers, not the course server's) |
| H1 | HUMAN | live R5 replays of walks A and B on the workstation (course server), branch head | scene cells found on each walk, against today's live B (3 of 4) and front-only experiment 2 (A 1-2 of 4); every task's last submission right; no wrong confirmed submission |

H1 procedure: as the live R5 of `PLAN_COURSE_VLM_ONLY.md` (starts with `lite3`, domain 63 localhost, not while the robot's stack runs), once per walk, with walk A's `truth.yaml` and `competition.yaml` for A. Record the last 40 lines, `~/perception_logs/r5_live_<W>/`, the commit.

## Facts to verify

- Persistent `qr_code` detections and placed QR decodes reach the reporter with a cell often enough to act as anchors (walk B: the QR was placed in (0, 1) and (1, 1) in today's live run).
- Side-camera boxes from frames up to 5 s old are still placed: pinned scans exist for them with `scene_box_pin_lag_s` 8 (T7 counts placed targeted boxes).
- ~~Whether anything else reads `SceneBoxRequest`~~ Verified 2026-11-27: no. The dashboard does not use it; mission_nav's `test/integrated_sim.py` only sets `scene_box_requests_topic` to `""`. Adding a field is safe.

## Risks and open questions

- **Budget.** Targeted requests go before clock boxes. Anchors are few (a run has two survivors and one QR; detector false positives add some), and each cell gets at most 2, so about 6 queries in a run.
- **A survivor seen through a doorway** places the anchor in the right cell only if lidar placement is right; a wrong anchor costs a query, and the box answer is still placed by lidar.
- **Time.** About 2-3 hours with tests and replays. If it is not ready and replayed before the run, the merged `main` runs without it.

## Cut scope (owner, 2026-11-27: at most 1 hour to develop and test)

Built: anchors from persistent survivor and `qr_code` detections (not QR decodes); at most `target_max_per_cell` 2, `target_min_gap_s` 4 apart, none once the scene is known; the frame chosen from the buffered frames of every camera at the anchor moment only (no waiting for new frames: a persistent detection fires again on its next sighting); checks: FOV fraction, range, camera outside the cell, body level (no map wall check: lidar placement already rejects scene boxes seen past a near wall); `SceneBoxRequest.priority` and a targeted queue at gate priority 2; `scene_box_pin_lag_s` 8.

Dropped: QR-decode anchors, the 10 s wait and open-target bookkeeping, the map wall check, the assignment tie-break (T5). Tests kept: T1 and T2 (reduced to the built checks), T3, T4, T6, T7 on walk A only; H1 on walk A only.
