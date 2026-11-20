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
| R5 | AUTO | Mission replay on `walk_cells_B` with the P4 cache, injected `/mission/state` and FINISHING, `dry_run` (`test_bag_mission.py`) | Every resolved cell's scene matches `truth.yaml`; >= 80% of scene cells resolved (target); the blocked-centre cell queried once at its closest approach; no query during injected ON_STAIRS or ON_TERRAIN; every task's last submission matches `truth.yaml` tasks; zero wrong submissions at any time; time to first submission recorded |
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

## Procedures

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
