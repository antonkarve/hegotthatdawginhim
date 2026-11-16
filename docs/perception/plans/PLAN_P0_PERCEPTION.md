# Plan P0: Perception skeleton (revision 2, booklet v5.1)

Branch: `perception/p0-skeleton`.

Revision 1 (five nodes, `SceneQuery.action`, room-based reports) was implemented and passed its AUTO gate on 2026-11-12. The section spec was replaced on 2026-11-16, which changed the P0 scope. This revision brings the skeleton in line with the new spec.

## Goal and scope

From `SPEC_PERCEPTION.md` section 15, P0:

> Both packages, all six nodes as stubs, launch files, config files, `competition.yaml` loading and validation.

Also from `docs/SPEC.md` section 9 (Skeleton milestone): "each section has a stub node exchanging the section 7 topics".

Out of scope: detection, fusion, QR decoding, VLM calls, votes, task logic and HTTP to the scoring server (P1-P6). `core/competition.py` is the only real logic in P0.

## Dependency on the shared contract proposal

The new spec assumes the contract in `docs/perception/proposals/2026-11-16_booklet_v51/`: a per-task `Report`, cell-based `Hint` and `AttentionRequest`, `/perception/alerts`, and `arena.yaml` in place of `mission.yaml`. Luke hasn't agreed to it yet, so `main` still has the old messages.

Approach (to approve, see Q1): build everything that doesn't depend on the contract now. That covers tasks 1-6 below. Task 7 depends on the contract and waits for the shared commit. Until then the reporter keeps its current fake `Report` on the old fields, so this branch builds and runs against today's `main`.

## Tasks

1. **Internal interfaces** (`lite3_perception_interfaces`), copied field by field from spec section 4:
   - Change `LocatedDetection.msg`: `facing` (Vector3) is replaced by `camera_position` (Point), and the comments change to the `arena` frame.
   - Keep `LocatedDetectionArray.msg` and `QrDecode.msg` (no change).
   - Add `SceneRequest.msg`, `SceneResult.msg`, `TaskSubmission.msg` and `TaskStatus.msg`. `TaskStatus.status` uses the `Report` status constants by comment only, so no dependency on `lite3_interfaces`.
   - Delete `action/SceneQuery.action`.
2. **`core/competition.py`**: ROS-free loader and validator for `competition.yaml` (spec sections 11.1, 14):
   - It returns frozen dataclasses: `Competition` (group ID, scoring URL, VLM settings, vocabularies, scene synonyms, ordered tasks) and `TaskTarget`.
   - It raises `CompetitionError` with a clear message in these cases: missing or extra keys; a task type not in `vocab.task_types` or not supported (object, hazard, survivor, qr); an object label outside `object_labels`; a hazard label outside `hazard_labels`; a scene outside `scene_types`, where survivor tasks may also use `from_qr` or `any`; `fallback` missing or invalid for `from_qr`, or present otherwise; `label` given for survivor or qr tasks; synonyms for an unknown scene; duplicate vocabulary entries.
   - It never reads the API key itself, only the variable's name.
   - PyYAML (`python3-yaml`) goes in `package.xml`.
3. **Config files**:
   - Add `competition.yaml`, exactly as in spec section 14.
   - `classes.yaml`: classes are `survivor, qr_code, curtain, stairs, uneven_terrain`; drop `toy_furniture` and its COCO mappings, leaving `person: survivor`.
   - `prompts.yaml`: placeholder keys for the cell prompt (written in P4).
   - `perception.yaml`: rewritten for the parameters in sections 6-13, with defaults from the spec:
     - new topics;
     - the scene_query queue, timeout, breaker and probe settings;
     - the reporter's cell-trigger, frame, vote and task thresholds;
     - a `scoring_client` block.

     Server URLs and the group ID move to `competition.yaml` and are removed here.
4. **Six stub nodes.** Each node declares its typed parameters (no defaults in code), creates the endpoints from spec sections 4 and 6, and has no-op callbacks:
   - `scene_query`: takes `SceneRequest` in and publishes `SceneResult` out; it is no longer an action server. On each request it publishes one result per backend (`course`, `cloud`) with `success=false`, `error="not_implemented"`. No HTTP calls.
   - `scoring_client` (new): takes `TaskSubmission` in and publishes `TaskStatus` out. Each submission gets status DRY_RUN (6) with detail `not_implemented`. Nothing is sent, and no HTTP probe runs.
   - `reporter`:
     - loads `competition.yaml` through `core/competition.py` at startup and exits with an error if it fails validation (spec section 14);
     - adds the `scene_requests`, `scene_results`, `task_submissions`, `task_status`, camera images, `/imu/data` and `/perception/debug/cell_map` endpoints;
     - drops the action client.
   - `qr_reader`: also subscribes to the full-resolution camera images (spec 6.3).
   - `lidar_fusion`: subscribes to `camera_info` per camera (spec 6.2); `floor_reference_frame` is dropped (positions are in `arena`).
   - `detector`: unchanged apart from the parameter file.
5. **Launch files**: start all six nodes. Pass `competition_path` to the reporter, scene_query and scoring_client. Remove `mission_path` and the `lite3_bringup` dependency for now; `arena.yaml` comes in task 7.
6. **Tests**:
   - `test_interfaces.py`: all seven internal messages match section 4 field by field, and `SceneQuery` no longer exists.
   - `test_competition.py` (new, plain pytest): the shipped `competition.yaml` loads, plus one rejection case per validation rule, using small dictionaries in the test.
   - `test_launch.py`: six nodes alive after 10 s.
   - `test_stub_endpoints.py` (new, `launch_testing`): one `SceneRequest` gives two `SceneResult`s (one per backend), and one `TaskSubmission` gives one `TaskStatus` DRY_RUN.
7. **After the shared commit** (done 2026-11-17: shared commit `df780c7`, task 7 at `4ffaf64`). After `lite3_interfaces` and `arena.yaml` land on `main`:
   - rebase onto `main`;
   - switch the reporter's fake output to a per-task `Report`: one per task in `competition.yaml`, all STATUS_NONE, plus one fake M03 at cell (1, 0) with STATUS_DRY_RUN for the HUMAN gate;
   - markers coloured by status (spec 11.5), frame `arena`;
   - add the `/perception/alerts` publisher;
   - pass `arena.yaml` (`cell_pitch_m`) from `lite3_bringup` in the launch files;
   - update `test_interfaces.py` if needed;
   - change the `/reports` depth in `contract_qos.py` from keep last 100 (the contract on `main`) to keep last 20 (proposed contract 7.1), and add a profile for `/perception/alerts`;
   - publish health-probe changes on `/perception/alerts` from `scoring_client` too (spec 13.4);
   - replace the local `STATUS_DRY_RUN = 6` in `scoring_client_node.py` with `Report.STATUS_DRY_RUN`;
   - replace the fake-report parameters and per-kind marker colours in `perception.yaml` with per-status colours.
   - stub endpoints for the revised `Hint` (`hint_id`, frame-time stamp) and `AttentionRequest` (`has_point`, `point`): no behaviour in P0, but `test_interfaces`-style checks if the reporter fills them.

Commit after each task; run the relevant tests after each.

## Files

- `src/perception/lite3_perception_interfaces/{CMakeLists.txt,msg/*.msg}`; delete `action/SceneQuery.action`
- `src/perception/lite3_perception/package.xml`, `setup.py` (new entry point)
- `src/perception/lite3_perception/lite3_perception/core/competition.py` (new)
- `src/perception/lite3_perception/lite3_perception/nodes/*.py`, plus `scoring_client_node.py` (new)
- `src/perception/lite3_perception/config/{competition.yaml (new),perception.yaml,classes.yaml,prompts.yaml}`
- `src/perception/lite3_perception/launch/{perception,perception_bag}.launch.py`
- `src/perception/lite3_perception/test/{test_interfaces,test_launch,test_competition (new),test_stub_endpoints (new)}.py`
- `docs/perception/HISTORY_PERCEPTION.md`

## Gate tests

From spec section 15 P0, plus G7 (added).

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `colcon build --packages-up-to lite3_perception` | Exit code 0, no warnings from our packages |
| G2 | AUTO | `colcon test --packages-select lite3_perception lite3_perception_interfaces` | All tests pass (lint included) |
| G3 | AUTO | `launch_testing`: start `perception.launch.py` (`test/test_launch.py`) | All six nodes alive after 10 s |
| G4 | AUTO | `ros2 interface show` for each internal type (also `test/test_interfaces.py`) | Fields match section 4 |
| G5 | AUTO | `pytest` for `competition.py` (`test/test_competition.py`) | Valid file loads; an unknown label, scene or task type is rejected |
| G6 | HUMAN | Stub reporter publishes a fake `Report` and marker | Visible in RViz on the laptop over RI_network |
| G7 | AUTO (added) | `test/test_stub_endpoints.py` | One `SceneRequest` gives one `SceneResult` per backend; one `TaskSubmission` gives one `TaskStatus`; with the fake report off, five STATUS_NONE reports and a marker array that only clears |
| G8 | AUTO (added) | `test/test_fake_report.py` (`publish_fake_report:=true`) | Late subscriber gets five reports in `arena`; M03 DRY_RUN in cell (1, 0) at (1.02, 0); one sphere and one `M03: dry_run` label |
| G9 | AUTO (added) | `test/test_contract.py`, `test/test_cells.py` | `lite3_interfaces` fields and constants and contract QoS match `docs/SPEC.md` 7.1-7.2; `arena.yaml` loads with pitch 1.02 and invalid files are rejected |

G1-G5 and G7 could pass before the shared commit. G6, G8, G9 and the final gate run come after task 7, on the branch rebased onto `main` with the new contract. G8 checks locally what G6 checks over the network.

### G6 procedure (HUMAN; after task 7)

- **Branch and commit to test:** `perception/p0-skeleton` at `4ffaf64` or any later commit (later P0 commits change only docs), on `main` `df780c7`.
- **Setup:** two machines on RI_network with the same `ROS_DOMAIN_ID` (still TODO(both); use any non-default value agreed with Luke, e.g. `export ROS_DOMAIN_ID=<n>` in every terminal on both machines):
  - **Publisher:** the robot or a dev machine with this branch checked out and built: `colcon build --packages-up-to lite3_perception`. The robot needs the branch pushed first.
  - **Laptop:** `lite3_interfaces` built from `main` `df780c7` or later, since the new `Report` fields are needed: `git pull origin main && colcon build --packages-select lite3_interfaces && source install/setup.bash`.
- **Steps:**
  1. On the robot or dev machine: `source install/setup.bash && ros2 launch lite3_perception perception.launch.py publish_fake_report:=true`
  2. On the laptop: `ros2 topic echo /reports`. Start it after step 1, so the check also covers transient local.
  3. On the laptop: run `rviz2` with Fixed Frame `arena` (type it in), and add a MarkerArray display on `/reports/markers` with Durability `Transient Local`. If RViz reports that frame `arena` does not exist and draws nothing, give it a frame with `ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id arena` in another laptop terminal.
- **Expected:**
  - one `Report` per task in `competition.yaml` (M01-M05);
  - M03 with `has_cell` true, cell (1, 0), position (1.02, 0, 0), status DRY_RUN (6);
  - the others STATUS_NONE;
  - in RViz, a grey sphere at (1.02, 0) labelled `M03: dry_run`.
- **Pass:** the reports are echoed and the marker is drawn on the laptop over RI_network, including for a late subscriber.
- **Record:** the `ROS_DOMAIN_ID` used, an RViz screenshot, the echoed M03 report, and whether the late subscription received it.

## Facts to verify

- PyYAML on the robot: `python3-yaml` is normally installed with ROS 2 Humble (UNVERIFIED on the robot; checked by `rosdep`).
- Side camera topics: still TODO(perception), UNVERIFIED (spec section 5 placeholders used).
- `/imu/data` message type: `sensor_msgs/Imu` at about 26 Hz in `base_link`, verified from bag `lite3_20261111_113754` on 2026-11-16. The reporter stub subscribes with that type.

## Risks and open questions

- **Q1: proceed before Luke agrees?** Proposed: yes, with task 7 deferred. If Luke changes the contract proposal, only task 7 changes.
- **Q2: the `scoring_client` start-up refusal** (spec 13.4: refuse to start with `dry_run` false and the placeholder group ID). With the spec defaults (`dry_run` false, `group00_XXXX`), the node would exit at launch and G3 would fail. Proposed: leave the refusal for P5, where the client gains real HTTP; in P0 the stub never sends anything. Alternative: implement it now and set `dry_run: true` in `perception.yaml` until the group ID is registered. That departs from the spec default.
- **Q3: the reporter exits on an invalid `competition.yaml`.** This is required by spec section 14 and is safe in P0 because the shipped file is valid.
- Revision 1's G5 HUMAN gate (fake room-based report) was never run. It is replaced by G6.
