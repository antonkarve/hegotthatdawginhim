# Perception Section History

Entries follow `AGENTS.md` section 7 and are appended at the bottom.

## 2026-11-11 | P0 | Initial repository structure
- By: Anton (bootstrap via Claude Code)
- Changed: `CLAUDE.md`, `.gitignore`, `src/perception/CLAUDE.md`, `src/mission_nav/CLAUDE.md`, `docs/perception/HISTORY_PERCEPTION.md`, `docs/perception/plans/`, `docs/mission_nav/SPEC_MISSION_NAV.md` (placeholder), `docs/mission_nav/HISTORY_MISSION_NAV.md`, `docs/mission_nav/plans/`, `src/lite3_interfaces/` (`Report`, `Hint`, `AttentionRequest`, `MissionState` per `docs/SPEC.md` section 7.2), `src/lite3_bringup/` (`config/mission.yaml` per section 7.4, empty `launch/` and `urdf/`)
- Why: one-time bootstrap of the shared structure and both section skeletons, done outside the normal phase workflow. Perception packages are left to phase P0.
- Tests: `colcon build --symlink-install` succeeded; `ros2 interface show` for each `lite3_interfaces` message matches `docs/SPEC.md` section 7.2
- Open: package licence is `TODO` in `lite3_interfaces` and `lite3_bringup`; `models/.gitkeep` is allowed by `.gitignore` but not yet created (created with `lite3_perception` in P0)

## 2026-11-12 | P0 | Plan written; owner directed implementation
- By: Claude Code (agent)
- Changed: `docs/perception/plans/PLAN_P0_PERCEPTION.md`
- Why: Anton asked in the session to build and test what P0 still needs. That request was taken as approval to implement in the same session; the plan was written first and implementation followed without a separate approval step.
- Tests: none
- Open: none

## 2026-11-12 | P0 | Skeleton packages, stub nodes, config, launch, tests
- By: Claude Code (agent)
- Changed: `src/perception/lite3_perception_interfaces/` (spec section 4 types); `src/perception/lite3_perception/` (five stub nodes, `contract_qos.py`, `ros_params.py`, `camera_io.py`, `config/{perception,cameras,classes,prompts}.yaml`, `launch/perception{,_bag}.launch.py`, tests)
- Why:
  - Parameters are declared typed with no default in code, so values come only from `config/`; a missing value fails at startup (`ParameterUninitializedException`) instead of running on a hidden default.
  - Contract QoS lives in `contract_qos.py` as fixed values, since `docs/SPEC.md` 7.1 fixes them; they are not tunables.
  - `rclpy` has no `image_transport`, so `cameras.yaml` has a `transport` per camera and nodes subscribe to `<image_topic>/compressed` directly. The front camera is recorded only as `/camera/color/image_raw/compressed`.
  - `classes.yaml` and `prompts.yaml` are plain YAML read by path (class names such as `dining table` are not valid ROS parameter names); the launch file passes their paths and the shared `mission.yaml` path.
  - Reporter `publish_fake_report` (default false) exists only for the P0 HUMAN gate.
  - `scene_query` stub aborts every goal with `success=false`, `error="not_implemented"`.
  - No `ament_copyright` test: the licence is still `TODO`, as in the shared packages.
  - `base_link_height_m` is left out of `perception.yaml` until measured in P2.
- Tests: see the gate entry below.
- Open: `vision_msgs` not installed on the dev machine or robot (see gate entry); side camera topics UNVERIFIED; front camera HFOV discrepancy (below).

## 2026-11-12 | P0 | Verified front camera and lidar frames from bag
- By: Claude Code (agent)
- Changed: `SPEC_PERCEPTION.md` sections 5 and 13; `config/cameras.yaml`
- Why: read `/tf_static` and message headers from bag `lite3_20261111_113754`: colour images and `camera_info` use `camera_color_optical_frame`; `/livox/points` (`sensor_msgs/PointCloud2`) uses `livox_frame`; static tree `base_link -> camera_link -> camera_depth_frame -> camera_color_frame -> camera_color_optical_frame` and `base_link -> livox_frame`. Colour stream is 640 x 480 with fx = 460.1, which gives a horizontal FOV of about 70 deg, not the 90 deg team figure. 90 deg is kept in config pending the owner's decision.
- Tests: bag read with `rosbag2_py`
- Open: front HFOV (70 vs 90 deg); `docs/SPEC.md` section 6 still lists the lidar frame as TODO(mission_nav)/UNVERIFIED. This is a shared file, so the change is proposed to the owner, not made.

## 2026-11-12 | P0 | AUTO gate tests passed; HUMAN gate pending
- By: Claude Code (agent)
- Changed: none (test run)
- Why: P0 AUTO gate on `perception/p0-skeleton` at `3fd63a6` (code identical to `c13b2a8`). `git fetch origin` failed (no GitHub credentials in the agent shell), so the branch is based on local `main` at `aebd3a4`, the last known `origin/main`. `vision_msgs` is not installed; the tests ran against `ros-humble-vision-msgs` 4.1.1 downloaded with `apt-get download` and extracted into a temporary overlay (no system change). The gate is not passed until it is re-run with the apt package installed.
- Tests:
  - G1 AUTO `colcon build --packages-up-to lite3_perception`: exit 0, no warnings in our packages' build logs.
  - G2 AUTO `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 13 tests, 0 failures, 0 skipped (flake8, pep257, 6 interface field tests, launch test; lint_cmake and xmllint for the interfaces package).
  - G3 AUTO `test/test_launch.py` (`launch_testing`, ROS domain isolated): five processes running and five nodes in the graph after 10 s; clean exit codes on shutdown. Passed.
  - G4 AUTO `ros2 interface show` for the three msgs and the action: matches section 4 exactly; also checked field by field in `test/test_interfaces.py`.
  - G5 HUMAN (fake report in RViz over RI_network): not run. Local check only: with `publish_fake_report:=true`, a late subscriber received the report and both markers on `/reports` and `/reports/markers` (RELIABLE, TRANSIENT_LOCAL).
- Open: owner to install `ros-humble-vision-msgs` (dev machine and robot) and re-run G1-G4; owner to run G5 (procedure in `PLAN_P0_PERCEPTION.md`); `git fetch` and rebase before merge.

## 2026-11-12 | P0 | AUTO gate re-run with apt vision_msgs
- By: Claude Code (agent)
- Changed: none (test run)
- Why: Anton ran `rosdep install --from-paths src --ignore-src -y`, which installed `ros-humble-vision-msgs` to `/opt/ros/humble`. G1-G4 were re-run without the temporary overlay, in a clean environment (`env -i`, only `/opt/ros/humble` and the workspace sourced), after deleting `build/` and `install/` for both perception packages. Branch `perception/p0-skeleton` at `9663150`. `git fetch origin` still fails in the agent shell (no GitHub credentials); base is local `main` at `aebd3a4`.
- Tests:
  - G1 AUTO `colcon build --packages-up-to lite3_perception`: exit 0, no warnings.
  - G2 AUTO `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 13 tests, 0 failures, 0 skipped.
  - G3 AUTO `test/test_launch.py`: all five nodes alive after 10 s, clean exit codes. Passed.
  - G4 AUTO `ros2 interface show` for the three msgs and the action: fields match the definitions in section 4 (12, 2, 4 and 21 fields); `test/test_interfaces.py` passed.
- Open: G5 HUMAN not yet run; fetch and rebase onto `origin/main` before merge.

## 2026-11-16 | P0 | Section spec replaced with booklet v5.1 version
- By: Claude Code (agent), from Anton's updated spec
- Changed: `docs/perception/SPEC_PERCEPTION.md`
- Why: Anton rewrote the spec for booklet v5.1 and coordinator clarifications: one scene per cell, so cells replace rooms; per-cell VLM queries to the course and a cloud VLM; votes and task assignment for M01-M05; new `scoring_client` node and internal messages (`SceneRequest`, `SceneResult`, `TaskSubmission`, `TaskStatus`) replacing `SceneQuery.action`; `competition.yaml`. QR-survivor linking, clues and room reports removed (section 17). While merging, the camera-frame facts verified on 2026-11-12 (`camera_color_optical_frame`, compressed-only recording, HFOV note) were kept, and PAUSED and MANUAL were added to the mission-state table (10.8) to match the contract on `main`.
- Tests: none (spec change)
- Open: the P0 scope changed (six nodes, new internal types, `core/competition.py` with a new gate test), so the P0 AUTO gate results logged above do not cover the new spec; P0 code to be updated and the gate re-run. MANUAL behaviour depends on a coordinator answer (rule 3). Shared `docs/SPEC.md` update is proposed separately and needs Luke's agreement.

## 2026-11-16 | P0 | Shared contract proposal for booklet v5.1 drafted
- By: Claude Code (agent)
- Changed: `docs/perception/proposals/2026-11-16_booklet_v51/` (proposed `docs/SPEC.md`, `Report.msg`, `Hint.msg`, `AttentionRequest.msg`, `arena.yaml`, deletion of `mission.yaml`, `shared.patch`, README)
- Why: the v5.1 section spec depends on a cell-based contract and per-task `Report`. Shared files cannot be changed without both owners, so the change is drafted inside the perception section for Luke to review. Mission_nav proposals 1-9 (merged 2026-11-14) are kept; room coverage becomes cell coverage, pending Luke's agreement.
- Tests: `git apply --check` against `origin/main` `99b3cb2` passes; `colcon build --packages-select lite3_interfaces lite3_bringup` with the patch applied (scratch worktree) passes.
- Open: Luke to confirm `Hint`, `AttentionRequest`, cell coverage; mission_nav `_on_report` uses `msg.id`, which the new `Report` drops; mission_nav tests not run against the new messages.

## 2026-11-16 | P0 | Plan revision 2 approved
- By: Anton (approval); Claude Code (agent)
- Changed: `docs/perception/plans/PLAN_P0_PERCEPTION.md`, `docs/perception/SPEC_PERCEPTION.md` (13.4, P5 gate)
- Why: P0 redone for the v5.1 spec. Anton approved starting before Luke agrees to the shared contract proposal, with task 7 (per-task `Report`, alerts, `arena.yaml`) held back until the shared commit lands. The scoring_client start-up refusal (dry_run false with placeholder group ID) is deferred to P5: with spec defaults it would stop the P0 stub from launching, and the stub sends nothing. A P5 AUTO gate test for the refusal was added so the requirement is not lost.
- Tests: none
- Open: task 7 and G6 wait for the shared commit.

## 2026-11-16 | P0 | Tasks 1-6 of plan revision 2 done; AUTO checks pass
- By: Claude Code (agent)
- Changed:
  - `lite3_perception_interfaces`: `SceneQuery.action` removed; `LocatedDetection.facing` replaced by `camera_position`; `SceneRequest`, `SceneResult`, `TaskSubmission` and `TaskStatus` added.
  - `core/competition.py` and `config/competition.yaml` added.
  - `perception.yaml`, `classes.yaml` (`toy_furniture` removed) and `prompts.yaml` rewritten.
  - The `scoring_client` stub added. `scene_query` now uses topics instead of the action. The reporter has the new endpoints and exits on an invalid `competition.yaml`, as do `scene_query` and `scoring_client`.
  - The launch files start six nodes and take a `competition_path` argument; the `lite3_bringup` dependency is dropped until `arena.yaml` exists.
  - New `internal_qos.py` and `test_stub_endpoints.py` (G7).
- Why: plan revision 2, approved today. The reporter still publishes its fake report on the old `Report` fields (frame `map`) so the branch keeps working against today's `main`; task 7 switches it once the shared contract lands.
- Tests: on `perception/p0-skeleton` at `3dcf0a3`, rebased on `origin/main` `99b3cb2`, after a clean build (`build/`, `install/` and `log/` removed), with `ROS_DOMAIN_ID=87`:
  - G1 `colcon build --packages-up-to lite3_perception`: exit 0, no warnings.
  - G2 `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 50 tests, 0 failures, 0 skipped.
  - G3 `test_launch.py`: six nodes alive after 10 s; clean exit codes.
  - G4 `ros2 interface show` for all seven messages: field counts 12, 2, 4, 6, 16, 10, 6 match section 4, and the per-field checks in `test_interfaces.py` pass; no action types remain.
  - G5 `pytest test/test_competition.py`: 34 passed (shipped file loads; unknown label, scene and task type rejected, plus file-shape cases).
  - G7 `test_stub_endpoints.py`: one result per backend; one DRY_RUN status per submission.
  - Manual check: the reporter given a `competition.yaml` with label `bandage` exits with code 1 and a single FATAL line.
- Open: gate not passed. Task 7 and G6 (HUMAN) wait for the shared contract commit. G7 fails if another perception instance runs on the same `ROS_DOMAIN_ID`: a duplicate run seen during testing was a leftover launch of mine, not a code fault.

## 2026-11-16 | P0 | Contract proposal revision 2 after mission_nav review
- By: Anton (decisions); Claude Code (agent)
- Changed:
  - `docs/perception/proposals/2026-11-16_booklet_v51/`: proposed `SPEC.md`, the four `.msg` files, `shared.patch`, README.
  - `docs/perception/SPEC_PERCEPTION.md`: 8.3, 10.6, 10.7, section 16.
- Why: Luke's review (`mission_nav_review_booklet_v51.md`) raised 13 items. Anton's decisions:
  - Task-progress row removed.
  - Stairs hint `position` = nearest observed point where the stairs meet the floor (approximate); stairs are always one cell.
  - `hint_id` added rather than a cell-based merge rule.
  - Proposed `/perception/ready_to_finish` mechanism recorded in SPEC section 10, next to the coordinator question on when submissions close.
  - No yaw turn at cell centres.
  - `MissionState.msg` gets the comment-only change.

  All of Luke's ACTION items were applied as written. Two errors from revision 1 were fixed: the detour cap had been dropped, and the `MissionState` block did not match its file. Coordinator sources were recorded: "max one scene per cell / 1 cell per scene" and the fixed hazard list, both written messages on 15 Nov. All cells are reachable (Anton). Perception's own spec now uses frame-time hint stamps (it previously asked for fresh stamps, which defeats the curtain freshness rule) and the stairs floor point.
- Tests:
  - `git apply --check` against `origin/main` `99b3cb2` passes.
  - All four SPEC message blocks are byte-identical to their `.msg` files (script, in the patched worktree).
  - `colcon build --packages-select lite3_interfaces lite3_bringup` passes with the patch applied.
- Open: Luke's final agreement, and his confirmation that mission_nav owns the `map -> arena` node. P0 task 7 must now also fill `hint_id`, frame-time stamps and `AttentionRequest.point`. Anton is checking directly with Luke whether `base_footprint -> base_link` carries body height, pitch and roll (needed by the height check, 9.3).

## 2026-11-17 | P0 | Facts verified from bag lite3_20261111_113754
- By: Claude Code (agent), from a bag review by another agent (2026-11-16), spot-checked against the bag
- Changed: `SPEC_PERCEPTION.md` sections 5, 15 (bags table), 16; `config/cameras.yaml` (front `hfov_deg` 69.6); `config/perception.yaml` (`/imu/data` comment); P0 plan facts list
- Why: the bag answers several UNVERIFIED items. Checked here from `metadata.yaml` and one message per topic with `rosbag2_py`:
  - `/imu/data`: `sensor_msgs/Imu`, about 26 Hz, frame `base_link`.
  - `/livox/points`: `PointCloud2`, frame `livox_frame`, fields x y z t intensity tag line, about 19 900 points, about 10 Hz. `/livox/imu`: `Imu` in `livox_frame`.
  - `/camera/depth/image_raw`: 16UC1, 640 x 480, `camera_depth_optical_frame`.
  - `/leg_odom`: `PoseWithCovarianceStamped` in `odom`. `/leg_odom2`: `Odometry` with an empty frame. `/joint_states`: 12 joints, empty frame.

  From the reviewing agent and not re-checked:
  - Colour intrinsics fx 460.08 at 640 x 480, which gives HFOV 69.6 deg; the 90 deg team figure is replaced in config.
  - Depth fx 373.96; depth is not registered to colour.
  - `/tf_static` mounts: camera pitched about 20 deg down, lidar about 15 deg down. Whether these are measured or defaults is UNVERIFIED.

  The bag was hand-carried (Anton): `/tf` has 0 messages and odometry is frozen, so nothing in `arena` can be tested from it. Its QR code was made by Anton and Luke before booklet v5.1, so its text is not evidence about competition QR codes. Decisions keep following the spec (Anton).
- Tests: none (documentation and config comments); `colcon test` re-run after the config change, see the next entry.
- Open: side cameras are missing from all data, so the P1 rate gate (every camera) cannot pass until they are installed. Which depth registration method to use is open. Data still to collect: `walk_cells` with the robot walking, ground truth and every scene; `people_outside`; `stairs_terrain_curtain`; calibration bags.

## 2026-11-17 | P3 | QR decoder: zxing-cpp instead of OpenCV QRCodeDetector
- By: Anton (approval); Claude Code (agent); evaluation by another agent on 2026-11-16
- Changed: `SPEC_PERCEPTION.md` 3 (layout: `core/qr_decode.py`), 6.3 (decoder, retry order, robot install command), P3 gate (robot install check added)
- Why: the Ubuntu 22.04 apt OpenCV (`python3-opencv` 4.5.4) is built without QUIRC. `QRCodeDetector` detects codes but logs "Library QUIRC is not linked. No decoding is performed." All 2 364 front frames of the bag were decoded as whole grayscale frames, with packages installed into a scratch folder only:

  | Decoder | Scale | Frames decoded | ms/frame |
  |---|---|---|---|
  | OpenCV `QRCodeDetector` with QUIRC (pip 4.10.0.84) | 1x | 44 | 10.5 |
  | | 2x | 126 | 47.2 |
  | OpenCV WeChat (pip contrib 4.10.0.84) | 1x | 133 | 70.3 |
  | | 2x | 150 | 343.1 |
  | zxing-cpp 3.1.1 | 1x | 133 | 8.1 |
  | | 2x | 137 | 23.1 |

  None of the 723 decodes gave a wrong text. zxing-cpp at 1x matches WeChat at 1x, at about 1/9 of its cost, and is within 17 frames of the best result (WeChat 2x) at about 1/40 of its cost. It works with the system numpy 1.21.5 and system `cv2` 4.5.4 and does not replace `cv2`. Pip OpenCV wheels were rejected because they shadow the system `cv2` for every Python process of the user, and may need numpy 2 (UNVERIFIED).
- Tests: none yet (implementation is P3)
- Open: the P3 plan adds `zxing-cpp==3.1.1` to `requirements.txt`, the `core/qr_decode.py` wrapper and bag fixtures, and copies the robot install step from 6.3. Anton runs the install on the robot. Whether the robot has `pip` and internet access is UNVERIFIED.

## 2026-11-17 | P0 | Bag facts added to the contract proposal
- By: Anton (approval); Claude Code (agent)
- Changed: `docs/perception/proposals/2026-11-16_booklet_v51/` (`docs/SPEC.md` sections 3, 6, 7.3 and changelog; `shared.patch`; README)
- Why: Anton asked for the verified Livox frame and robot topic types to go into the pending shared commit rather than a later one. Two related facts that would otherwise leave the proposal stating known-wrong values were added in the same pass and flagged for Luke: the Orbbec frame names and the front HFOV (69.6 deg, so the cell-coverage row now says about 290 deg, not 310). `/tf_static` was read directly from the bag to confirm the frame names and mount values.
- Tests: `git apply --check` against `origin/main` `99b3cb2` passes; all four message blocks are byte-identical to their `.msg` files; `lite3_interfaces` and `lite3_bringup` build with the patch.
- Open: Luke to review the added facts along with his final agreement.

## 2026-11-17 | P0 | Side cameras recorded; contract proposal agreed
- By: Anton (decisions); Claude Code (agent)
- Changed:
  - `SPEC_PERCEPTION.md`: section 5 (side cameras), P1 scope and gate, section 16.
  - `config/cameras.yaml`: side-camera topics `/cam_left`, `/cam_right` and optical frames.
  - `docs/perception/notes/2026-11-17_side_camera_integration.md`: the test-session note, kept as a reference.
  - The proposal (`SPEC.md` sections 3, 6, 10; changelog; README; `shared.patch`).
- Why: side-camera test session on the robot, 2026-11-17 (see the note).
  - Facts recorded:
    - DECXIN OG05B10 UVC modules, both with serial `20000001`.
    - The container exposes `/dev/camera1` (port 1) and `/dev/camera2` (port 3), mapped by physical port; never use `/dev/videoN`.
    - `usb_cam` fails in the container; `v4l2_camera` works.
    - The modes table, the measured rates, and the exposure reset at node start-up.
  - Anton's decisions:
    - Namespaces `/cam_left` and `/cam_right`, with mount frames `cam_left`/`cam_right` and optical frames `cam_left_optical_frame`/`cam_right_optical_frame` for images. The shared frames table is changed through the proposal.
    - The side-camera drivers launch from `lite3_perception`, not `lite3_bringup`, so no shared change is needed.
    - Bringup is the first task of P1 (`v4l2_camera` exec dependency, `side_cameras.launch.py`, `side_cameras.yaml`, calibration file paths).
    - A P1 HUMAN gate test for both side cameras was added.
  - Anton confirmed with Luke that the proposal can go to `main`. The pending markers were changed to agreed, including mission_nav owning the `map -> arena` node.
- Tests: `git apply --check` against `origin/main` `99b3cb2` passes; all four message blocks are byte-identical to their `.msg` files; shared packages build; `colcon test` for perception, see below.
- Open: left/right port assignment, mounts, encoding choice and CPU load, exposure under site lighting, MJPG decoding in `v4l2_camera`, calibration. Anton runs `rosdep install` for `v4l2_camera` when P1 adds it.

## 2026-11-17 | P0 | Shared contract on main; task 7 done; AUTO gate passed
- By: Anton (shared commit); Claude Code (agent)
- Changed:
  - Shared contract: Anton committed `df780c7` (`shared: apply booklet v5.1 contract`, content identical to the proposal, checked file by file). Pushed to `main` as a fast-forward from `99b3cb2`.
  - Rebase: `perception/p0-skeleton` rebased onto it with no conflicts; clean build.
  - Task 7:
    - The reporter publishes one `Report` per task (STATUS_NONE) in `arena`, plus status-coloured markers (DELETEALL first). With `publish_fake_report`, M03 is shown as DRY_RUN in cell (1, 0).
    - `arena.yaml` is loaded through the new `core/cells.py`. The reporter exits on an invalid `arena.yaml`, as it does on an invalid `competition.yaml`.
    - `/perception/alerts` publishers added in the reporter and scoring_client.
    - `/reports` QoS changed to keep last 20.
    - `Report.STATUS_DRY_RUN` used in scoring_client.
    - The `lite3_bringup` exec dependency is restored.
  - Tests added: G8 (`test_fake_report.py`) and G9 (`test_contract.py`, `test_cells.py`).
- Why: P0 plan revision 2, task 7. Before Anton's commit, mission_nav's 29 tests passed against `origin/main` with the patch applied, so the shared commit does not break `main`. Mission_nav's `msg.id` use only fails at runtime, and Luke has agreed to fix it.
- Tests: `perception/p0-skeleton` at `4ffaf64` on `main` `df780c7`, clean build (`build/`, `install/` and `log/` removed), `ROS_DOMAIN_ID=87`:
  - G1 build: exit 0, 0 warnings.
  - G2 `colcon test`: 78 tests, 0 failures, 0 skipped.
  - G3 six nodes alive after 10 s.
  - G4 seven internal messages match section 4 (field counts 12, 2, 4, 6, 16, 10, 6).
  - G5 `test_competition.py` passed.
  - G7 stub endpoints and default reports passed.
  - G8 fake report and markers passed.
  - G9 contract fields, constants, QoS and `arena.yaml` passed. G5 and G9 were also run with plain pytest: 61 passed.
- Open: G6 HUMAN (Anton, over RI_network; procedure in the plan). Then the gate entry and the merge. Luke to update mission_nav for the new contract.

## 2026-11-17 | P0 | GATE P0 PASSED
- By: Anton (G6); Claude Code (agent, AUTO tests and merge)
- Changed: none (gate record); merge of `perception/p0-skeleton` into `main`
- Why: every P0 gate test of plan revision 2 has passed. Code tested at `4ffaf64` on `main` `df780c7`; later branch commits change only docs.
- Tests:
  - G1 AUTO `colcon build --packages-up-to lite3_perception`: pass (exit 0, 0 warnings), agent, 2026-11-17, clean build.
  - G2 AUTO `colcon test --packages-select lite3_perception lite3_perception_interfaces`: pass (78 tests, 0 failures, 0 skipped), agent, 2026-11-17.
  - G3 AUTO `test_launch.py`: pass (six nodes alive after 10 s, clean exit codes), agent, 2026-11-17.
  - G4 AUTO `ros2 interface show` and `test_interfaces.py`: pass (seven messages match section 4), agent, 2026-11-17.
  - G5 AUTO `test_competition.py`: pass, agent, 2026-11-17.
  - G6 HUMAN fake `Report` and marker on the laptop over RI_network: pass, run by Anton on 2026-11-17.
    - Setup: dev machine as publisher, `ROS_DOMAIN_ID=9`.
    - `/reports` echoed M01-M05 in `arena`. M03 had `scene_type` kitchen, cell (1, 0), position (1.02, 0, 0), status 6, detail "P0 fake report"; the other four had status 0.
    - A late subscriber received the reports.
    - RViz showed a grey sphere at (1.02, 0) labelled `M03: dry_run`.
  - G7 AUTO `test_stub_endpoints.py`: pass, agent, 2026-11-17.
  - G8 AUTO `test_fake_report.py`: pass, agent, 2026-11-17.
  - G9 AUTO `test_contract.py`, `test_cells.py`: pass, agent, 2026-11-17.
- Merge: `perception/p0-skeleton` fast-forwarded into `main` at the commit that adds this entry, on top of `main` `df780c7`. `main` had not moved since the gate run, so the AUTO tests were not re-run.
- Open: `ROS_DOMAIN_ID` 9 used for G6. Recording it in `AGENTS.md` section 5 and `docs/SPEC.md` section 3 is a shared change for the owners. Next phase: P1 (side-camera bringup first, then the detector), after a P1 plan is approved.

## 2026-11-17 | P1 | Missing cells and blocked centres: shared proposal and query trigger
- By: Anton (decisions); Claude Code (agent)
- Changed:
  - `docs/perception/proposals/2026-11-17_cell_reachability/`: proposed `docs/SPEC.md` and `shared.patch` against `main` `d70c814`.
    - Section 1 gains two arena notes: the layout may leave out grid positions; props may block a cell centre.
    - Section 6.2: a cell index does not mean the cell exists or that its centre is free.
    - Section 7.3 "Cell coverage" row: "All cells are reachable" is replaced. Exploration visits every cell it can enter, as close to the centre as free space allows, and perception queries at the closest approach.
    - A changelog row, marked Luke pending.
  - `SPEC_PERCEPTION.md`:
    - 6.3 and 10.3 wording;
    - 10.1, the closest-approach trigger;
    - 10.2, frames at the query moment, and the open-view check cast from the camera position;
    - bags table;
    - P6 gate: an AUTO trigger test added.
  - `perception.yaml` and the reporter stub: `query_min_inside_m` (0.15), `query_retreat_m` (0.1), `frame_buffer_s` (5).
- Why: Anton, 2026-11-17: "all cells are reachable" is too broad. Props in a scene cell may leave no room at its centre, and the competition layout may leave grid positions out. With the old 0.25 m trigger, a cell whose centre is blocked would never be queried, and those are the scene cells the tasks depend on. The facts are attributed to Anton (team), not the coordinators.
- Tests: `git apply --check` of `shared.patch` against `origin/main` passes; perception `colcon test`, see below.
- Open: Luke's agreement. After that, Anton applies the shared patch in a shared-only commit, and mission_nav implements "nearest free point in the cell" for blocked centres.

## 2026-11-17 | P1 | Cell-reachability proposal agreed by mission_nav
- By: Luke (agreement, reported by Anton); Claude Code (agent)
- Changed: `docs/perception/proposals/2026-11-17_cell_reachability/` (status agreed; changelog row "Anton; Luke"; `shared.patch` regenerated against `main` `d70c814`)
- Why: Luke approved the proposal. Next, Anton applies `shared.patch` to `docs/SPEC.md` in a shared-only commit, then this branch is merged.
- Tests: `git apply --check` against `origin/main` `d70c814` passes.
- Open: mission_nav implements "nearest free point in the cell" for blocked centres.

## 2026-11-17 | P1 | Merge perception/cell-reachability
- By: Anton (shared commit, merge instruction); Claude Code (agent)
- Changed: none beyond the branch; merge record
- Why:
  - Anton applied the agreed `shared.patch` as `8faf1a8` (`shared: cell coverage for missing cells and blocked centres`). Its `docs/SPEC.md` is identical to the agreed proposal (checked with `diff`).
  - `perception/cell-reachability` was rebased onto it with no conflicts, then fast-forwarded into `main` at the commit that adds this entry.
  - The branch changes specs, config and the reporter's parameter list, not a phase, so it has no phase gate.
- Tests: AUTO re-run on the rebased branch at `27dd1f0` on `main` `8faf1a8`, incremental build (the incoming change touched only `docs/SPEC.md`): `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 78 tests, 0 failures, 0 skipped.
- Open:
  - Mission_nav implements "nearest free point in the cell".
  - `perception/p1-detector` is to be rebased onto this `main`.

## 2026-11-17 | P1 | Plan written; open questions decided
- By: Anton (decisions); Claude Code (agent)
- Changed: `docs/perception/plans/PLAN_P1_PERCEPTION.md`
- Why: P1 plan for side-camera bringup and the detector. Anton's decisions:
  - The detector uses the OpenVINO runtime directly, with our own letterbox and NMS in `core/` (spec 7's fallback). Ultralytics needs PyTorch, and its pip install may upgrade numpy in `~/.local`, which every ROS Python process would then load. Ultralytics is kept to a dev-machine venv for export and a parity check.
  - Weights stay in the gitignored `models/`, with export commands and sha256 sums in `tools/models.yaml`; they are copied to the robot with `rsync`.
  - The detector exits with FATAL if the model is missing.
  - G3 may run on `walk_cells_provisional_20261117`, a walking bag recorded with the cameras not yet in their confirmed positions. G3 measures rates only, so mount positions do not affect it. P2 and P6 need a `walk_cells` bag recorded after the mounts are fixed.
  - The debug image is also published as JPEG on `<topic>/compressed`.
  - Installs approved: the export venv with `ultralytics` and `torch`, `pip install --user` of `openvino` on the dev machine and the robot, `rosdep install` for `v4l2_camera`.
- Tests: none
- Open: OpenVINO compatibility with the system numpy 1.21.5 (plan task 4).

## 2026-11-17 | P1 | Tasks 1-10: side-camera bringup and detector
- By: Claude Code (agent)
- Changed: `lite3_perception`: `side_cameras.launch.py`, `side_cameras.yaml`, `config/calibration/`, `v4l2_camera` exec dependency; `core/{side_cameras,images,detection,openvino_model,rate_stats,proc_stats}.py`; detector node; `perception.yaml` detector block; launch arguments `publish_debug_image` and `cameras_path`; `setup.py` installs model directories from `models/`; `requirements.txt` (`openvino==2026.4.1`); `tools/{export_detector,check_parity,topic_rate,proc_monitor}.py`, `tools/models.yaml`, `tools/requirements-export.txt`; tests; three fixture JPEGs from `depth_rgb_snapshots`. Spec sections 3, 4, 6.1, 7, 16; plan file list.
- Why:
  - Side-camera settings are plain YAML turned into node parameters by `core/side_cameras.py`. It rejects `/dev/videoN` and `/dev/v4l/` paths, and left and right sharing a device, frame or calibration URL. Launch arguments `left_device` and `right_device` swap the sides without an edit.
  - No calibration placeholder is committed; the driver warns until P2 adds the files.
  - `exposure_dynamic_framerate` is set as a bool: the driver's type for it is UNVERIFIED, checked in H1.
  - Detector frames are gated on image stamps with a phase-locked schedule, so live runs and replay match and 23.5 Hz input gives 10 Hz output.
  - One worker thread runs inference; the executor only gates frames into a one-slot-per-camera store, newest wins.
  - NMS runs per our class, not per model class, so P8 classes mapped together suppress each other.
  - `topic_rate.py` reads only the header stamp from serialized messages, so large images do not slow it down.
  - Ultralytics needs a directory named `*_openvino_model`; `check_parity.py` points it at a symlink.
  - `python3-venv` is not installed, so the export venv was made with `--without-pip` and pip bootstrapped from the system pip.
- Verified facts:
  - Ultralytics 8.4.215 requires `torch`, and installs numpy 2.2.6 and `opencv-python` 5.0.
  - `openvino` 2026.4.1 requires numpy >=1.16.6,<2.6. It runs with the system numpy 1.21.5 and `cv2` 4.5.4, and installing it with `--user` upgraded nothing.
  - The YOLO11n export at 416 has input (1, 3, 416, 416) and output (1, 84, 3549).
  - Re-exporting gives identical `.xml` and `.bin` files; only `metadata.yaml` (export date) changes.
  - Inference on the dev machine (not the NUC), per frame:

    | Model | 1 thread | 2 threads | 4 threads |
    |---|---|---|---|
    | FP32 | 38 ms | 23 ms | 13 ms |
    | INT8 | 25 ms | 15 ms | 9 ms |

  - The COCO model misses the small or partly visible printed survivors in snapshots 0002, 0011, 0014, 0015 and 0017, and fires on real people in 0007, 0012, 0020 and 0024. Input for H3 and P8.
- Tests: on `perception/p1-detector` at `11a462c`, `ROS_DOMAIN_ID` 86-89 with `ROS_LOCALHOST_ONLY=1`:
  - `colcon test`: 162 tests, 0 failures, 1 skipped. The skip is G3 (`test_bag_rates.py`), waiting for the `walk_cells` bag.
  - G7 `tools/check_parity.py` on the 3 fixtures and all 25 snapshots: PASS, identical detections, IoU 1.000, same scores.
  - G3 developer check on `lite3_20261111_113754`, front camera only, all six nodes running: 9.77 Hz (98%). Not a gate result.
  - Manual: a missing model and an `imgsz` mismatch each give one FATAL line and exit 1.
- Open:
  - G3 on `walk_cells_provisional_20261117`, and H1-H3 on the robot.
  - Anton to run `rosdep install --from-paths src --ignore-src -y` (installs `v4l2_camera`) on the dev machine and robot, and `pip install --user -r requirements.txt` on the robot.
  - Robot `pip` and internet access are still UNVERIFIED.
  - Exported models must be copied to the robot before the detector starts there.
  - OpenVINO telemetry left a client ID in `~/intel` during export; opting out is Anton's choice.

## 2026-11-17 | P1 | HUMAN procedures with copy-paste commands
- By: Claude Code (agent), at Anton's request
- Changed:
  - `PLAN_P1_PERCEPTION.md`: full H1-H3 procedures and robot setup (model `rsync`, checksum check, `rosdep`, `pip`, build). Results are saved in `~/p1_logs/` on the robot.
  - `perception.launch.py` and `perception_bag.launch.py` gain a `perception_path` argument. H2 uses it to compare 1, 2 and 4 inference threads and the INT8 model from copies of `perception.yaml`, without editing the tracked file.
  - New `tools/side_check.py` prints per-camera brightness for the H1 side check. It replaces an inline heredoc that would break if copied from the raw `.md`.
  - `topic_rate.py` and `side_check.py` treat `ExternalShutdownException` like Ctrl-C, so they report and exit cleanly.
- Why: Anton asked for H1-H3 procedures that can be copied into a terminal as they are.
- Tests:
  - On the dev machine: the checksum script from the plan reports OK for all four model files.
  - `side_check.py` and `topic_rate.py` work against a fake camera topic and exit cleanly on SIGINT.
  - `ros2 topic echo --once --field header` and `ros2 param get /cam_left/v4l2_camera ...` were checked against stand-in nodes.
  - `perception.launch.py perception_path:=<copy with INT8 and 4 threads>` started the detector with that model and thread count.
  - flake8 and pep257 are clean.
- Open:
  - The H2 SLAM and Nav2 health topics come from Luke (the `NAV_TOPICS` placeholder).
  - The robot's workspace path and SSH address are placeholders in the robot-setup block.

## 2026-11-17 | P1 | Bag recording procedure with copy-paste commands
- By: Claude Code (agent), at Anton's request
- Changed: `PLAN_P1_PERCEPTION.md`, recording of `walk_cells_provisional_20261117`: drivers and rate check, the variant check, `ros2 bag record`, `ros2 bag info`, `rsync` to the dev machine, and the G3 command per variant.
- Why:
  - The side-camera topics in the bag depend on whether `v4l2_camera` publishes compressed images (UNVERIFIED). The procedure checks this and branches:
    - A: the compressed topics exist; they are recorded, and a cameras file in `bags/config/` makes the replay read them;
    - B: they do not; the side cameras are recorded raw at 640 x 480 `yuv422_yuy2`, about 37 MB/s.
  - The storage plugin is the default (sqlite3), because `rosbag2_storage_mcap` on the robot is UNVERIFIED.
- Tests: on the dev machine,
  - the variant B `sed` gives a config that `core/side_cameras.py` accepts (640 x 480, `yuv422_yuy2`);
  - the variant A `sed` sets only the two side cameras to compressed;
  - the variant check prints B when no compressed topics exist.
- Open: none

## 2026-11-17 | P1 | Exported models committed to git
- By: Anton (decision, shared commit `07b97f1`); Claude Code (agent)
- Changed:
  - `src/perception/lite3_perception/models/yolo11n_coco_416_openvino/` and `yolo11n_coco_416_int8_openvino/` committed. The `.xml` and `.bin` match `tools/models.yaml`, checked before committing.
  - `SPEC_PERCEPTION.md` section 3: layout line and weights rule.
  - `tools/models.yaml` header.
  - `PLAN_P1_PERCEPTION.md`:
    - robot setup: `rsync` replaced by `git pull`, keeping the checksum check;
    - bag recording steps 9-10: G3 runs on the robot;
    - Q2 marked revised;
    - file list.
  - Messages and comments that said the models are not in git: `test_model_fixture.py`, `core/openvino_model.py`, `setup.py`.
- Why:
  - The dev machine (WSL) cannot reach the robot's network, so the planned `rsync` of models to the robot (Q2) cannot work. Git is the one path both machines share.
  - Anton committed the shared rule change: `.gitignore` allows `models/*_openvino/`, and `AGENTS.md` 8.1 allows exported perception models listed in `tools/models.yaml`. Source `.pt` weights and training outputs stay out of git.
  - Cost: about 14 MB in the history now, and about 11 MB per later FP32 export. Only deployed models are committed.
  - For the same reason the bag cannot reach the dev machine, and bags are never committed, so G3 runs on the robot. The replay uses `ROS_DOMAIN_ID` 86 and localhost only.
- Tests: see the commit; perception `colcon test` re-run after the rebase onto `07b97f1`.
- Open: Anton to tell Luke about the `AGENTS.md` change.

## 2026-11-17 | P1 | H1 passed: side cameras on the robot; yuv422_yuy2 chosen
- By: Anton (ran H1 on the robot; decisions); Claude Code (agent, analysis)
- Changed:
  - `config/side_cameras.yaml`: `output_encoding: yuv422_yuy2`; comments record the port-to-side mapping, MJPG unsupported, and `exposure_dynamic_framerate` as a boolean.
  - `SPEC_PERCEPTION.md` sections 5 and 16: verified facts and the encoding decision.
  - `PLAN_P1_PERCEPTION.md`:
    - H1 marked run;
    - H2 step 4 and recording step 2 use the new defaults;
    - recording step 3 checks that compressed images actually arrive, not only that the topics exist; the variant B text matches the new default.
  - `tools/side_check.py` and `tools/topic_rate.py`: a `RuntimeError` raised while rclpy shuts down on Ctrl-C is now ignored. It ended `side_check.py` with a traceback during H1; the results were not affected.
  - Logs committed as evidence in `docs/perception/p1_logs/`: the `~/p1_logs` files, plus terminal transcripts in `dev_terminal_logs/`.
- Why: results of H1, run by Anton on the robot on 2026-11-17.
  - Commit tested: `9065e88`, inferred. The setup's checksum check found the committed models, which exist only from `a7a776a`, and `9065e88` was the branch head; Anton to confirm with `git rev-parse`.
  - Robot setup: OpenVINO 2026.4.1 with numpy 1.21.5 (unchanged); model checksums all OK; build of 4 packages OK.
  - Both topics publish at 1280 x 720 in both modes tried. Frame IDs are `cam_left_optical_frame` and `cam_right_optical_frame`.
  - Sides: covering the left lens dropped only the left brightness (148 to 23-52), so `/dev/camera1` (port 1) is left and `/dev/camera2` (port 3) is right. This matches the config, so no swap.
  - All driver parameters were applied as set; `exposure_dynamic_framerate` is a boolean.
  - Rates and CPU for both cameras over 60 s, measured with `tools/topic_rate.py` and `tools/proc_monitor.py`:
    - `rgb8`: left 25.7 Hz, right 35.9 Hz, max gaps 0.52 and 0.30 s; driver CPU 115% of one core, PSS 108 MB.
    - `yuv422_yuy2`: left 51.9 Hz, right 33.2 Hz, max gaps 0.13 and 0.52 s; driver CPU 22%, PSS 90 MB.

    The single Python probe receiving about 150 MB/s may itself drop frames, so the gaps are not attributed to the cameras.
  - `image_transport` topics `compressed`, `compressedDepth` and `theora` exist for both cameras.
  - MJPG is not supported: "Current pixel format is not supported yet: MJPG", then a `cv_bridge` exception and exit -6. The cameras work again on the next YUYV start.
  - A missing calibration file gives an error and a warning, and the driver runs uncalibrated.
  - Decision (Anton): `yuv422_yuy2`, for about a fifth of the CPU. The detector decodes it (`core/images.py`, covered by G1 and G8).
- Tests:
  - H1 HUMAN: pass (Anton, 2026-11-17).
  - On the dev machine: the recording step 3 check prints B with no compressed images and A when both arrive; the step 4 `sed` gives a valid 640 x 480 config; both tools exit cleanly on SIGINT; flake8 and pep257 clean.
- Open:
  - Whether `image_transport` compresses `yuv422_yuy2` output (UNVERIFIED; recording step 3 tests it).
  - H2, H3 and G3.

## 2026-11-17 | P1 | Recording on both the NUC and the workstation
- By: Anton (decision); Claude Code (agent)
- Changed:
  - `PLAN_P1_PERCEPTION.md`, recording section rewritten. The same topics are recorded on the NUC, for G3, and on the workstation, as `..._ws`, the copy that is kept. Terminals N1-N3 on the NUC and W1-W2 on the workstation.
    - The workstation's recorder subscribes to the side-camera topics best-effort, through a `--qos-profile-overrides-path` file, so a slow network link cannot make the camera drivers wait.
    - Both copies are checked for drops with the new tool. N3 watches the robot's own rates during the walk.
    - G3 runs on the NUC copy, the NUC logs are copied to the workstation with `scp`, and the NUC copy is deleted once three conditions hold.
  - New `tools/bag_rates.py`: per-topic count and mean rate from a bag's metadata.
  - Spec section 3 tools list; plan file list.
- Why:
  - Anton can download files from the workstation (about 100 GB free) but not from the NUC (about 18 GB free).
  - A local NUC recording loses no frames to the network. G3 divides outputs by the input span, so gaps from network drops would count against it.
  - The workstation copy may drop frames; it is an archive, not the G3 input.
- Tests:
  - On the dev machine, `ros2 bag record` with the generated override file subscribed and recorded at the full publish rate. Topics not yet published are waited for.
  - `bag_rates.py` gives the expected table on `lite3_20261111_113754` (front camera 23.4 Hz, recorded on the workstation over the network), and exits 1 on a missing bag.
  - flake8 and pep257 clean.
- Open: the workstation's username and paths are assumed to match the robot's procedure (`~/hegotthatdawginhim`); the workstation's setup has not been checked.

## 2026-11-17 | P1 | Recording split into NUC and workstation sessions
- By: Anton (decision); Claude Code (agent)
- Changed:
  - `PLAN_P1_PERCEPTION.md`: the recording section is rewritten as four sessions, and the H3 laptop now connects to the NUC's hotspot.
    1. NUC: side cameras started detached; checks; the NUC's addresses noted.
    2. Workstation: record over the network, check drops and gaps, copy the bag to the NUC with `scp`.
    3. NUC: stop the side cameras, run G3, delete the NUC copy.
    4. Workstation: copy the NUC logs over with `scp`.
  - `tools/bag_rates.py --stamps`: rate and longest gap from the header stamps of the named topics.
- Why:
  - Anton's computer reaches the NUC only through the NUC's hotspot, and the workstation only through RI_network, so the two machines cannot be driven at the same time. The bag is recorded only on the workstation, which keeps it, and copied to the NUC for G3. This replaces the plan from the previous entry, which recorded on both at once.
  - Programs on the NUC must survive the SSH disconnect between sessions. The side cameras are started with `nohup ... &` and stopped with SIGTERM.
  - G3 now runs on a bag recorded over the network. Gaps in the input count against G3 (outputs divided by input span), so the bag is checked for gaps before it is copied.
- Tests: on the dev machine,
  - a `nohup ros2 launch` in the background ignores SIGINT but stops on SIGTERM, and takes its child nodes with it;
  - `bag_rates.py --stamps` on `lite3_20261111_113754` reads 2364 front images in about 6 s.

  That bag, recorded on the workstation over the network, has front-camera gaps up to 2.37 s, with the IMU and lidar gapping at the same moment. Network stalls of this size cost about 2% of a 100 s bag.
- Open:
  - The NUC address the workstation can reach is found in session 2 (UNVERIFIED).
  - Whether the robot's usual drivers survive the disconnect depends on how Anton starts them.

## 2026-11-17 | P1 | G3 passed on the NUC; test logs reorganised
- By: Anton (recording, replay, decision on the log layout); Claude Code (agent)
- Changed:
  - Logs: `docs/perception/p1_logs/` is replaced by `docs/perception/logs/`. Rules and a run index are in `logs/README.md`.
    - One folder per test run (`<YYYY-MM-DD>_P<n>_<test>`), one subfolder per machine.
    - File names are kept as written, and each file is stored once.
    - Each run has a `README.md`.
    - Bags, `.pid` files and `.DS_Store` are not committed.
  - The H1 files were moved with `git mv` into `logs/2026-11-17_P1_H1/`. The new G3 files went into `logs/2026-11-17_P1_G3/`. The duplicate copies from the NUC were byte-identical (checked with `cmp`) and dropped.
  - `PLAN_P1_PERCEPTION.md`: H2 and H3 write to one `LOG=~/perception_logs/<date>_P1_<test>` folder per machine; H1 points to its new log folder.
- Why:
  - The logs arrived in two folders, the workstation's and a copy of the NUC's, with duplicates and no record of which machine wrote what.
  - Per-run folders sort by date and keep where each file came from. Writing straight into one folder per machine and run makes copying into the repo a single step.
- Tests:
  - G3 AUTO (`test_bag_rates.py`, bag replay): **pass**. Run by Anton on the NUC on 2026-11-17 at `c70a9df`, without SLAM or Nav2:

    | Camera | Input | Output | Target | Achieved |
    |---|---|---|---|---|
    | front | 4122 frames, 26.0 Hz | 9.59 Hz | 10 Hz | 96% |
    | left | 8063 frames, 50.9 Hz | 2.95 Hz | 3 Hz | 98% |
    | right | 7302 frames, 46.1 Hz | 2.95 Hz | 3 Hz | 98% |

  - The bag is `walk_cells_provisional_20261117`: variant A, 158.5 s, recorded on the workstation over RI_network and kept there; the NUC copy was deleted after the replay. The longest header-stamp gaps were 0.30, 0.25 and 0.24 s, so the recording was clean.
- Open:
  - During the recording the side cameras ran with `rgb8` output, not `yuv422_yuy2`. Their log shows the driver's "yuv422_yuy2 => rgb8" conversion warning, which H1 showed only in `rgb8` mode. The installed config follows the source through `--symlink-install`, so the NUC's checkout most likely did not yet have `836a277` when the cameras started. Anton to check `git log -1` and `grep output_encoding` in the NUC's checkout.
  - G3 is unaffected: the bag holds JPEG images and the replay decoded those.
  - The compressed-image check passed for `rgb8` only, so whether `image_transport` compresses `yuv422_yuy2` output stays UNVERIFIED. The 2026-11-17 "H1 passed" entry's open item still applies.
  - `/imu/data` is at 105.4 Hz in this bag, against about 26 Hz in `lite3_20261111_113754` (spec section 5, `docs/SPEC.md` section 3). To check before P2.
  - `/tf` is empty again.
  - NUC addresses: `192.168.1.79` (hotspot) and `192.168.10.79` (likely RI_network).
  - The H1 commit stays inferred (`9065e88`).

## 2026-11-17 | P1 | /tf needs lite3_auto mode and Nav2
- By: Anton (fact); Claude Code (agent)
- Changed:
  - `SPEC_PERCEPTION.md` section 15: the `walk_cells` bag must be recorded in `lite3_auto` with a Nav2-based package running, and must contain `/tf` messages.
  - Section 16: the fact, with the parts still to check.
  - `logs/2026-11-17_P1_G3/README.md`: the empty `/tf` explained.
- Why:
  - Anton: the robot has `lite3_manual` and `lite3_auto` modes. `/tf`, and control topics such as `cmd_vel`, appear only in `lite3_auto` with a Nav2-based package running.
  - This explains the empty `/tf` in `lite3_20261111_113754` and in `walk_cells_provisional_20261117`.
  - P2 places detections in `arena` through TF at the image stamp, so bags recorded without `/tf` cannot test it. The `walk_cells` requirement is made explicit so the P2 bag is not recorded in the wrong mode.
  - Starting `lite3_auto` and Nav2 can command motion, so it stays with the owner (`AGENTS.md` 5).
- Tests: none
- Open:
  - Which node publishes `/tf`, its frames and rate (UNVERIFIED; check with `ros2 run tf2_tools view_frames` in `lite3_auto` with Nav2).
  - Whether `/leg_odom` moves without it.
  - The shared `docs/SPEC.md` section 3 still attributes the empty `/tf` only to hand-carrying. A wording change is proposed to Anton (shared file, mission_nav's area).

## 2026-11-17 | P1 | Segments of walk_cells_provisional_20261117; left camera upside down
- By: Anton (bag, report of the fall); Claude Code (agent, analysis)
- Changed:
  - `logs/2026-11-17_P1_G3/README.md`: bag segments table and the left-camera note.
  - New `logs/2026-11-17_P1_G3/bag_segments.yaml`.
  - `SPEC_PERCEPTION.md` section 15: the bag is added to the bags table.
- Why: Anton reported that the robot flipped over on unsteady terrain and was set down in a different cell. Bags are not in git, so the segment boundaries are recorded next to the run that used the bag.
  - Found from `/imu/data`: tilt is computed from the gravity direction, smoothed over 0.2 s, together with the rotation rate.
    - falls: tilt passes 60 deg at 41.2 s;
    - flipped: about 125 deg from 41.8 s to 56.0 s;
    - upright again (tilt < 20 deg): 57.7 s;
    - carried: until 86.6 s, when it is set down still in another cell (stairs to the right);
    - moving again from 104.5 s.
  - Checked against front, left and right frames at 12 moments.
  - Pose and cell work (P2 onwards) must not run across 37.0-86.6 s.
  - Found on the way:
    - `/imu/data` is stamped on the robot's own clock, not wall time; the offset to bag time is 1794921363.056 s. The cameras are stamped about 0.02-0.07 s before bag time.
    - **The left camera's image is upside down.** Not fixed: options for Anton below.
- Tests: none (analysis of the bag on the dev machine).
- Open:
  - Left camera orientation: mount it the right way up, or add a per-camera rotation to the detector's input (and later `camera_info`). Decision for Anton.
  - IMU clock: P2 matches frames to IMU and TF by stamp, so the clock domains must be understood first. `/imu/data` at 105 Hz against about 26 Hz in the first bag is also still open.

## 2026-11-17 | P1 | Left camera: remount, no detector rotation
- By: Anton (decision); Claude Code (agent)
- Changed:
  - `SPEC_PERCEPTION.md` section 5: the mounts note.
  - `logs/2026-11-17_P1_G3/README.md`: the decision.
  - `PLAN_P1_PERCEPTION.md` H3: a setup check that the left image is upright.
- Why: Anton confirmed that the upside-down left image comes from the provisional mount, which is fixed before any further bag is recorded. The detector keeps assuming upright images; no per-camera rotation parameter is added. When `walk_cells_provisional_20261117` is used, its left images are rotated 180 deg by hand.
- Tests: none
- Open: none

## 2026-11-17 | P1 | Detector run offline on the G3 bag; view_frames in H2
- By: Anton (requests); Claude Code (agent)
- Changed:
  - New `tools/detect_bag.py`: the detector's `core/` pipeline run offline on a bag's camera images. It samples by header stamp, can rotate chosen topics by 180 deg, labels frames with bag segments, and writes a CSV, a summary and annotated frames.
  - New log run `logs/2026-11-17_P1_bag_detection/`, an analysis rather than a gate test. `logs/README.md` rules now allow such runs and a `dev/` subfolder.
  - `PLAN_P1_PERCEPTION.md` H2 step 7: `view_frames` (written to `$LOG/tf_frames.pdf`), `/tf` and `/tf_static` rates, and the `/tf` publishers. The output naming was checked locally.
  - Spec section 3 and the plan's file list name the new tool.
- Why:
  - Anton asked what else `walk_cells_provisional_20261117` can show for P1. G3 is the only gate test that needs a bag. H2 needs SLAM and Nav2 running live; H3 is a judgement of live debug images.
  - Running the detector over the recorded images previews H3 on real side-camera footage, shows the stock model's misses, and finds candidate frames for P8.
- Tests:
  - `detect_bag.py` at 1 frame/s per camera, left rotated: 474 frames in 29 s on the dev machine, at thresholds 0.35 and 0.10. Findings (by eye from contact sheets; see the run README):
    - front: far-wall print found at low scores (0.38-0.71), edge prints mostly missed;
    - left: close print boxed correctly, but scores swing between frames (0.2-0.3 or 0.65-0.74); found in 16 of 54 frames at 0.35 and 40 of 54 at 0.10;
    - right: the two large prints beside the QR codes are missed even at 0.10;
    - false survivors: real people outside the arena (up to 0.9), and the legs and feet of people next to the robot.
  - flake8 and pep257 clean.
- Open:
  - These results support P8. Threshold tuning would not recover the right camera's misses.
  - P2 to test whether the height check rejects legs and feet next to the robot, whose boxes are cut off at the top of the image.
  - Score threshold and persistence settings to revisit in P6 and P9.

## 2026-11-18 | P1 | H2 against lite3_launcher as a proxy stack
- By: Anton (decisions); Claude Code (agent)
- Changed:
  - `PLAN_P1_PERCEPTION.md`: H2 procedure rewritten. Part A starts `lite3_launcher` and checks drivers, the Livox mount transform, the launch log, nodes, lifecycle states, health topics, `map -> base_link`, and that no velocity commands are published. Part B gives baselines standing and walking, the four variants standing, `t2` walking, the TF tree and a summary. Also updated: the H2 row in the gate table, facts to verify, risks.
  - `SPEC_PERCEPTION.md` section 16: the `/tf` note, with what `lite3_launcher` publishes.
- Why:
  - Mission_nav's stack is not ready. Anton chose the course package `lite3_launcher` (`ros2 launch lite3_launcher lite3.launch.py slam:=True`) as the SLAM and Nav2 load for H2. The agent read Anton's copy of the package (`~/ref/lite3_launcher`, outside the repository).
  - The package runs Fast-LIO, `odom_relay` (`odom -> base_link`), `pointcloud_to_laserscan` (`/scan`), slam_toolbox `online_async` (`map -> odom`, `base_frame: base_link`), Nav2 composed in `nav2_container` (MPPI controller) and `twist_mux`. It does not start the sensor drivers.
  - Its load differs from mission_nav's planned stack: slam_toolbox runs without scan matching, Fast-LIO is extra, and no Nav2 goal is sent, so the controller is idle. H2 is to be re-run on mission_nav's stack.
  - Robot motion (Anton): the robot stays in `lite3_manual`, which ignores `/cmd_vel`; it is walked only with the handheld remote. A Nav2 goal to load the controller was rejected: with the robot not moving, the goal aborts within seconds, and the recovery behaviours publish velocity commands. That is only safe if manual mode really ignores them, which is unverified.
  - Stationary runs for all variants, plus one walking run with `t2` (Anton). A walking baseline was added so that the walking run has a comparison.
  - Pass criterion made explicit and stricter: judged on the shipped default `t2`, in both the standing and the walking run. The other variants are for comparison only.
  - Health topics replace the `NAV_TOPICS` placeholder: `/fastlio/odometry`, `/odom`, `/scan`, both costmaps, `/map`. They are measured best-effort, so that best-effort publishers (`/scan`) are also received.
- Tests: none (procedure only).
- Open:
  - UNVERIFIED, all checked in H2 Part A: driver topics and `base_link -> livox_frame`; `/tf` in `lite3_manual`; `/cmd_vel` silent; `/map` rate while standing; Fast-LIO's node name.
  - If H2 confirms `/tf` in `lite3_manual`, update the `walk_cells` bag requirement in section 15 (currently `lite3_auto`).

## 2026-11-18 | P1 | Rebased onto main; AUTO tests re-run
- By: Claude Code (agent), at Anton's request
- Changed:
  - `perception/p1-detector` rebased onto `origin/main` `2816817` (27 mission_nav commits; no shared paths, so an incremental build) and force-pushed with lease.
  - `PLAN_P1_PERCEPTION.md` H2 step A0: update the NUC with `git reset --hard origin/perception/p1-detector`, since `--ff-only` fails after the force-push.
- Why: gate tests run on the branch rebased onto the latest `main` (`AGENTS.md` 4.3), before H2.
- Tests, at `39ea4d0` (docs-only commits follow), `ROS_DOMAIN_ID` 73, `ROS_LOCALHOST_ONLY=1`:
  - G4: `colcon build --packages-up-to lite3_perception`, exit 0, no warnings. `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 162 tests, 0 errors, 0 failures, 1 skipped (lint, and `test_launch.py` with six nodes alive).
  - G1, G2 (`test_model_fixture.py`), G5, G6, G8: pass, within the run above.
  - G7: `tools/check_parity.py` on the three fixtures in the export venv: PASS, IoU 1.000, scores identical.
  - G3: skipped here, because the bag is not on the dev machine. It passed on the NUC at `c70a9df` (2026-11-17), and the rebase brought no perception or shared changes, so it is not re-run.
- Open: none

## 2026-11-19 | P1 | H2 passed against lite3_launcher
- By: Anton (ran H2 on 2026-11-18 and 19); Claude Code (agent: analysis, logs, docs)
- Changed:
  - New log runs `logs/2026-11-18_P1_H2/` (Part A; Part B void) and `logs/2026-11-19_P1_H2/` (Part B, the result), each with a README. The files were moved into `nuc/` and `terminals/` without edits. `logs/README.md` table updated.
  - `PLAN_P1_PERCEPTION.md` H2:
    - marked as run;
    - a camera check after B4;
    - B6 writes `launch_walk_t2.log`;
    - a `jobs` check before each measurement block;
    - the facts list updated.
  - `SPEC_PERCEPTION.md`:
    - section 7: the H2 figures;
    - section 5: the live front-camera rate;
    - section 15: the `walk_cells` bag needs a navigation package, not `lite3_auto`;
    - section 16: `/tf` and Fast-LIO facts verified.
- Why: H2 result and the facts it verified.
- Tests:
  - H2 HUMAN, run by Anton on the NUC at `23d8e53` (recorded on 2026-11-18, inferred for 2026-11-19): **pass**. With `t2` (FP32, 2 threads):
    - front 9.82 Hz sitting and 9.99 Hz walking (>= 8);
    - left and right 3.00 Hz in both (>= 2);
    - perception PSS 530 and 531 MB (< 1.5 GB target);
    - perception CPU 301% sitting and 266% walking, of one core.
  - Other variants, sitting, all at the configured rates:
    - `t1`: 54 ms inference, 289% CPU;
    - `t4`: 37 ms, 338%;
    - `int8_t2`: 17 ms, 237%.
  - Navigation stack health against its baselines:
    - `/odom`, `/scan` and `/fastlio/odometry` stayed at 10.00 Hz with max gaps of about 105 ms (`walk_t2`: one 202 ms `/scan` gap);
    - costmaps and `/map` unchanged.
  - Stack CPU rose from 61-65% (baselines) to 103-112% with perception running, across every stack process, near-idle ones included.
  - Part A (2026-11-18), all checks passed: drivers; Livox mount; launch log; 19 nodes; 8 lifecycle nodes active; health topics; `map -> base_link`; no velocity commands.
- Deviations, recorded in the run READMEs:
  - The robot was **sitting**, not standing, in every "standing" run, to save battery (Anton).
  - 2026-11-18 Part B is void: `/dev/camera2` failed with `Permission denied (13)`, so the right camera never published. A reboot fixed it, and Part B was repeated on 2026-11-19.
  - On 2026-11-19, `base_still` ran on an earlier boot than the other runs. An earlier stack block was still running during it: 0.7% CPU in its total, corrected in the README.
  - The standing `t2` launch log was overwritten. Its detector lines are in the T3 transcript.
- Verified facts:
  - `/tf` is published by the navigation package, not the robot mode: `map -> odom` from slam_toolbox, `odom -> base_link` from `odom_relay`, about 60 Hz, in `lite3_manual`. Other publishers: `laser_mapping` (Fast-LIO's node name) and `lite3_domain_bridge_9`.
  - Live on the NUC: `/livox/imu` 190 Hz (the 2026-11-11 bag: about 26 Hz); front camera compressed 30 Hz (bag: 23.5 Hz); `/map` 0.5 Hz; costmaps 1.67 Hz and 0.55-0.67 Hz (configured 2 and 1 Hz).
  - `base_link -> livox_frame` = [0.187, 0, 0.125] m, pitch 15.0 deg, live.
- Open:
  - H2 is to be re-run on mission_nav's stack once it runs: `lite3_launcher` has lighter SLAM, adds Fast-LIO, and its controller was idle.
  - Number of vCPUs on the NUC not recorded, so the CPU headroom is unknown.
  - The stack's CPU rise under perception load is unexplained (core contention on the Proxmox VM is likely, UNVERIFIED).
  - Fast-LIO's RSS grows by about 7 MB/min, with the robot sitting too: about 300 MB over 45 min. For mission_nav, if they keep Fast-LIO.
  - Perception's stubs take 100-130% CPU: `qr_reader` deserialises all camera images, `reporter` the IMU, `lidar_fusion` the cloud. To budget in P2 and P3.
  - INT8 accuracy against FP32 not checked; it would halve the detector's CPU.
  - Where the sensor drivers run: they do not appear in the NUC's process list (UNVERIFIED).
  - OpenVINO GIL release: still UNVERIFIED.
  - Proposed shared change, for the owners: `docs/SPEC.md` section 3 lists `/livox/imu` at about 26 Hz (bag); live it is 190 Hz.
  - P1 gate: G1-G8 and H1 passed, H2 passed; H3 outstanding.

## 2026-11-19 | P1 | NUC CPUs; H2 restart cause; shared IMU-rate change agreed
- By: Anton (information, Luke's agreement); Claude Code (agent)
- Changed:
  - `logs/2026-11-19_P1_H2/README.md`: the CPU figures and the restart cause.
  - `docs/SPEC.md` section 3: the `/livox/imu` rate. Edited in the working tree for Anton to commit as a shared change.
- Why:
  - CPUs, from an earlier `lscpu` on the NUC supplied by Anton: an i5-13420H (4 hyperthreaded P-cores and 4 E-cores, 12 logical CPUs), with 10 online (2-11). H2's 410% of one core is about 40% of that, less in real headroom, because siblings and E-cores are slower. No hypervisor line and a Proxmox kernel suggest an LXC container (UNVERIFIED).
  - Restart between B2 and B3 on 2026-11-19: likely low battery and a current surge when the robot stood up (Anton, unconfirmed).
  - Luke agreed to the proposed shared change: `/livox/imu` runs at about 190 Hz live; the 26 Hz came from the 2026-11-11 bag.
- Tests: none
- Open:
  - Confirm `nproc` and the container type on the NUC during the next robot session.
  - Battery and power draw during stand-up, as a risk to runs. Note for Luke.

## 2026-11-19 | P1 | H3 passed; bags record camera images
- By: Anton (ran H3, annotations, verdict, recording rule); Claude Code (agent: collages, analysis, docs)
- Changed:
  - New log run `logs/2026-11-19_P1_H3/`:
    - `nuc/` and `laptop/` as Anton supplied them;
    - `dev/` with three 2-second collages and Anton's `collage_annotations.csv`. The agent converted the CSV to UTF-8 with LF, renamed `qr` to `qr_code`, added the `use`, `distance_m`, `result` and `note` columns, and filled in box counts from the bag. Anton set the distances and results and added the `false_positive` rows.
  - `logs/README.md` table.
  - `SPEC_PERCEPTION.md` section 15, Bags: every bag records the camera images and `camera_info`.
  - `PLAN_P1_PERCEPTION.md` H3: marked as run, and the camera topics added to the record command.
- Why:
  - The H3 bag held only debug images, which are downscaled and have boxes drawn on them, so its obstacle frames cannot serve as training or test data. Anton decided that every bag from now on records the image topics.
  - Off-course frames of real people were not logged as data (Anton): this bag has no lidar or TF for P2 and no clean images for P8.
- Tests:
  - H3 HUMAN, run by Anton on 2026-11-19 on the NUC, at `23d8e53` (inferred): **pass**. Anton judged all three cameras usable.
  - Detector during the run: front 9.7-10.0 Hz, sides 2.8-3.0 Hz, 28-34 ms.
  - Prints at 0.5-1 m:
    - front: standing man hit (62 of 63 frames, 0.61-0.90);
    - left: woman hit (0.92), standing man hit (0.81-0.88), crouching man with QR partial (17 of 22 frames);
    - right: woman hit (0.87-0.89), standing man hit (0.79-0.88), crouching man with QR partial (26 of 34 frames, 0.36-0.82);
    - right 28.3-30.7 s: woman at a steep angle missed in all 8 frames, and the crouching man at the image edge boxed in 2 of 8.
  - Real people are boxed as survivors on all cameras. No boxes on props were seen.
- Open:
  - **Deviation from the H3 setup, for Anton's approval:** the procedure placed prints at about 0.5, 1, 2 and 3 m. The prints in this run were at 0.5-1 m only, so detection at 2-3 m was not judged.
  - Whether `image_transport` compresses the side cameras' `yuv422_yuy2` output is UNVERIFIED. Check it before the next recording.
  - Oblique and crouching prints, and edge-of-frame misses: for P8 (fine-tuning) and the P9 thresholds.

## 2026-11-19 | P1 | GATE P1 PASSED
- By: Anton (HUMAN tests, approvals); Claude Code (agent, AUTO tests)
- Changed: none (gate record)
- Why: every P1 gate test has passed on `perception/p1-detector`, rebased onto `origin/main` `2816817`. `main` has not moved since. The last code change is in `23d8e53`; later commits are docs and the shared `docs/SPEC.md` IMU-rate line (`7aa4716`).
- Tests:
  - G1 AUTO, `test_detection.py` and `test_images.py`: pass. Agent, 2026-11-18, at `39ea4d0`.
  - G2 AUTO, the export model loads and runs on a fixture (`test_model_fixture.py`): pass. Agent, 2026-11-18, at `39ea4d0`.
  - G3 AUTO, bag replay (`test_bag_rates.py`) on `walk_cells_provisional_20261117`: pass, front 96%, left 98%, right 98% of target. Run by Anton on the NUC on 2026-11-17, at `c70a9df`. Not re-run after the rebase, which brought only mission_nav commits.
  - G4 AUTO, build and `colcon test --packages-select lite3_perception lite3_perception_interfaces`: pass. Build exit 0 with no warnings; 162 tests, 0 failures, 1 skipped (G3, needs the bag); six nodes alive. Agent, 2026-11-18, at `39ea4d0`.
  - G5 AUTO, `test_side_cameras_launch.py`: pass. Agent, 2026-11-18, at `39ea4d0`.
  - G6 AUTO, `RateGate` and `rate_stats` tests: pass. Agent, 2026-11-18, at `39ea4d0`.
  - G7 AUTO, parity against Ultralytics (`tools/check_parity.py`, export venv): pass, IoU 1.000, identical scores. Agent, 2026-11-18, at `39ea4d0`.
  - G8 AUTO, `test_detector_node.py`: pass. Agent, 2026-11-18, at `39ea4d0`.
  - H1 HUMAN, side cameras on the robot: pass. Run by Anton on 2026-11-17, at `9065e88` (inferred). `logs/2026-11-17_P1_H1/`.
  - H2 HUMAN, detector load with SLAM and Nav2, `t2` standing and walking: pass. Front 9.82 and 9.99 Hz, sides 3.00 Hz, perception PSS 530 and 531 MB. Run by Anton on 2026-11-18 (Part A) and 2026-11-19 (Part B), at `23d8e53`. `logs/2026-11-18_P1_H2/`, `logs/2026-11-19_P1_H2/`.
  - H3 HUMAN, debug images with printed survivors: pass; Anton judged all three cameras usable. Run by Anton on 2026-11-19, at `23d8e53` (inferred). `logs/2026-11-19_P1_H3/`.
- Owner approvals and deviations (Anton):
  - G3 on the provisional walking bag instead of `walk_cells` (Q4, 2026-11-17).
  - H2 against the course package `lite3_launcher` instead of mission_nav's stack (2026-11-18), with H2 to be re-run on mission_nav's stack. The robot was sitting, not standing, in the "standing" runs (2026-11-19). The agent made H2's pass criterion stricter: `t2` must pass both standing and walking.
  - H3 accepted with prints at 0.5-1 m only, against the procedure's 0.5-3 m (2026-11-19). Detection at 2-3 m moves to P8 and P9.
- Open:
  - Merge to `main` when Anton says so.
  - Carried forward:
    - H2 re-run on mission_nav's stack;
    - detection at 2-3 m, and oblique, crouching and edge-of-frame prints (P8, P9);
    - perception stub CPU (P2, P3);
    - INT8 accuracy;
    - `yuv422_yuy2` compression check before the next recording;
    - OpenVINO GIL release (UNVERIFIED);
    - NUC `nproc` and container type.

## 2026-11-19 | P1 | Merge perception/p1-detector
- By: Anton (merge instruction); Claude Code (agent)
- Changed: none beyond the branch; merge record
- Why: P1 gate passed (`GATE P1 PASSED`). `perception/p1-detector` was fast-forwarded into `main`, from `2816817` to `4e96b5b`. The merge includes the shared commit `7aa4716` (`docs/SPEC.md`, live `/livox/imu` rate, agreed by Anton and Luke). The branch was then deleted locally and on `origin`.
- Tests: not re-run. `main` had not moved since the branch was rebased onto `2816817`, where the AUTO tests passed at `39ea4d0`, and every later commit changes only docs.
- Open: next phase P2, after a P2 plan is approved. P1 follow-ups are listed in the gate entry.

## 2026-11-20 | P2 | Contract sample messages for mission_nav
- By: Anton (request); Claude Code (agent)
- Changed:
  - New `samples/contract/`: 34 message files for `/perception/hints`, `/perception/attention`, `/reports` and `/perception/alerts`, plus `scenario.yaml` (topics, contract QoS, a timeline of one mock run) and `README.md` (mock layout, fields to set at send time).
  - New `test/test_contract_samples.py`.
- Why:
  - Luke needs perception's outputs to practise mission_nav runs without the perception stack. How they are triggered is his choice, so the samples are plain `ros2 topic pub` YAML, indexed by a timeline his tooling can read.
  - The samples use one mock layout, so cells, curtain sides, the QR text and M05's `from_qr` target agree with each other. They show the agreed conventions: stable `hint_id` (curtain seen from both sides, stairs refined), curtain near/far, stairs floor point, APPROACH above SECOND_VIEW, cancels.
  - `header.stamp` uses the `now` placeholder. `expires` is left 0, with `expires_in_s: 45` in the timeline, because `ros2 topic pub` cannot set a time relative to now.
  - `/reports/markers` is left out: RViz only, built from the reports. Alert texts are illustrative; the contract does not fix them.
  - Out of phase: done on its own branch from `main` at Anton's request; not part of the P2 gate.
- Tests:
  - `pytest test/test_contract_samples.py test/test_flake8.py test/test_pep257.py`: 72 passed. The tests load every file into its message type and check the section 7 rules, the competition.yaml tasks and vocabularies, and that every file is listed in the timeline.
  - Live on an isolated domain: `ros2 topic pub` of a curtain hint and an APPROACH request, received by `ros2 topic echo` with `now` stamps expanded.
- Open: Luke to say whether he wants more cases (stale curtain hints, expired requests, another layout).

## 2026-11-20 | P2 | Merge perception/contract-samples
- By: Anton (merge instruction); Claude Code (agent)
- Changed: none beyond the branch; merge record
- Why: Anton asked for the contract samples on `main` so Luke can use them. `perception/contract-samples` was fast-forwarded into `main` from `8f58297`; the samples commit is `0f0c892`. Not phase work, so no gate. The branch was then deleted locally; it was never pushed.
- Tests: not re-run. `main` had not moved since the branch was cut from `8f58297`, where the tests passed (72 passed, `test_contract_samples.py` and the lint tests).
- Open: rebasing `perception/p2-fusion` onto `main` will conflict at the end of this file; keep both sets of entries.
## 2026-11-19 | P2 | Plan approved
- By: Anton (approval, decisions); Luke (agreement on Q2); Claude Code (agent)
- Changed: `plans/PLAN_P2_PERCEPTION.md` (new). Proposed shared edit to `docs/SPEC.md` section 6 (frames table and 6.3), for Anton to commit.
- Why:
  - **Q1:** a test-only `map -> arena` stand-in (`tools/arena_frame.py`) is used until mission_nav's node exists. It takes yaw from the start pose and puts the floor at the measured standing `base_link` height.
  - **Q2:** the side-camera frames are published by a perception node, `static_frames`, from `config/calibration/extrinsics.yaml`, not from a shared URDF. `lite3_bringup` has no URDF yet, and the robot's own `/tf_static` already provides the Livox and Orbbec frames. The downsides are small: values outside a URDF, and a risk of duplicate publishers, avoided by the rule that no other source publishes those frames. Agreed by Anton and Luke.
  - **Q3:** intrinsics from a checkerboard bag, calibrated offline with our own OpenCV tool, not ROS `camera_calibration`, which is not installed and needs a display on the NUC. The board has 7 x 9 inner corners and 20 mm squares on A4.
  - **Q4:** extrinsics from tape measurements, refined on lidar overlays; `direct_visual_lidar_calibration` is deferred.
  - **Q5:** "persistent" for G3 is per camera, in image space: the same class, IoU >= 0.3, at least 3 frames within 2 s. `LocatedDetection` gains `has_floor_position` and `floor_position`.
  - **Q6:** the practice arena is available for the robot session.
- Tests: none
- Open: Anton's shared commit of the `docs/SPEC.md` edit; the task 5 procedure before the practice-arena session.

## 2026-11-19 | P2 | Tasks 1-2: projection and geometry
- By: Claude Code (agent)
- Changed: new `core/projection.py`, `core/geometry.py`, `test/test_projection.py`, `test/test_geometry.py`.
- Why:
  - `projection.py`: camera models from `camera_info` fields (`plumb_bob`, `rational_polynomial`, `equidistant`), pixel rays, rigid transforms, the floor ray (spec 8.4) and the height at a given range (spec 9.3).
    - The equidistant (fisheye) model is inverted by Newton's method on the off-axis angle. `cv2.fisheye.undistortPoints` in OpenCV 4.5.4 uses 10 fixed iterations and was 0.21 px off in the corners of a 1280 x 720 wide-angle image.
    - `image_geometry` is not used: it would tie `core/` to ROS, and it has no fisheye model.
  - `geometry.py`: points in a shrunk box, Euclidean clustering (`scipy` KD-tree and connected components), the nearest cluster by median distance, and the survivor height check.
    - Spec 9.3 is followed literally: only a measured top height above the limit rejects. A survivor with no range keeps `valid` true; it has no position, so it gives no vote either.
    - `box_shrink` scales the box's width and height by (1 - `box_shrink`).
- Tests: `pytest test/test_projection.py test/test_geometry.py`: 24 passed. They cover pixel-ray round trips for all three models within 0.05 px, points behind the camera, the floor ray, the height at range, a print on a 0.45 m wall accepted, and a person 2 m behind the wall placed on the wall and rejected at 1.05 m. `test_flake8.py` and `test_pep257.py` pass.
- Open: none

## 2026-11-19 | P2 | Task 3: cell assignment
- By: Claude Code (agent)
- Changed: `core/cells.py`: `snap`, `margin_bias`, `point_target_cell`, `stairs_cell`, `terrain_cell` and `curtain_pair`; `test/test_cells.py`.
- Why: spec 8.1, 8.3, 8.4 and 8.5. Three choices where the spec is silent:
  - **Snap ties:** cell indices round halves up (`floor(x / pitch + 0.5)`), not to even, so a point exactly on a boundary always goes the same way.
  - **Margin bias stops at the camera:** the shift is never larger than the distance to the camera's coordinate on that axis.
  - **Curtain pairs:** the nearest boundary on each axis is `floor(x / pitch) + 0.5`. If the camera sits exactly on the boundary, the lower-index cell counts as near.
- Tests: `pytest test/test_cells.py`: 36 passed. They cover snapping, the spec's 0.51 m wall point ending 0.21 m from its centre, margin bias on both axes and both sides, near and far pairs on all four sides, and corner ambiguity from both viewing directions. Lint passes.
- Open: none

## 2026-11-19 | P2 | Task 4: cloud buffer and tracking
- By: Claude Code (agent)
- Changed: new `core/cloud.py`, `core/tracking.py`, `test/test_cloud.py`, `test/test_tracking.py`.
- Why:
  - `CloudBuffer` keeps recent scans already transformed into the fixed frame. It returns the scans stamped in [image stamp - `cloud_accumulation_s`, image stamp + lookahead]. Livox stamps mark the start of a scan, so the next scan is often the closest in time. A backwards stamp (bag loop) resets the buffer.
  - `Tracker`: one per camera. It associates detections greedily by IoU within a class (`track_iou`). A detection is persistent when its track has at least `persist_frames` hits within `persist_window_s`, per the Q5 decision. Tracks expire after `max_age_s` unseen, and a backwards stamp resets them. IDs are unique and stable within a tracker; the reporter will use them for `hint_id` (P6).
- Tests: `pytest test/test_cloud.py test/test_tracking.py`: 12 passed; lint passes.
- Open: none

## 2026-11-19 | P2 | Task 7 (part): side-camera static frames
- By: Claude Code (agent)
- Changed:
  - New `core/extrinsics.py`, `nodes/static_frames_node.py` (entry point `static_frames_node`), `config/calibration/extrinsics.yaml` and `test/test_extrinsics.py`.
  - `launch/side_cameras.launch.py` starts `static_frames`, with a new launch argument `extrinsics`.
  - `core/projection.py` gains `matrix_quaternion`.
  - `test/test_side_cameras_launch.py` gains a test for the new node.
- Why:
  - Implements the agreed `docs/SPEC.md` 6.3 (shared commit `05ab5ff` by Anton): perception publishes `base_link -> cam_<side>` and `cam_<side> -> cam_<side>_optical_frame`.
  - Mounts are given as xyz and REP 103 fixed-axis roll, pitch and yaw of a body-style mount frame: x along the lens, positive pitch down, positive yaw left. The optical rotation is fixed relative to it.
  - The shipped file has both cameras `measured: false`, and nothing is published for an unmeasured camera, with one warning each. Lidar fusion then gives no position rather than a wrong one, the same rule as for placeholder calibration files in P1.
  - An unreadable or invalid file gives one FATAL line and exit code 1, as for the detector.
- Tests:
  - `pytest test/test_extrinsics.py test/test_side_cameras_launch.py test/test_projection.py`: 54 passed; lint passes.
  - Live, on an isolated domain: with a measured left mount (yaw 90, pitch 10 deg), `tf2_echo base_link cam_left_optical_frame` gives an optical z axis of (0, 0.985, -0.174), left and 10 deg down, and an optical x axis pointing forward. With the shipped file, 0 transforms and two warnings. With a missing file, FATAL and exit 1.
- Open: real mount values from task 5.

## 2026-11-19 | P2 | Task 9: lidar_fusion node
- By: Claude Code (agent)
- Changed:
  - New `core/fusion.py`, with the per-frame pipeline: spec 9.2 for every class, the floor ray for `uneven_terrain` (8.4), the floor point for `stairs` (8.3), and the height check for survivors (9.3).
  - `nodes/lidar_fusion_node.py` replaces the P0 stub.
  - `LocatedDetection.msg` gains `has_floor_position` and `floor_position` (Q5).
  - New parameters in `perception.yaml`; spec sections 3, 4 and 6.2 updated.
  - New `test/test_fusion.py` and `test/test_lidar_fusion_node.py`; `test/test_interfaces.py` updated.
- Why:
  - Each scan is transformed into `fixed_frame` at its own stamp when its TF arrives, so scans taken while the robot moves line up. For each camera frame, the scans in [stamp - 0.3 s, stamp + 0.1 s] are moved into the optical frame at the image stamp and projected once for all of the frame's detections.
  - Detections wait up to `tf_wait_s` for TF and for a scan after their stamp, then go out without a position. So a camera with no mount (side cameras until measured), no `arena` frame, or no usable `camera_info` gives unlocated detections instead of blocking or guessing.
  - An uncalibrated `camera_info` (zero K) is logged once per camera.
  - The live overlay debug topic (`publish_overlay`) is not in this commit. The offline tool (task 7) comes first; the live topic follows if H1 needs it.
- Tests:
  - `test_fusion.py`: 5 passed. The print on the wall is located at 2 m and valid; the person behind the wall is placed on the wall and rejected at 1.05 m; terrain comes from the floor ray; stairs get both a lidar position and a floor point.
  - `launch_test test/test_lidar_fusion_node.py`: 3 passed, clean exit. Through the node: a position within 2 cm of 2.0 m; the person rejected and also published on `/perception/debug/rejected`; a camera without TF published unlocated after `tf_wait_s`; an empty frame published.
  - `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 245 tests, 0 failures, 1 skipped (P1 `test_bag_rates.py`, no bag). The build has no warnings.
- Open: the live overlay topic; G3 on a `walk_cells` bag; real camera models and mounts.

## 2026-11-19 | P2 | Task 8 and base height: arena_frame and floor_height tools
- By: Claude Code (agent)
- Changed:
  - New `tools/arena_frame.py`: the stand-in `map -> arena` publisher, for tests and bags only (Q1).
  - New `tools/floor_height.py`: the standing `base_link` height from a lidar bag (task 5.2).
  - `core/projection.py` gains `floor_frame`; `core/geometry.py` gains `fit_floor_plane`, a RANSAC fit with a tilt limit and two least-squares passes.
  - Tests added to `test_projection.py` and `test_geometry.py`.
- Why:
  - `arena_frame.py` looks up `map -> base_link` once, keeps only the yaw, and puts z = 0 at `--base-height` below `base_link`.
  - `base_link` is an abstract body origin, so a tape cannot find it. The lidar sees the floor, and `base_link -> livox_frame` is known. The tool fits horizontal planes to the points below the robot and lists the main ones. Planes tilted more than 15 deg are skipped, so walls cannot win.
  - Picking the floor needs the tape cross-check. On the two old bags, neither of which has a robot standing still, the tool finds two horizontal planes each: 0.096 and 0.033 m at the start of `walk_cells_provisional_20261117`, and 0.058 and 0.023 m in the hand-carried `lite3_20261111_113754`. Neither result is a standing height.
- Tests:
  - pytest: `floor_frame` keeps the yaw and drops the pitch and roll. The plane fit recovers 0.32 m and 2 deg tilt with noise and clutter, and is not won by a wall with more points than the floor.
  - Live, on an isolated domain: with a static `map -> base_link` at yaw 30 deg, pitch 1.7 deg and z 0.05, `arena_frame.py --base-height 0.30` publishes `map -> arena` with translation [1, 2, -0.25] and yaw 30 deg only (`tf2_echo`).
  - Lint passes.
  - A bug found while testing: `np.linalg.svd` with full matrices tried to allocate 9.8 GB for 36 000 points. Fixed with `full_matrices=False` and a 50 000-point subsample.
- Open: the standing base height from the practice-arena floor bag, with the tape cross-check.

## 2026-11-19 | P2 | Task 6: intrinsic calibration tool
- By: Claude Code (agent)
- Changed: new `core/intrinsics.py`, `tools/calibrate_intrinsics.py` and `test/test_intrinsics.py`.
- Why (Q3):
  - **Views:** the tool reads the camera's images from a bag, compressed or raw (`core/images.py`), sampled at 5 Hz. It finds the 7 x 9 board with `cv2.findChessboardCornersSB` (accuracy mode) and keeps a view only if the board moved under 1.5 px since the previous sample, so blurred frames from moving the board are left out. It then picks the sharpest view per bucket of board position, size and tilt, up to 40.
  - **Models:** it fits `plumb_bob`, `rational_polynomial` and `equidistant`. Every 5th view is held out, and the models are compared on that held-out RMS. The simplest model wins unless a richer one is at least 10% better.
  - **Output:** it prints an 8 x 6 image-coverage map and warns below 70% coverage, because the edges decide the distortion model. It writes `camera_info` YAML in the `camera_calibration_parsers` format.
  - **Fisheye start:** `cv2.fisheye.calibrate` diverged once from an identity K (127 px RMS), so it now starts from the pinhole fit of the same views.
- Tests:
  - `test_intrinsics.py` (G7): 5 passed, 33 s. Synthetic boards are rendered by casting every pixel's ray through a known camera onto the board.
    - Pinhole with distortion: fx 519.46 (true 520.0).
    - Fisheye: fx 331.74 (true 330.0).
    - Both within 1%, with held-out RMS under 0.1 px.
    - On the synthetic fisheye images all three models fit equally, because the poses stay within about 25 deg of the centre. Real data must cover the edges.
  - The tool end to end on a synthetic bag (24 poses held for 1 s each, JPEG 90): 97 frames sampled, 73 still, 16 views, 90% coverage, fx 522.05 against 520 (0.4%).
  - The written YAML loads in `camera_calibration_parsers` (`convert`): `plumb_bob` as YAML and INI, `equidistant` as YAML. Its INI writer has no fisheye support, which `v4l2_camera` does not use.
  - Lint passes.
- Open:
  - Run on `p2_calib_left_<date>` and `p2_calib_right_<date>` with the measured square size.
  - UNVERIFIED: whether `v4l2_camera` publishes `equidistant` unchanged in `camera_info`. It loads the file through `camera_info_manager`, which uses the same parser.

## 2026-11-19 | P2 | Task 7 (rest): overlay tool
- By: Claude Code (agent)
- Changed: new `tools/overlay.py`, `core/overlay.py` (draw points by depth), `core/tf_tree.py` (a static TF tree for tools reading `/tf_static` from bags) and `test/test_tf_tree.py`.
- Why:
  - **Export mode:** writes overlays of lidar points, coloured by depth, on a camera's images from a bag, every `--every` seconds or at `--times`. It uses the bag's `/tf_static` and `extrinsics.yaml`, and the bag's `camera_info` or a `--calibration` YAML.
  - **Interactive mode** (side cameras): adjusts the mount's xyz and roll, pitch, yaw with keys, and writes it to `extrinsics.yaml` with `source: overlay`. `yaml.safe_dump` drops the file's comments, so they are restored from git after writing.
  - A camera without a usable model or mount stops with a clear message.
- Tests:
  - `test_tf_tree.py`: 3 passed (lookups across branches and chains, unconnected frames, drawing); lint passes.
  - Export on `lite3_20261111_113754`, front camera: overlays at 0-90 s.
    - The Livox covers only the upper part of the front image. The near floor and low props get no points: the blind zone in spec 9.5.
    - On the cart at 50 s, with a 2.5 m colour scale, the depth edges fall at the cart's outline. This is a first sign that the robot's Orbbec mount in `/tf_static` is roughly right. It is not a result: the bag is hand-carried, and H1 on the still overlay bag decides.
  - Side camera on `walk_cells_provisional_20261117`: stops with "no usable camera_info, pass --calibration", then, with a calibration, with "no static TF to cam_left_optical_frame", because the mount is not measured. Both as intended.
  - Interactive mode not run here, since there is no display in this session. It needs a display, on WSLg or the laptop.
- Open: tune both side mounts on `p2_overlay_<date>` after the intrinsics.

## 2026-11-19 | P2 | Task 10: G3 bag-replay test
- By: Claude Code (agent)
- Changed:
  - New `test/test_bag_located.py`.
  - `perception.yaml` reporter block gains `track_iou` (0.3) and `track_max_age_s` (2.0), next to `persist_frames` and `persist_window_s`, so G3 and the reporter (P6) use the same persistence rule.
- Why:
  - The test plays `LITE3_BAG_WALK_CELLS` into `perception_bag.launch.py` and tracks `/perception/located` per camera with `core/tracking.py` (Q5). It passes when at least 80% of persistent detections have a position.
  - It fails if the bag has no `/tf` (spec 15). It takes `arena` from the bag's `/tf_static`, or starts `tools/arena_frame.py` with `LITE3_BASE_HEIGHT`. It skips if neither the bag nor its arena input is available; a skip does not pass the gate.
- Tests:
  - Without the variable: skipped. On `walk_cells_provisional_20261117`: fails, as intended, with "no /tf messages".
  - Developer check, not G3, on the first 42 s of `walk_cells_provisional_20261117`, before the fall at 41.2 s. `fixed_frame: base_link`, a static `arena -> base_link` at 0.3 m, and compressed side topics. The located detections were recorded and analysed offline.
    - Front: 249 persistent detections, 242 positioned (97%). Ranges 1.0-1.3 m; box-top heights median 0.32 m (0.26-0.53), plausible for prints on the 0.35-0.5 m walls at the assumed base height. No rejections: this part of the bag shows prints, not people.
    - Left and right: 0 positioned, as expected, because the side cameras are uncalibrated (zero K in the bag) and their mounts are unmeasured.
    - `lidar_fusion` through the whole 158 s bag: about 470 frames per 30 s, no dropped scans, no TF misses.
- Open: G3 on a real `walk_cells` bag.

## 2026-11-19 | P2 | Session 2 procedure and located report
- By: Claude Code (agent)
- Changed:
  - `PLAN_P2_PERCEPTION.md`: the "Session 2" procedure (`walk_cells` recording and H1-H3), and an updated file list.
  - New `tools/located_report.py`.
  - Spec section 3: the new core modules and tools.
- Why:
  - **One walk:** the `walk_cells` bag and the H1-H3 gate tests are recorded in one walk through the practice arena. The bag includes `/perception/located` and `/perception/debug/rejected`, with Anton's notes holding the ground truth (each print's cell or distance) and the stop times. The agent evaluates G3 and H1-H3 from the bag, and Anton judges the results. This keeps robot time short and the evidence re-checkable.
  - **Located report:** `located_report.py` lists the persistent tracks of a class, using the reporter's persistence settings. For each track it prints the time span, its cell (margin bias and snap), mean position, range, box-top height and valid share. It is used for H2 (cells against ground truth) and H3 (people rejected, prints accepted).
    - If the message stamps are not on the bag's clock, as in a replay recorded on wall time, times count from the first message.
- Tests: on the developer replay of `walk_cells_provisional_20261117` (first 42 s; `base_link` frame, not arena), the front camera's tracks all land in cell (1, 0) at 1.2 m. The side cameras have no positions, as expected. Lint passes.
- Open: run session 2 after task 5's data is processed.

## 2026-11-19 | P2 | Tentative side-camera mounts and base height from tape
- By: Anton (measurements); Claude Code (agent)
- Changed:
  - `config/calibration/extrinsics.yaml`: both cameras `measured: true`, source "tape, tentative". Left xyz [-0.038, 0.090, 0.080] m, rpy [0, 0, 90] deg; right [-0.038, -0.090, 0.080] m, rpy [0, 0, -90] deg.
  - `test/test_extrinsics.py`: the shipped-file test no longer assumes unmeasured cameras. It checks that only measured cameras are published and that each lens points to its own side.
- Why:
  - Anton's tape measurements, tentative because the mounts may change. Relative to the Livox at [0.187, 0, 0.125] m in `base_link` (robot `/tf_static`):
    - the lens tip is 22.5 cm behind the Livox centre, 9 cm off the midplane, and 2.5 cm above the body top;
    - the Livox centre is 7 cm above the body top, so the body top is at z = 0.055 m in `base_link`;
    - the lens axes are parallel to the body top, pointing straight out to the sides.
  - Base height: the body spans 30.0-40.5 cm above the floor, standing. With the body top at 0.055 m in `base_link`, `base_link` is 0.35 m above the floor, the middle of the body (35.25 cm). So 0.35 m is the standing base height for `arena_frame.py`, to be confirmed with `floor_height.py` on the floor bag.
- Tests: `test_extrinsics.py` 7 passed; lint passes. Live: `static_frames` publishes 4 transforms. `tf2_echo base_link cam_<side>_optical_frame` gives the translations above, an optical z along +y (left) and -y (right), and image-down along -z.
- Open:
  - UNVERIFIED: that the robot's `livox_frame` origin is the physical "Livox centre" measured from. The lens tip stands in for the optical centre, a few mm away.
  - Refine both mounts on the overlay bag.

## 2026-11-20 | P2 | Bag-first testing: gates of P2-P9 re-tagged and rewritten
- By: Anton (decision and approval); Claude Code (agent)
- Changed:
  - `SPEC_PERCEPTION.md` section 15: HUMAN split into ROBOT, REVIEW and NET; the bag-first rule; tune on layout A, gate on layout B; recording sessions A and B, with the segments of each `walk_cells` walk, its topics, and the `truth.yaml` format (`core/truth.py`). The `walk_cells`, `people_outside` and `stairs_terrain_curtain` bags are replaced by `walk_cells_A` and `walk_cells_B`.
  - Gate tables P2-P9 (each changed row says "re-tagged 2026-11-20" or "added"):
    - P2 H1 becomes REVIEW, and H2 and H3 become AUTO against `truth.yaml`. G3 runs on `walk_cells_B`.
    - P3 H1 becomes AUTO on the bag's QR stops, with a test for stamp-matched delayed detections added. H2 (zxing install) is ROBOT, in session A.
    - P4 H1 becomes NET with `tools/vlm_eval.py` on bag mosaics, and its replies become the P6 VLM cache. H2 (dual-homed) moves to P7.
    - P5 H1 becomes NET, to run before 26 Nov.
    - P6 H1 becomes AUTO with the `replay` VLM backend and injected mission state, plus a NET run with live backends.
    - P7 gains the compute-fallback tests.
    - P8 gains the hint test on the bag and an INT8 accuracy check. P1 H2 becomes AUTO (inference time), and P1 H3 becomes REVIEW.
  - `PLAN_P2_PERCEPTION.md`: gate table updated to match; Session 2 superseded by session B.
  - Spec 6.3, qr_reader: a stamp-matched image buffer, and a full-frame scan at 1 Hz on the side cameras when no `qr_code` detection arrives.
  - Spec 6.4: `replay` backend, for bag tests only.
- Why:
  - **Robot time is the limit** until 27 Nov. Most HUMAN tests needed only a judgement or RI_network, not the robot. With a written ground truth, most become AUTO on two comprehensive bags. The robot is then needed for sessions A and B, P7 and P9.
  - **Two layouts**, because tuning and gating on one bag would prove nothing.
  - **The full-frame QR scan:** the COCO model has no `qr_code` class, so qr_reader, which is triggered by detections, could never decode before P8. The full-frame scan unblocks P3 and stays as a safety net after P8.
  - **The bag hint test moves to P8** for the same reason: the COCO model has no curtain, stairs or terrain classes.
  - **Alternative rejected:** keeping the ROBOT tests per phase. Not feasible in the time left.
  - Anton approved weakening and re-tagging these gates in the session of 2026-11-20 (`AGENTS.md` 4.4).
- Tests: none (documentation).
- Open:
  - Session A and B procedures (copy-paste commands) to write in the plans.
  - Ask Luke which topics mission_nav needs in the session B bags.
  - What bags cannot test is carried to P7 and P9: the closed loop (APPROACH, SECOND_VIEW), CPU with both sections running, the competition layout and lighting, and mission_nav's `arena` frame instead of `tools/arena_frame.py`.

## 2026-11-20 | P2 | Compute fallback: detector on the workstation
- By: Anton (decision); Claude Code (agent)
- Changed: `SPEC_PERCEPTION.md`:
  - 6.7 (new): the `image_relay` node.
  - 6.8 (new): compute placement, with `compute:=onboard|workstation` and `detector_model:=`.
  - 6.1: boxes scaled to `camera_info` resolution.
  - 6.2: `cloud_max_age_s` is 2.0 with `compute:=workstation`.
  - 6.5: detection-loss alert.
  - 7: the fallback ladder.
  - Section 3: layout updated. 11.5: the alerts listed. 16 and 17: new rows.
  - P7 gate: AUTO and ROBOT tests for the fallback.
- Why:
  - The NUC may not have the CPU for perception and navigation together, and P1 H2 measured that the detector is about half of perception's CPU. With one launch argument, the detector runs on the workstation, on the same domain over RI_network.
  - Only the detector moves. lidar_fusion, qr_reader and the reporter would need the lidar cloud or full-resolution frames over Wi-Fi.
  - Raw side images are about 55 MB/s per camera, so image_relay on the NUC sends only the frames the detector will process, as JPEG: about 1.3 MB/s in total (estimate).
  - Latency is measured on the NUC's clock alone, so no clock sync is needed.
  - The fallback ladder is: FP32 onboard, then INT8 onboard (`detector_model:=`), then the workstation.
  - Alternatives:
    - Moving more nodes: rejected (bandwidth).
    - Automatic failover to a standby detector on the NUC: deferred to P7 results, with the detection-loss alert meanwhile.
- Tests: none (documentation).
- Open:
  - Built as a task in a P3-P6 plan.
  - `lite3_bringup` must pass `compute` and `detector_model` through when it includes `perception.launch.py`: a shared change, to propose then.
  - Tell Luke: offload latency comes out of the curtain hint's 1 s budget.
  - UNVERIFIED: the workstation's CPU for the detector, relay bandwidth and latency over Wi-Fi.

## 2026-11-20 | P3 | QR: full-frame scan is the main path
- By: Anton (decision); Claude Code (agent)
- Changed: `SPEC_PERCEPTION.md`:
  - 6.3 rewritten: the full-frame scan is the main path, and crops are the secondary path for small codes. New parameters: `scan_cameras`, `scan_rate_hz`, `crop_upscale`, `crop_queue`, `stats_log_period_s`. `full_frame_cameras` and `full_frame_hz` are removed.
  - Section 2: QR codes are decoded with zxing-cpp, not OpenCV (a stale line).
  - 6.8 (link loss), the class table in 7, and the P3 scope and gate tests updated. Section 16 has a new check.
- Why:
  - zxing-cpp finds codes in a whole frame as well as decoding them, so QR reading needs no detector class. Before, qr_reader decoded only when a `qr_code` detection arrived, so it depended on the P8 model and on the detector link (6.8).
  - Now each camera is scanned at a stamp-gated rate: left and right 3 Hz, front 1 Hz. QR codes are on the side walls of rooms. The `qr_code` class adds upscaled crops for codes too small for the whole frame, and APPROACH requests, both from P8.
  - Dropped from the old crop retry order: step 3 ("try the full frame once"), since the scan covers it.
  - Cost estimate, from the 2026-11-17 evaluation: 8.1 ms per 640 x 480 frame, so about 25 ms per side frame, about 16% of one core at the defaults (UNVERIFIED).
  - Alternatives rejected:
    - Keeping detections as the trigger: QR reading would wait for P8 and stop when the link to a workstation detector drops.
    - OpenCV `QRCodeDetector`: no QUIRC in the apt build (2026-11-17 entry).
- Tests: none (documentation).
- Open:
  - P3 gate tests added: scan rates and pause by mission state, small codes through crops, scan cost.
  - UNVERIFIED: whether zxing-cpp can report codes it found but could not decode. Check in P3; if it can, it could drive APPROACH before P8 (a later decision).
  - UNVERIFIED: scan CPU on the NUC (P7).

## 2026-11-20 | P2 | Session A and B procedures; zxing-cpp pinned and installed early
- By: Anton (request); Claude Code (agent)
- Changed:
  - `PLAN_P2_PERCEPTION.md`:
    - The "Task 5" and "Session 2" procedures are replaced by "Session A" (lab, task 5 bags) and "Session B" (the `walk_cells_A` and `walk_cells_B` walks).
    - A new step "Early: zxing-cpp" installs it on the robot, the workstation and the dev machine.
    - New tasks 12-14: `core/truth.py` and the H2/H3 tests; the zxing pin and pushing the branch; `tools/bag_throttle.py`, `tools/make_qr_sheet.py`, and processing the session A bags.
    - The bags table is updated.
  - `requirements.txt`: `zxing-cpp==3.1.1`.
  - `SPEC_PERCEPTION.md` section 15 (sessions, side images throttled to 10 Hz in the bags, P3 H2 row) and 6.3 (install).
- Why:
  - **Disk:** `walk_cells_provisional_20261117` recorded about 28 MB/s, mostly side images at 30-50 Hz. Two 10-minute walks would then need about 34 GB, and the NUC has about 18 GB free. At 10 Hz the side images still cover every use: detector 3 Hz, QR scan 3 Hz, frame selection in a 0.5 s window. Estimate: about 7 GB per walk (UNVERIFIED).
  - **Layouts and the tasks:** each layout holds all five scenes, and the example tasks in `competition.yaml` are solvable in it. The kitchen has a survivor and a QR code whose text names the second survivor's scene. So the P6 mission replay can check M01-M05.
  - **Perception during the walks:** it runs only for a check before each walk, so its CPU does not compete with the recording. The gates run perception on the raw topics anyway.
  - **zxing-cpp early:** Anton installs it on all three machines early, so P3 does not wait for a robot session. The install uses the pinned version directly, so it does not need the branch. The workstation also installs the whole `requirements.txt`, for the detector runtime of the compute fallback.
- Tests: none (documentation and a pin; nothing installed by the agent).
- Open:
  - Write `tools/bag_throttle.py` and `tools/make_qr_sheet.py` before session B.
  - Push the branch before session A.
  - `EXTRA_TOPICS` from Luke.
  - UNVERIFIED: `pip` and internet on the robot; `/map` published by `lite3_launcher`; bag size per walk.

## 2026-11-20 | P2 | Task 14 (part): bag_throttle and make_qr_sheet tools
- By: Claude Code (agent)
- Changed:
  - New `tools/bag_throttle.py`.
  - New `tools/make_qr_sheet.py` and `core/qr_sheet.py`, with `test/test_qr_sheet.py`.
  - Spec sections 3, 6.3 and 16; plan task 14.
- Why:
  - **bag_throttle:** it republishes topics under `/bag/...`, gated on header stamps with the detector's `RateGate`. Messages pass through serialized and unchanged, so the cost is small and the stamps, frame IDs and JPEG bytes are exactly as the camera sent them. It subscribes best effort, which matches either publisher, and publishes reliable, so `ros2 bag record` keeps every throttled frame.
  - **make_qr_sheet:** one code per A4 page, drawn as vector rectangles, so the size is exact at any printer resolution. The size excludes the quiet zone, and the page has a dashed cut line that keeps the 4-module quiet zone. A 5 cm scale bar checks that the printer did not rescale. Every page is decoded back with zxing-cpp before the PDF is written. It runs on the dev machine and needs matplotlib (system 3.5.1) and zxing-cpp.
  - **zxing-cpp fact:** 3.1.1 has `read_barcodes(..., return_errors=True)`. The spec's UNVERIFIED note on APPROACH before P8 now covers only whether it reports codes too small to decode.
  - **Test fix:** a module-level `pytest.importorskip` made pytest collect no tests at all in this package's run (exit code 5), so the QR sheet tests use a `skipif` marker instead.
- Tests:
  - **bag_throttle, live** on an isolated domain: a fake 30 Hz 150 KB `CompressedImage` stream came out at 10.03 Hz (`topic_rate.py`: 121 messages in 12 s, median 100 ms, max gap 133 ms), with stamps unchanged. Stats: in 598, out 200 after 20 s.
  - **make_qr_sheet**, with zxing-cpp 3.1.1 installed only into a scratch folder:
    - two pages, 10 cm and 15 cm, both decoded back;
    - MediaBox 595.28 x 841.89 pt, which is exactly A4;
    - code width measured on a 200 dpi rendering: 9.99 cm and 15.0 cm.
  - **pytest:** `test_qr_sheet.py`, 5 passed with zxing-cpp; flake8 and pep257 pass.
  - **`colcon test`** (lite3_perception and its interfaces): 262 tests, 0 failures, 7 skipped. The skips are the 5 QR sheet tests (zxing-cpp is not installed system-wide on the dev machine yet) and the 2 bag tests.
- Open:
  - Recordings with bag_throttle are replayed with `--remap /bag/cam_<side>/image_raw/compressed:=/cam_<side>/image_raw/compressed`. The bag tests need that option before session B's bags are used.
  - The QR texts for layouts A and B, from Anton's layout plan.

## 2026-11-20 | P2 | Session B: mission_nav topics proposed
- By: Anton (request); Claude Code (agent)
- Changed: `PLAN_P2_PERCEPTION.md`, session B:
  - `EXTRA_TOPICS` set to `/leg_odom2 /livox/imu /joint_states`, plus `/mission_nav/tof` if Luke's ToF node runs;
  - a rate check of those topics and a `ros2 topic list -t` capture before each walk;
  - a new subsection, "Topics for mission_nav".
- Why:
  - Luke was not available, so the list is proposed from his branch `mission_nav/p3-exploration` (2026-11-19). His stack's inputs are `/livox/points`, `/imu/data`, `/leg_odom2`, `/livox/imu` and `/tf_static`, and it rebuilds its scan, odometry, map and frames from them. `/joint_states` is added because it is cheap.
  - Front depth is left out because of its size, until he asks; a throttled `compressedDepth` option is noted.
  - The topic list gives him the App topic names his P3 plan needs.
  - The recorded `/tf` from `lite3_launcher` would duplicate his `map -> odom` and `odom -> base_link`, so he replays with `/tf` remapped away.
- Tests: none (documentation).
- Open:
  - Luke to confirm or extend the list.
  - UNVERIFIED: `compressedDepth` on the robot.

## 2026-11-20 | P2 | Standing base height from the session A floor bag
- By: Anton (bag); Claude Code (agent)
- Changed: none in code. `<H>` for session B (`tools/arena_frame.py --base-height`, `LITE3_BASE_HEIGHT`) is 0.34 m.
- Why:
  - `tools/floor_height.py bags/p2_floor_2026-11-20 --every 1`: 191 scans (19 s, about 20 000 points each), with `base_link -> livox_frame` from the bag's `/tf_static` at [0.187, 0, 0.125] and pitched 15 deg.
  - The floor plane is 0.340 m below `base_link`, tilted 0.5 deg. It holds 43% of the candidate points (0.6-3 m radius, below `base_link`), with an inlier residual std of 5.7 mm. The other planes listed are small, tilted 3-8 deg, and near `base_link` height, so they are clutter, not floor.
  - Stability: four 48-scan windows give 0.340-0.342 m, RANSAC seeds 0.341 m, and radius bands 0.340-0.347 m.
  - The tape gave 0.35 m (2026-11-19). The fit is used because it is repeatable to a few mm, and the 1 cm gap is within tape error.
  - The floor is seen only 1.4-2.5 m ahead, because the Livox is pitched down. The height at `base_link` is extrapolated from there, but a small error in the Livox pitch moves it by only about 0.19 m x the error (2 mm per degree), because the plane is anchored at the Livox.
- Tests: `floor_height.py` as above, plus a scratch check of time windows, seeds, radius bands and the z histogram (peak at -0.36 to -0.34 m).
- Open:
  - The 0.5 deg tilt is either the body standing slightly nose-up or a 0.5 deg error in the Livox pitch in `/tf_static`. The floor bag cannot tell them apart. `arena_frame.py` keeps yaw only, so this has no effect there; the overlay bag (task 7) may show it.

## 2026-11-20 | P2 | Side-camera intrinsics (task 6), provisional
- By: Anton (bags, decision); Claude Code (agent)
- Changed:
  - `config/calibration/cam_left.yaml` and `cam_right.yaml` (new), `plumb_bob`, each marked PROVISIONAL in a header comment.
  - `core/intrinsics.py`: `thin_views` (still views at least a given time apart).
  - `tools/calibrate_intrinsics.py`: `--views spread|all-still`, `--thin-s`, and `--note` (a comment at the top of the YAML).
  - `test_intrinsics.py`: a test for `thin_views`.
- Why:
  - **Too few views:** with the default selection, the session A bags gave only 7 (left) and 9 (right) views, and 15 are needed. The board was found in most frames (693 of 867 left, 642 of 777 right, at 10 Hz). But it covered only a horizontal band through the middle of the image and a vertical strip through its centre. The image corners got almost no corners; the left camera got almost nothing below the middle. Bucketing by pose therefore keeps few views.
  - **Anton's decision:** calibrate now from all still views, mark the result provisional, and re-record the corners at the next robot session, before session B if possible. Waiting for a new recording was rejected, because it would hold up the mount tuning.
  - **Command:** `calibrate_intrinsics.py bags/p2_calib_<side>_2026-11-20 --camera <side> --board 7x9 --square 0.020 --sample-hz 10 --views all-still --thin-s 0.5`, which gave 66 views (left) and 67 (right).
  - **Results:**

    | Camera | Model | fx, fy | cx, cy | Test RMS | Horizontal field of view |
    |---|---|---|---|---|---|
    | left | `plumb_bob` | 604.8, 605.4 | 644.2, 394.5 | 0.258 px | 93 deg |
    | right | `plumb_bob` | 599.9, 599.5 | 665.3, 385.4 | 0.222 px | 94 deg |

  - **Model choice:** `plumb_bob`, by the tool's rule. `rational_polynomial` and `equidistant` gave the same test RMS, to within 1%. k1 is about 0.04, so the lenses distort only mildly.
  - **Uncertainty:**
    - Bootstrap over the views (8 resamples): focal length std 6-9 px (1-1.5%), principal point std 4-10 px. That is about 0.5-1 deg of ray direction, or 2-3 cm at 2 m.
    - The mount tuning on the overlay bag (task 7) absorbs most of a constant principal-point error.
    - Ray angles from `plumb_bob` and `rational_polynomial` agree to within 0.3 deg in the centre and at the edge midpoints. In the left camera's top-left corner they differ by 2.7 deg, and the fisheye model by about 20 deg: the corners are extrapolated.
  - **Fact:** the cameras' own `/cam_<side>/camera_info` is all zeros (K = 0, no distortion), so these files are the only calibration.
  - The square size does not change the intrinsics, so 0.020 m was used without the printed size being measured.
- Tests: `colcon test --packages-select lite3_perception`: 259 tests, 0 failures, 2 skipped (the bag tests). The interfaces add 4 more, all passing.
- Open:
  - Re-record `p2_calib_<side>` with the board held still in all four corners and along every edge, then rerun with the default `--views spread` and remove the PROVISIONAL note.
  - Detections near the image corners get the least accurate rays until then.

## 2026-11-20 | P2 | Side-camera field of view measured: 93-94 deg, not 110
- By: Anton (request); Claude Code (agent)
- Changed:
  - `SPEC_PERCEPTION.md` section 5, side-camera rows: 93 deg (left) and 94 deg (right) at 1280 x 720.
  - `config/cameras.yaml`: `hfov_deg` 93.0 and 94.0, from 110.0.
- Why:
  - **Measured:** the horizontal field of view in the provisional intrinsics is 93.0 deg (left) and 93.4 deg (right). It is the angle between the rays of the left and right edge pixels after undistortion.
  - **Reliable:** the board reached x = 28-1178 px horizontally, so the edges are measured, not extrapolated. The models agree to 0.3 deg there, and the focal-length bootstrap std of 1-1.5% gives about +-1 deg. 110 deg would need fx of about 450 px instead of 600, which the 0.22-0.26 px reprojection error rules out.
  - **Likely cause** (UNVERIFIED): the OG05B10 is 2592 x 1944. If the 1280 x 720 mode scales a 1920-wide window of the sensor, the full-width field of view would be 2 atan(1296 / (605 x 1.5)) = 110 deg, matching the team figure. Otherwise the 110 deg is a diagonal or catalogue figure.
- Tests: none (documentation and a parameter; no code or test reads `hfov_deg` yet).
- Open:
  - On the robot: `v4l2-ctl -d /dev/camera1 --list-formats-ext`, and one frame at 1280 x 720 against one at full resolution, to see whether 720p is a crop.
  - **Proposal for `docs/SPEC.md` (shared; needs both owners):** the side-camera row (section 3, sensors) and the cell-coverage row (section 7, the interface contract) say 110 deg, and about 290 deg of total coverage. Measured at 1280 x 720, the total is about 70 + 93 + 94 = 257 deg. To do: change "110 deg" to "about 93 deg at 1280 x 720 (calibrated 2026-11-20)" and "about 290 deg" to "about 257 deg". Mission_nav to judge whether the no-turn default still holds.

## 2026-11-20 | P2 | Side-camera mount rotations refined on the overlay bag (task 7)
- By: Anton (bag, request); Claude Code (agent)
- Changed:
  - `config/calibration/extrinsics.yaml`: rpy, with xyz kept from the tape:

    | Camera | Tape rpy (deg) | Refined rpy (deg) |
    |---|---|---|
    | left | 0, 0, 90 | -1.0, -1.0, 88.5 |
    | right | 0, 0, -90 | 2.0, -5.5, -90.25 |

  - `core/overlay.py`: `draw_points` crashed (OpenCV assertion) when no point fell inside the image. It now returns the image unchanged. New `test_overlay.py`.
- Why:
  - **Deviation from the plan:** the dev machine has no display (no DISPLAY or WAYLAND_DISPLAY in WSL), so `overlay.py --interactive` could not run. Instead, a scratch script scored a mount by how well lidar depth edges land on image edges.
    - **Lidar edges:** points with a neighbour within about 0.7 deg that is more than 0.25 m farther away.
    - **Image edges:** Canny edges, then a distance transform.
    - **Score:** the mean of exp(-d / 3 px) over the projected edge points.
    - **Search:** coordinate search from coarse to fine (2 to 0.25 deg).
    - **Data:** 8 frames, at 5, 12, 25, 30, 45, 52, 65 and 70 s, covering the bag's 4 poses, with 0.5 s of scans accumulated per frame.
  - **Translation kept from the tape:** also fitting xyz (+-5 cm) improved the score by less than 1% (left 0.0952 to 0.0964, right 0.1318 to 0.1331). Translation is weakly constrained at 1-3 m, so the tape values were kept.
  - **Consistency:** each frame fitted alone gives a similar rotation.
    - Left: roll -0.5 to -2, pitch 0 to -1.5, yaw 87-88.75. One outlier: 70 s, at -3.75, -3, 87.
    - Right: roll 1.25-5.75, pitch -5.5 to -7.5, yaw -90.5 to -91.75. Roll is the least constrained.
  - **Right camera:** its lens points about 5.5 deg up and is rolled about 2 deg. That matters: at 2 m, 5.5 deg moves a point by about 19 cm.
  - **Visual check** (overlays at 5, 25, 45 and 65 s, tape against refined):
    - right, 5 s: the near band now sits on the board's top edge, where it was above it;
    - right, 65 s: the band now follows the OSB wall's slanted top edge, where it was above it and flatter;
    - left: small changes; the board-top band at 45 s fits slightly better.
- Tests: `colcon test --packages-select lite3_perception`: 265 tests, 0 failures, 2 skipped (the bag tests).
- Open:
  - The rotations depend on the provisional intrinsics. Redo them after the checkerboard bags are re-recorded, or if a camera is moved.
  - The edge-alignment scorer is a scratch script, not in the repo. Promote it to `tools/` (with its scoring in `core/` and pytest) if it is to be reused.
  - Anton to confirm the refined mounts with the interactive overlay on a machine with a display, or with the `lidar_fusion` overlay topic before session B.

## 2026-11-20 | P2 | Mount fit added to tools/overlay.py (task 7)
- By: Anton (request); Claude Code (agent)
- Changed:
  - `core/mount_fit.py` (new): `lidar_edges`, `edge_distance`, `optical_from_parent`, `alignment_score` and `fit_mount`. This is the earlier scratch method, with a vectorised neighbour search: 30 nearest neighbours by direction within 0.7 deg.
  - `tools/overlay.py --fit`, with the options:
    - `--times` (still frames);
    - `--fit-translation` (xyz within 5 cm, off by default);
    - `--sigma`;
    - `--write`;
    - `--out`, for start and fit overlays side by side.
  - The fit prints the score of each frame, and the rotation fitted on each frame alone as a consistency check.
  - `core/extrinsics.py`: `update_mount_text` edits one camera's lines and keeps the file's comments. It is used by `--write` and by the interactive `w` key, which used to drop the comments.
  - Tests: `test_mount_fit.py` (new) and two tests in `test_extrinsics.py`.
  - `extrinsics.yaml`: right yaw -90.25 to -90.5 deg, the repo tool's result, so the file can be reproduced with one command. The header comment names the command.
  - The plan's task 7 and file list.
- Why:
  - The mounts must be refitted after the checkerboard bags are re-recorded, and the dev machine has no display.
  - **Test scene:** the synthetic test first drew lidar points as dots, which Canny turns into rings. The true mount then scored lower than one slightly off, so the test was wrong, not the fit. The scene now draws boards whose outlines are the lidar edges, as in a real scene.
  - **Neighbour count:** 12 nearest neighbours missed 10-23% of the edges found by the radius search, and single-frame fits on the left camera's 5 s and 12 s frames then drifted to about -7 deg pitch. 30 neighbours restores the edge count and the consistency; 60 changes nothing.
- Tests:
  - `colcon test --packages-select lite3_perception`: 270 tests, 0 failures, 2 skipped (the bag tests). The interfaces add 4 more, all passing.
  - End to end on `p2_overlay_2026-11-20`, starting from the tape mounts (about 10 s per camera):

    | Camera | Fitted rpy (deg) | Score, tape to fit |
    |---|---|---|
    | left | -1.0, -1.0, 88.5 | 0.074 to 0.096 |
    | right | 2.0, -5.5, -90.5 | 0.075 to 0.132 |

  - Spread of the single-frame fits:
    - left: within about 1.5 deg at 5-52 s;
    - right: roll 0.5-3.75, pitch -5.25 to -6.75, yaw -89.5 to -92.
  - The left camera's 65-70 s frames (a curtain, frame scores about 0.01) fit poorly and should be left out of future fits.
- Open: the redo after re-recording is `overlay.py <bag> --camera <side> --calibration config/calibration/cam_<side>.yaml --fit --times <still frames> --write`.

## 2026-11-20 | P2 | Right side camera dead after NUC reboot; recovery by full power cycle
- By: Anton (diagnosis on the robot, fix); Claude Code (agent)
- Changed:
  - `notes/2026-11-17_side_camera_integration.md` section 2: the symptom and the recovery.
  - `PLAN_P2_PERCEPTION.md` session B, B.4 step 1: check `ls -l /dev/camera1 /dev/camera2` before launching, with the recovery.
- Why:
  - **Symptom:** after session A, `side_cameras.launch.py` failed three times on the right camera with `Failed opening device /dev/camera2: Permission denied (13)`, also after NUC reboots.
  - **Diagnosis:** in the container, `/dev/camera2` was `c--------- 0 nobody nogroup 81, 2` (mode 000, 0 links), while `/dev/camera1` was `crw-rw-rw-`, and `lsusb` listed both cameras. The node was dead, not the camera.
  - **Fix that worked:** turning off the whole robot, waiting, turning it on, and waiting before turning on the NUC.
  - This corrects the 2026-11-17 note that a cold boot always brings both cameras up: rebooting the NUC alone did not.
- Tests: none (procedure).
- Open:
  - UNVERIFIED cause: the port 3 camera not ready, or re-enumerating, at container start. Staff could confirm it on the host with `dmesg`.
  - The required wait times are not measured.
  - If it recurs after a full power cycle, swap the cameras between ports 1 and 3 to tell a port or mapping fault from a camera or cable fault.

## 2026-11-20 | P2 | Session B: read-write camera check before launch
- By: Anton (request, tests on the robot); Claude Code (agent)
- Changed: `PLAN_P2_PERCEPTION.md` session B, B.4 step 1. The device check runs immediately before the side-camera launch, opens both devices read-write, and says what to save if the launch still fails.
- Why:
  - After a full power cycle, `ls -l` and a read-only open of `/dev/camera2` passed, but `side_cameras.launch.py` still logged `Permission denied` for it. `v4l2_camera` opens devices read-write, so a read-only open is not a sufficient check.
  - The failure could not be reproduced afterwards. Started alone, `v4l2_camera_node` on `/dev/camera2` opened the device and streamed.
- Tests: none (procedure).
- Open:
  - The cause of the intermittent failure is UNVERIFIED. Leading hypothesis: the port 3 camera re-enumerates on the host shortly after boot, killing its container node after the check has passed.
  - The `ls -l` taken right after the next failure will confirm or rule this out.

## 2026-11-20 | P2 | Recorded side images are greyscale (variant C)
- By: Anton (rqt_image_view showed nothing on the NUC); Claude Code (agent)
- Changed: none.
- Why (verified fact): `/cam_right/image_raw/compressed` in `p2_calib_right_2026-11-20` has `format` `yuv422_yuy2; jpeg compressed mono8`. With `output_encoding: yuv422_yuy2`, compressed_image_transport writes greyscale JPEGs (1280 x 720 x 1 channel, about 180 KB each).
  - **Effect on viewers:** `rqt_image_view` then tries to convert the decoded image back to `yuv422_yuy2`, fails, and shows nothing. `cv2.imdecode`, as in `core/images.decode_compressed`, decodes it as greyscale.
  - **Effect on bags:** every side image recorded with variant C is greyscale; the session A overlays confirm it. Live, the detector gets colour from the raw topic. Bag replays (session B gates) would therefore give the detector and the VLM greyscale side images, unlike the live run.
- Tests: decoded one message from the bag (shown above).
- Open:
  - **Decision for Anton before session B:** keep variant C (greyscale side images, which QR and calibration do not mind), or switch to C-rgb8 (colour, about 115% of one core for both drivers, H1). The C-rgb8 compressed format is UNVERIFIED (expected `rgb8; jpeg compressed bgr8`); check one message before relying on it.
  - Viewing on the NUC: a cv2-based viewer of `/view/cam_<side>/image_raw/compressed` (from `bag_throttle.py --prefix /view --rate 5`) works where `rqt_image_view` does not.

## 2026-11-20 | P2 | Intrinsics from the new left bag for both cameras; mounts refitted; C-rgb8 for session B
- By: Anton (bags, decisions); Claude Code (agent)
- Changed:
  - `cam_left.yaml`: from the new bag `p2_calib_left_2026-11-20_2`, which has the board over the whole image.
  - `cam_right.yaml`: a copy of `cam_left.yaml`.
  - `extrinsics.yaml`: rotations refitted with the new intrinsics.
  - `core/intrinsics.py` and `calibrate_intrinsics.py`: `fixed_d` / `--distortion-from`, which fits K with the distortion kept. A test is in `test_intrinsics.py`.
  - `SPEC_PERCEPTION.md` section 5 and `cameras.yaml`: side-camera field of view 96 deg.
  - `PLAN_P2_PERCEPTION.md` B.4:
    - variant C-rgb8 with its launch commands;
    - a CPU reading during recording;
    - base height 0.34 filled in.
- Why:
  - **New left bag:** 120 s. Its `metadata.yaml` was empty after zipping, so it was rebuilt with `ros2 bag reindex -s sqlite3`. The board was found in 1039 of 1115 frames sampled at 10 Hz and covers all 48 cells of the 8 x 6 grid. The default spread selection still gives only 14 views (15 needed), so `--views all-still` was used: 67 views.
  - **New left fit, `plumb_bob`:**
    - fx = fy 594.4, cx 658.7, cy 396.8; k1 -0.025 (barrel distortion);
    - test RMS 0.43 px; `rational_polynomial` and `equidistant` were no better (0.428, 0.431);
    - bootstrap std: fx 3.3, cx 1.6, cy 3.8 px, against 8.8, 9.9 and 4.9 for the first bag;
    - field of view 96 deg.
  - **The first left fit was wrong where it extrapolated:** k1 had the wrong sign (+0.041), the principal point was 14 px off, and rays in the corners were up to 3 deg off. Combining both left bags was rejected: it moved the edges by 0.7 deg towards the poorer first fit.
  - **Right camera:** Anton suggested reusing the left calibration, since the cameras are the same model. Three options were compared by the mount-fit score on `p2_overlay_2026-11-20`, which uses the same images and edges for all three:

    | Right camera calibration | Score | Fitted rpy (deg) | Single-frame fits |
    |---|---|---|---|
    | its own fit | 0.132 | 2.0, -5.5, -90.5 | |
    | its own K, left distortion fixed (fx 585, cy 406) | 0.135 | -6.0, -9.5, -91.5 | spread up to 7 deg |
    | **left copied as-is** | **0.142** | **1.75, -4.25, -90.5** | within about 1.5 deg, except one frame |

    The right bag's central views cannot separate K from the distortion, so the left camera's full-coverage fit is the better estimate.
  - **Mounts,** fitted with `overlay.py --fit --times 5 12 25 30 45 52 65 70 --write`:
    - left [-0.25, -0.5, 88.75], score 0.097 to 0.107;
    - right [1.75, -4.25, -90.5], score 0.129 to 0.142;
    - translations from the tape.

    These are the pre-swap mounts. After the cameras move to their final mounts, record a new overlay bag and refit.
  - **C-rgb8 for session B (Anton's decision),** from test bag `p2_rgb8_test_2026-11-20` (logs in `docs/perception/logs/rgb8_test_2026-11-20/`):
    - format `rgb8; jpeg compressed bgr8`, 3-channel colour, checked by eye;
    - 62 Hz per camera, max gap 29 ms;
    - JPEGs of 182-243 KB, about the size of the greyscale ones.

    CPU was about 40% of a core per driver with no compressed subscriber (`top` ran before the recording). The JPEG cost during recording is not measured yet, so session B takes a reading.
  - The driver log shows `Requesting format: 2592x1944 YUYV` before `1280x720`, so the full sensor mode is available. This is relevant to the open field-of-view question.
- Tests:
  - `colcon test --packages-select lite3_perception`: 271 tests, 0 failures, 2 skipped (the bag tests). The interfaces add 4 more, all passing.
  - `test_fixed_distortion_kept_and_focal_length_recovered` passes.
- Open:
  - Optional: a right-camera checkerboard bag with full coverage, to replace the copy.
  - Mount refit after the camera swap.
  - CPU with C-rgb8 while recording.
  - The bag-replay override of `camera_info` and camera TF, if the calibration changes after session B.

## 2026-11-21 | P2 | walk_cells_A: annotation video, ground-truth templates, SLAM failure
- By: Anton (bag, request); Claude Code (agent)
- Changed:
  - `tools/bag_video.py` (new), with `core/video.py` and `test_video.py`. It makes an H.264 video of a walk bag: left | front | right panels at 10 Hz of bag time. The header shows:
    - bag seconds (as used in truth.yaml) and the clock time;
    - the robot's pose in `arena` (or `map`) from `/tf` and `/tf_static`, with its cell.

    A `PoseGuard` replaces the pose with `POSE LOST since <t> s` once it moves faster than `--max-speed` (2 m/s).
  - `docs/perception/truth/walk_cells_A_2026-11-20/` (new):
    - `items.csv`: things to detect or avoid, with their cells and coordinates;
    - `stops.csv`: timed stops and crossings;
    - `README.md`: conventions and columns.

    Anton annotates in a spreadsheet; the agent converts the CSVs to `truth.yaml` (spec 15) with `core/truth.py`, task 12, still to do.
  - Bag `bags/walk_cells_A_2026-11-20`. It was recorded with `LAYOUT` empty, as `walk_cells__2026-11-20`, and renamed (folder, db3 and the metadata file entry). Its video is `bags/walk_cells_A_2026-11-20.mp4`.
- Why:
  - Anton did not follow the planned segment timings, so the segments are annotated from the video, by time.
  - **Bugs fixed during development:**
    - Video writers drop frames of a different size without an error, so the first video had 16 frames. Every panel now has a fixed size, with letterboxing.
    - `numpy` was imported but unused (flake8).
- Tests:
  - `colcon test --packages-select lite3_perception`: 276 tests, 0 failures, 2 skipped (the bag tests). The interfaces add 4 more, all passing.
  - The walk A video: 1908 frames written and 1908 read back; colour side images, checked by eye.
- Findings in walk_cells_A_2026-11-20 (190.7 s; C-rgb8 side images, colour):
  - **SLAM failed at 76.6 s.**
    - `arena -> base_link` moved sensibly within about (1.0..2.1, -0.2..0.8) until 75 s, then jumped to (-17, 1.4) at 80 s and to thousands of metres by the end.
    - `/fastlio/odometry` diverged at the same time, and `map -> odom` (the SLAM correction) followed.
    - `/leg_odom` stayed bounded but is not a usable substitute (it jumps by about 0.8 m while the robot stands).
    - Only 0-76 s has usable robot poses.
  - **System-wide stalls from 111 s:** every topic (cameras, Livox points and IMU, `/imu/data`) has the same 19-26 receive gaps of 0.5-4.5 s, all after 111 s. 0-111 s is clean except one 0.8 s gap at 1 s. A stalled NUC, likely CPU or memory taken by the diverged FAST-LIO, is the leading explanation (UNVERIFIED: no CPU log).
  - **Side throttle:** median 100 ms between frames (10 Hz). The mean of 7.8 Hz comes from the stalls.
  - **Start pose:** while standing at the start, the robot is at arena x of about 1.0, not 0. Either the start was cell (1, 0), or `arena_frame.py` started after the robot had moved about 1 m (asked Anton).
- Open:
  - Report the FAST-LIO divergence to Luke (`lite3_launcher` is mission_nav's); it also crashed (`<defunct>`) on an earlier launch the same day.
  - Before recording walk B, confirm SLAM stays stable, for example by watching `arena` x, y with `ros2 run tf2_ros tf2_echo arena base_link` during the walk, and record `top` alongside.
  - The truth converter (task 12) once the CSVs are filled in.

## 2026-11-21 | P2 | Walk A ground truth: truth.py, converter, arena re-zeroed
- By: agent (Claude), with Anton
- Changed:
  - `core/truth.py` (new, plan task 12): `csv_to_truth()` converts `items.csv` and `stops.csv`; `parse_truth()` validates against the `competition.yaml` vocabulary (scenes, labels, cameras, walls, stop kinds, item ids in view, stop time order, task ids); `consistency()` lists soft problems (positions outside their cell, tags with nothing matching in view); `arena_from_poses()` derives map -> arena from the start stop.
  - `tools/truth_from_csv.py` (new): writes `truth.yaml`, re-derives the arena from the bag and compares the SLAM pose at each stop with the annotation.
  - `docs/perception/truth/walk_cells_A_2026-11-20/`: Anton's filled-in `items.csv` and `stops.csv`, and the generated `truth.yaml`.
  - **truth.yaml format, extended from the spec 15 template** (decision): a `stops` list (time, kinds, cell, xy, cameras, items in view with optional distances) replaces `segments` and `people_stops`, since stops serve several purposes at once (one stop is survivor, QR and people); the gate tests select stops by kind. Added `prints[].xy`, `qr_codes`, `obstacles`, `features`, `person_areas`, `arena` and `pose_valid_s`; `cells[].qr` is a list (one cell has two codes). `centre_blocked` also takes `partial`.
- Why:
  - Anton confirmed the walk started in cell (0, 0), with his coordinates relative to it. The bag's `map -> arena` was latched at 0.95 s, before the robot settled: it is 1.051 m behind in x (-0.061 m y, +1.7 deg yaw) the median start pose (0-27 s, 250 poses). The `arena` block replaces the recorded transform on replay.
  - Layout A could not follow the plan's setup (Anton, 2026-11-21): 3 prints over 2 cells, 2 QR codes (both 10 cm), one market scene cell with no objects or hazards listed, stairs in view but not crossed, no curtain, no overlay stops. Fine for tuning; walk B must still meet the spec 15 minimums for the gates.
- Tests:
  - `test/test_truth.py`: 14 passing. flake8 and pep257 clean.
  - Converter on walk A: re-zeroed SLAM vs annotation at the 5 stops before 76.6 s: 0.00, 0.15, 0.21, 0.23, 0.26 m (annotations are rough). One check: the stop at 79 s gives x 0.7 in cell (0, 1), whose edge is at 0.51 (asked Anton).
- Open: no `tasks` answers for walk A; no distances in `in_view` (H3 needs them in walk B); `bag_video.py` still shows the recorded arena.

## 2026-11-21 | P2 | H2/H3 replay harness; first development run on walk A
- By: agent (Claude)
- Changed: `core/bag_eval.py` (new: persistent survivor tracks per stop, H2 per-print results, H3 per-stop results), `lite3_perception/replay.py` (new: plays a bag through `perception_bag.launch.py` with the bag's compressed side topics, relays `/tf_static` with the truth.yaml arena in place of the recorded one, records `/perception/located`, JSON-lines cache), `test/test_bag_cells.py` (H2), `test/test_bag_people.py` (H3), `test/_bag_gate.py`, `test/test_bag_eval.py`.
- Why: plan task 12. The tests print "development run" for any layout other than B; gate runs are on walk B.
- Tests: `test_bag_eval.py` 4 passing; lint clean. Development run on walk A (stops before 76.6 s only; 1774 located detections):
  - **H2:** 3 of 7 prints in view found in their true cell (p2, p3 at 55-65 s on the left; p3 at 69-73.5 s on the front), 3 prints over 2 cells (the gate needs 6 over 4). Misses:
    - at 30.5 and 42 s, the left camera's survivor detections are the people about 2.2-2.5 m away (top heights 1.0-1.4 m, correctly rejected), so p1 and p2 were not detected by the COCO model;
    - p1 on the right at 55-65 s was detected (30 detections) but never positioned: low (0.2 m) and about 0.5 m away, in the lidar's near blind zone (spec 9.5).
  - **H3:** people behind the low walls were rejected by the height check at every stop. One valid right-camera track at 69 s, at (0.56, 1.43) and 0.8 m range, matches no print annotated for the right camera at that stop; it is near p2 and q1, so it may be an unannotated view of p2 (asked Anton). No print distances are annotated, so H3 cannot be judged on walk A.
  - **Height check on prints:** p3's front-camera detections at 69-73.5 s have a median top height of 0.61 m, against the 0.6 m threshold, so 32 of 43 were rejected. Tuning `survivor_max_top_height_m` (or finding a height bias) is P2 tuning on walk A.
- Open: the right-camera blind zone; detector recall on prints (P8); the top-height bias.

## 2026-11-21 | P3-P6 | Plans drafted; early start approved; course VLM and scoring facts verified
- By: agent (Claude), with Anton
- Changed:
  - `plans/PLAN_P3_PERCEPTION.md`, `PLAN_P4_PERCEPTION.md`, `PLAN_P5_PERCEPTION.md`, `PLAN_P6_PERCEPTION.md` (new, drafts for approval).
  - Spec 12.1: the course server API, verified from the Session 6 handout and its lab files (`client.py`, `prompt.txt`): `POST <url>/analyze`, multipart `group_id`, `prompt`, `image`; reply and error formats. Spec 12.2: provider Gemini, budget. Spec 13.3: accepted and rejected bodies from booklet p. 10.
- Why:
  - **Early start (owner override of AGENTS.md 4.3 step 5):** Anton approved starting P3-P6 before the P2 gate has passed and merged (2026-11-21), since walk B arrives next week and may use new mounts.
  - Order: P5 first (its NET test must run before 26 Nov), then P3, P4, P6. P5 branches from `main`; P3, P4 and P6 stack on `perception/p2-fusion`.
  - Registered group ID `group09_80ob` (Anton). The repository is private (anonymous GitHub request: 404, 2026-11-21), so it goes in `competition.yaml` as the spec says.
  - Cloud provider Gemini (Anton); development budget S$6.20 in Google AI Studio. The key is in `~/.config/lite3/cloud_vlm.env` (outside the repo, mode 600) and works: the model list was read on 2026-11-21 (no charge). Candidate models for P4 come from that list.
  - The handout and booklet PDFs are kept in `bags/refs/` (git-ignored), moved there from `docs/perception/notes/`.
- Tests: none.
- Open: approval of the four plans; the P4 code-fence decision; the walk A task answers (P6); people in mosaics sent to Gemini (P4).

## 2026-11-21 | P4 | Cloud VLM budget raised to S$13.20
- By: agent (Claude), for Anton
- Changed: spec 12.2 and `PLAN_P4_PERCEPTION.md` task 9: budget S$13.20 (Anton topped up the Google AI Studio credit); the walk A model comparison cap goes from US$1.50 to US$3 (about S$4), leaving the rest for P6 replays and the NET test.
- Why: Anton's top-up.
- Tests: none.
- Open: plan approval still pending.

## 2026-11-21 | P3-P6 | Plans approved
- By: Anton
- Changed: `PLAN_P3_PERCEPTION.md`, `PLAN_P4_PERCEPTION.md`, `PLAN_P5_PERCEPTION.md`, `PLAN_P6_PERCEPTION.md` approved as written.
- Why / decisions:
  - P4 code fences: a reply wrapped in one Markdown code fence is unwrapped before validation and the unwrap is logged (the agent's recommendation; spec 12.3 to be updated in P4).
  - P4: sending walk A mosaics that show team members to Gemini is acceptable.
  - P6: walk A expected answers confirmed: M04 "My friend is in the market."; M05 survivor in cell (0, 1), pos [0.0, 1.02]; M01-M03 have no answer in layout A.
  - Walk A annotations: p2 was not in the right camera's view at 69 s, so the valid right-camera track at (0.56, 1.43) is a false accept to explain in P2 tuning. The 79 s stop is kept as annotated (x 0.7, cell (0, 1)).
- Tests: none.
- Open: none.
- Verified (Anton, 2026-11-29): zxing-cpp is installed on the robot (P3 ROBOT gate row); the competition ran `2ff5b06`.

## 2026-11-21 | P3 | QR reader built (tasks 1-8)
- By: agent (Claude)
- Changed (branch `perception/p3-qr`, on `perception/p2-fusion`):
  - `core/qr_decode.py` (new): zxing-cpp behind `decode()` (whole frame, 1x, optional count of undecoded finds) and `decode_crop()` (box plus margin, 1x then one cubic upscale).
  - `core/qr_text.py` (new): first scene named in a message, whole words, case-insensitive, synonyms from `competition.yaml`.
  - `core/frames.py` (new): `StampBuffer`, frames matched by image stamp.
  - `core/detection.py`: `LatestSlots.clear()` and `wake()`.
  - `nodes/qr_reader_node.py`: scan path (stamp-gated, newest wins, paused in ON_STAIRS and ON_TERRAIN), crop path (crops first, queue of 4, continues in every state), one worker thread, stats.
  - **Decision (memory):** the buffer keeps only the frames the detector will process, by running its `RateGate` at the same rates; buffering every raw frame for 2 s would hold about 180 MB per side camera on the NUC.
  - `config/perception.yaml`: qr_reader parameters.
  - `tools/qr_fixtures.py` (new): scans a walk's QR stops offline and exports fixtures. `test/fixtures/qr/`: three frames and three crops of q1 from walk A (one per camera), checked by eye.
  - `replay.py` records `/perception/qr` and keeps the launch log; `core/bag_eval.py` scores QR stops.
  - Tests: `test_qr_decode.py`, `test_qr_text.py`, `test_qr_reader_node.py`, `test_bag_qr.py` (Q3, Q5), `test_bag_eval.py`.
  - Spec 6.3: buffer design, verified `return_errors` behaviour, measured cost, reading range, parameters.
  - `docs/perception/logs/2026-11-20_zxing_group9/`: the robot install logs (Q6 evidence).
- Why: plan P3.
- Tests:
  - Q1 `test_qr_decode.py` (6 bag fixtures, generated codes with rotation, blur and JPEG, crop upscaling): pass. Q2 `test_qr_text.py`: pass. Q4 `test_qr_reader_node.py` (rates within 10% per camera, pause with crops continuing, small code by upscaled crop only, 0.5 s delayed detection matched by stamp, detection older than the buffer dropped and counted): pass.
  - Q3 development run on walk A (not a gate run): q1 ("J") decoded at the 79 s (right, 16), 86-108 s (front, 9) and 114 s (left, 12) stops; not at 30.5 s (left, about 1.7 m) or 55 s. q3 (27-character message) never decoded. No wrong text in 141 decodes.
  - Q5 on the dev machine from the replay's stats: left 2.9 ms, right 2.8 ms, front 1.3 ms per frame; 1.9% of one core at the defaults (flag at 25%): pass.
  - Q6: the robot logs of 2026-11-20 (`zxing_group9`) show `Successfully installed zxing-cpp-3.1.1`, `Version: 3.1.1`, and `zxingcpp ok, numpy 1.21.5 cv2 4.5.4`: pass (ROBOT, run by Anton 2026-11-20).
- Open: Q3 gate run on walk B (needs 10 cm and 15 cm codes at centre stops); the long-message reading range is a risk for M04 (spec 6.3).

## 2026-11-21 | P3 | AUTO gate status
- By: agent (Claude)
- Changed: none (test run).
- Why: P3 gate, on `3d36997` (branch `perception/p3-qr` on `perception/p2-fusion`).
- Tests: Q7 regression: `colcon build` clean; `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 338 tests, 0 failures, 6 skipped (the bag tests, run separately: Q5 pass, Q3 development run on walk A as logged above). Q1, Q2, Q4, Q5, Q6, Q7: pass.
- Open: **Q3 needs walk B**, so the P3 gate has not passed.

## 2026-11-21 | P5 | Scoring client built (tasks 1-9)
- By: agent (Claude)
- Changed (branch `perception/p5-scoring`, from `main` f8d9976):
  - `config/competition.yaml`: `group_id: "group09_80ob"` (registered, Anton); `core/competition.py` checks `group##_XXXX` (booklet p. 9).
  - `core/scoring.py` (new): booklet payloads, pre-send validation, response parsing (accepted, rejected with reason, failing), defensive practice-feedback parsing, and `DeliveryQueue` (latest per task, queue order, one in flight, backoff 1, 2, 4 then capped at 5 s, accepted payloads never resent, a return to the accepted payload while another is in flight is sent again).
  - `nodes/scoring_client_node.py`: real delivery with `requests` on a send thread and a separate health-probe thread; TaskStatus per transition with the payload JSON and practice feedback in `detail`; alerts on REJECTED, INVALID and health changes; JSON-lines exchange log; `dry_run`; start-up refusal with the placeholder ID.
  - **Launch argument `dry_run`** (decision, safety): `perception.launch.py` default false, `perception_bag.launch.py` default true, and `test_launch.py`, `test_stub_endpoints.py`, `test_fake_report.py` set it, since with the registered ID a launch test on RI_network would otherwise submit for real.
  - `tools/score_check.py` (new): the S6 practice-server check; refuses without `--practice`.
  - `package.xml`: exec dependency `python3-requests`.
  - Tests: `test_scoring.py` (S1, queue rules), `mock_scoring.py`, `test_scoring_client_node.py` (S2-S5), `test_competition.py` (group ID format).
  - Spec 13: verified response bodies, the `dry_run` launch argument, threads, validation rules, the practice check; the spec's `competition.yaml` example has the registered ID.
- Why: plan P5. Decisions within the plan: the first health result alerts only if unhealthy (avoids a start-up alert on every launch); a qr result may carry `scene_type` and `pos` or `null`, as in the booklet's M04 example.
- Tests: `test_scoring.py` and `test_competition.py` 80 passed; `test_scoring_client_node.py` 17 passed; `score_check.py` run end to end against the mock (9 exchanges logged).
- Open: S6 (NET) before 26 Nov; `requests` on the NUC UNVERIFIED (S6 step checks it).

## 2026-11-21 | P5 | AUTO gate tests passed; S6 (NET) pending
- By: agent (Claude)
- Changed: none (test run).
- Why: P5 gate, AUTO part, on `e86cd29` (branch `perception/p5-scoring`, on `main` f8d9976; main has not moved).
- Tests:
  - S1 `test_scoring.py`: pass (booklet p. 12 payloads match as text).
  - S2 `test_scoring_client_node.py` (accepted, rejected 200/4xx, timeout, 5xx, unparseable, supersede, never resend, one in flight, log, invalid, practice feedback): pass.
  - S3 dry_run: pass. S4 start-up refusal: pass. S5 health transitions and a hanging probe: pass.
  - S7 regression: `colcon build` clean; `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 295 tests, 0 failures, 1 skipped. The skip is P1 G3 (`test_bag_rates.py`), run separately on `walk_cells_provisional_20261117` with a cameras file that subscribes to the bag's compressed side topics: pass, front 97%, left 100%, right 100% of target.
- Open: S6 NET by Anton before 26 Nov (procedure in `PLAN_P5_PERCEPTION.md`); the branch must be pushed for the NUC to pull it.

## 2026-11-21 | P4 | Scene query built; Gemini model chosen on walk A
- By: agent (Claude)
- Changed (branch `perception/p4-scene`, on `perception/p3-qr`, with the P5 commits cherry-picked so the stack has the scoring client; they are skipped as already applied when P5 reaches `main`):
  - `core/validation.py` (new): reply validation (12.3), code fences unwrapped and flagged.
  - `core/vlm_backends.py` (new): `CourseBackend` (multipart `/analyze`), `GeminiBackend` (REST, JSON schema, thinking level, usage), `ReplayBackend`, `CircuitBreaker` (probe and cooldown modes), `BackendWorker` (queue, one in flight, timeout and retry, dropped jobs answered with a failure), reply-file loading, cost estimate.
  - `core/frames.py`: `mosaic()` (grid and per_camera within 1024 x 768) and `fit()`.
  - `nodes/scene_query_node.py`: live, replay and disabled modes; one result per backend per request; breaker alerts; oversize images re-encoded.
  - `config/prompts.yaml`: the cell prompt (10.3, with the lab's competition-context paragraph); `config/perception.yaml`: scene_query parameters; `config/competition.yaml`: provider gemini, model gemini-3.1-flash-lite.
  - **Launch argument `vlm_mode`** (decision, safety and cost): `live` in `perception.launch.py`, `disabled` in `perception_bag.launch.py`, set to `disabled` by every launch test, so no test spends Gemini credit or waits on the course server; `vlm_replay_path` for replay.
  - `tools/vlm_eval.py` (new): per-cell mosaics from a walk's stops, one backend and model, validation and accuracy against truth.yaml, reply file (the replay cache), a spend ledger with a budget stop.
  - `docs/perception/truth/walk_cells_A_2026-11-20/vlm/`: the chosen model's walk A replies (cloud replay cache for P6 development) and summary.
  - Tests: `test_validation.py` with `test/fixtures/vlm/`, `test_vlm_backends.py`, `test_frames.py`, `mock_vlm.py`, `test_scene_query_node.py`.
  - Spec 12: Gemini request format (verified by a call), model table, layout, budget; 12.3 code fences; 12.4 dropped jobs, `vlm_mode`, oversize images. Plan: V3 procedure.
- Why: plan P4. Model choice on walk A (11 stops, grid): see spec 12.2. gemini-3.1-flash-lite matches gemini-3.8-flash on scenes (8/11, market cell 3/3) at a quarter of the latency (1.4 s against 6 s; 3.8's p95 of 16 s exceeds the 8 s timeout) and a quarter of the price. The scene misses are views into the neighbouring market cell (open-view check, P6). Object accuracy cannot be judged on walk A: its truth lists no objects, and the models report food in the market cell.
- Tests: `test_validation.py` 18, `test_vlm_backends.py` 18 (three runs), `test_frames.py`, `test_scene_query_node.py` 11 (two runs): pass.
- Spend: US$0.063 on walk A (ledger `~/perception_logs/vlm_spend.jsonl`; all runs in `~/perception_logs/2026-11-21_P4_vlm/`).
- Open: V3 (NET) by Anton, on walk A now and on walk B when it exists.

## 2026-11-21 | P4 | AUTO gate status
- By: agent (Claude)
- Changed: `nodes/scene_query_node.py`: an empty or undecodable request image no longer crashes the node (found by the P0 endpoint test, which sends an empty image); test added.
- Why: P4 gate, on `dfcad30` (branch `perception/p4-scene`).
- Tests: V1 `test_validation.py`: pass. V2 `test_scene_query_node.py` (each backend its own result; a slow backend does not delay the other; timeout, one retry, failure; course breaker opens after 3 failures and closes by probe; cloud breaker cooldown trial; images within 1024 x 768; one request in flight per backend): pass. V4 replay mode: pass. V5 regression: `colcon test`: 462 tests, 0 failures, 6 skipped (bag tests).
- Open: **V3 (NET) by Anton**; the P4 gate has not passed until it does.

## 2026-11-21 | P6 | Reporter built (tasks 1-9); walk A development runs
- By: agent (Claude)
- Changed (branch `perception/p6-reporter`, on `perception/p4-scene`):
  - `core/cell_map.py`, `core/tasks.py`, `core/cell_trigger.py`, `core/hints.py` (new); `core/frames.py`: frame ring, frame choice by IMU rate then sharpness, open-view ray cast on the occupancy grid.
  - `nodes/reporter_node.py`: the full reporter (queries with mosaics, votes, submissions, FINISHING, reports and markers, cell-map debug markers, hints, SECOND_VIEW requests, detection-loss alert); the P0 fake report kept.
  - `config/perception.yaml`: `map_topic: /map`, `detections_topic_prefix`, `detections_timeout_s`, `frame_buffer_hz` (4, memory), `mosaic_jpeg_quality`. `package.xml`: nav_msgs, tf2_ros, tf2_msgs, rosgraph_msgs.
  - `lite3_perception/mission_replay.py` (new) and `test/test_bag_mission.py` (R5): the bag through all nodes with the replay (or, for development, live) VLM backend, `/mission/state` injected from stops with a `mission_state`, FINISHING at the end of `pose_valid_s`, dry_run; scenes read from the cell-map markers.
  - `core/truth.py` and `tools/truth_from_csv.py`: `tasks.csv` (expected answers) and a `mission_state` column in `stops.csv`; walk A `tasks.csv` (M04, M05 as Anton confirmed) and regenerated `truth.yaml`; README updated.
  - Tests: `test_cell_map.py`, `test_tasks.py` (R1), `test_cell_trigger.py` (R2), `test_hints.py`, `test_reporter_node.py` (R3), `test_truth.py` additions.
  - Spec 6.5 "as built"; plan: R6 procedure.
- Why: plan P6. Decisions: a re-resolved submitted hypothesis counts as 0 support (11.3 rule 3); frames kept at 4 Hz per camera (memory); the mission state is taken at the frame time from the node clock.
- Tests: R1, R2, R3 pass (unit and in-process node tests).
- R5 development runs on walk A (to 76.6 s, where the poses stop being valid; not gate runs):
  - With the walk A reply cache (replies recorded from all three views): the cache cannot reflect the reporter's open-view choices, so cell (1, 1) resolved market from the cached answer. The cache is only meaningful when recorded from the reporter's own mosaics (the V3/R6 run on RI_network does that).
  - **Live Gemini** (`LITE3_VLM_MODE=live`, 4 cloud queries, under US$0.01): queries at (0, 0), (1, 0), (1, 1), (0, 1), one per pass. The open-view check left out the front and left views at (1, 1) (looking into the market cell), and (1, 1) resolved none (correct). (0, 1) resolved market (correct). **M05 submitted (0, 1) market: correct.**
  - Wrong: **M04 submitted "J"** (q1's one-letter text; q3, the real message, never decodes in the bag: spec 6.3); **(0, 0) resolved market**: the start cell's side view sees the market over a low wall, which an occupancy-grid ray cast cannot catch.
  - Fixed during the runs: the probe's `/clock` subscription (bag play publishes it best effort), and an empty `vlm_replay_path` launch argument.
- Open: R4 is the existing contract QoS test; R5 gate run on walk B; R6 (NET); the low-wall see-through issue and M04 picking any decoded text need decisions (reported to Anton).

## 2026-11-21 | P6 | AUTO gate status
- By: agent (Claude)
- Changed: none (test run).
- Why: P6 gate, on `3bb70e6` (branch `perception/p6-reporter`).
- Tests: R1 (`test_cell_map.py`, `test_tasks.py`), R2 (`test_cell_trigger.py`), R3 (`test_reporter_node.py`: mission sequence through dry_run scoring, no query in ON_STAIRS, FINISHING submits a weak candidate, hint with a stable id, SECOND_VIEW issued and cancelled, detection-loss alert and recovery), R4 (`test_contract.py`, contract QoS): pass. R7 regression: `colcon test`: 506 tests, 0 failures, 7 skipped (the bag tests, run separately: R5 development runs as logged above).
- Open: **R5 needs walk B and a VLM cache recorded from the reporter's own mosaics; R6 (NET)**. The P6 gate has not passed.
- Cloud spend so far: about US$0.07 of S$13.20 (ledger US$0.063 plus the live replay, which the node does not log).

## 2026-11-21 | P2 | Blind-zone fallback for survivors (task 15)
- By: agent (Claude), asked by Anton
- Changed (branch `perception/p6-reporter`, the top of the P2-P6 stack, because it reuses the P6 grid ray cast and map QoS):
  - `core/fusion.py`: survivors with no lidar cluster are placed on the first map wall along their bearing, within the box-bottom floor bound (spec 9.4 as built); `Located.blind_zone`.
  - `core/frames.py`: `first_occupied` (distance to the first occupied grid cell); `view_is_open` uses it.
  - `nodes/lidar_fusion_node.py`: subscribes to `/map`, looks up `map -> arena`, counts `blind_zone` in the stats line. `internal_qos.MAP` (moved from the reporter).
  - `config/perception.yaml`: `map_topic`, `blind_zone_classes` [survivor], `blind_zone_max_range_m` 1.2, `blind_zone_range_margin_m` 0.15, `blind_zone_wall_backoff_m` 0.1, `map_occupied_threshold` 50.
  - Spec 9.4 and 9.5; P2 plan task 15.
- Why: the right-camera p1 on walk A (0.35 m away, low on the cell's wall) was detected 30 times but never positioned. Measured on the walk A start stop: the Livox's lowest beam is near horizontal to the sides (-2 to +8 deg), so the side cameras get no points on anything low and near. Tested before adding it:
  - The box-bottom floor hit alone puts p1 in the wrong cell: the box is cut off by the image bottom, so the bound is 0.82 m against a true 0.35 m and lands past the wall in (2, 1). Rejected.
  - Placing it in the robot's current cell (Anton's first idea) would be right here but wrong when the robot stands near a cell edge facing a neighbour's wall, so the map wall is used instead.
  - The height check must use the wall range: at the floor bound a person's computed top height is higher.
- Tests:
  - `test_fusion.py` (5 new: placed on the wall and backed off; no wall within the bound or no map; not used beyond the range or with lidar points; person behind a wall gets no position; a tall box on the wall is rejected), `test_hints.py` (`first_occupied`): pass.
  - Walk A replay, H2/H3 (development run): p1@right at 55-65 s now FOUND in (1, 1) (track at (1.55, 0.68), true (1.5, 0.8)); before, missed. The fallback placed 40 detections, all right camera, all valid, all in (1, 1) with the margin bias. H3: no new false track. The H2/H3 results are otherwise unchanged (p1, p2 at 30.5 s and p1 at 42 s are not detected by the COCO model).
  - `colcon test`: 512 tests, 0 failures, 7 skipped (bag and NET tests).
- Open:
  - The fallback relies on the margin bias: p1's map wall is 0.1-0.13 m past the arena cell boundary on walk A, so the placed points land 0.0-0.04 m past it. Check on walk B.
  - Tuned on one print; walk B needs low prints on side walls, each with its distance in `in_view`.

## 2026-11-21 | P2-P6 | Stress test on all usable bags; fixes
- By: agent (Claude), asked by Anton
- Changed (branch `perception/p6-reporter`):
  - `core/frames.py`: `make_grid` holds a map as one int8 array and drops maps over `map_max_cells`; reporter and lidar_fusion use it (`map_max_cells` 4,000,000).
  - `core/qr_text.py` `is_message`, `core/tasks.py` `QrTally`: only texts that read as messages answer M04 (`qr_message_min_words` 3).
  - `nodes/reporter_node.py`: alert for a camera with no detections within `detections_startup_s` (20) of start.
  - `nodes/scene_query_node.py`: stats line per backend (successes, failures by cause, cloud tokens and estimated cost, total since start); failure warnings throttled per backend; prices as parameters.
  - `nodes/_spin.py`: a second Ctrl-C no longer interrupts node cleanup.
  - Spec 6.4, 6.5, 9.4, 11.2. Tests: `test_hints.py`, `test_tasks.py`, `test_qr_text.py`, `test_reporter_node.py`.
- Why: a stress harness (scratch, not committed) ran every bag with sensor data through all six nodes (dry_run, VLM disabled, replay or live Gemini), sampling CPU and memory per node and scanning the launch log:
  - walk A full (191 s, including the SLAM failure after 76.6 s), at 1x and 2x, replay and live; `walk_cells_provisional_20261117` (no odometry, uncalibrated side cameras, a fall); `lite3_20261111_113754` (front camera only, no `/livox/points`); `p2_overlay_2026-11-20` (still, no odometry); `p2_calib_left_2026-11-20_2` (checkerboard, one camera).
  - No node crashed on any bag. With sane poses, memory was flat (reporter about 113 MB, lidar_fusion about 100 MB). At 2x the detector saturated (147% CPU) and frames were dropped, as designed.
  - **Found and fixed:**
    - After walk A's SLAM failure the map grows to 6084 x 29490 (179 M cells). The reporter copied it into a Python list: 3.07 GB peak (live run). lidar_fusion peaked at 690 MB. Now peaks of 605 and 656 MB, which is the deserialised message itself.
    - M04 submitted the stray codes "J" (walk A) and "I" (17 Nov arena); now it submits "My friend is in the market." on walk A, nothing on the 17 Nov bag, and the full sentence on the 11 Nov bag.
    - A camera that never starts (the 11 Nov bag has no side cameras) raised no alert.
    - With the course server unreachable, its throttled warnings hid every cloud failure; the cloud spend of live runs was not recorded anywhere.
    - Shutdown tracebacks (KeyboardInterrupt in `destroy_node`) on every run.
  - **Found, not fixed (decisions for Anton):**
    - **Pose jump:** after the SLAM failure the pose runs up to 100 m away. The reporter queried about 50 cells such as (-99, 16) within seconds (live: 30 cloud requests dropped by the queue), and M03 submitted a survivor at (-96.9, 15.3).
    - **Neighbour scene:** at 2x, live, cell (1, 1)'s query used the left and right views, the left one looks into the market cell, and M05 submitted (1, 1) market (wrong); at 1x the same cell resolved none. One query was enough to submit.
- Tests: `colcon test`: 516 tests, 0 failures, 7 skipped (bag and NET tests). Verification re-runs: walk A full live, the 17 Nov and 11 Nov bags: 0 tracebacks, results as above.
- Open: the two decisions above. Cloud spend of the stress runs: about US$0.03 (US$0.0154 for the last full live run, from the new stats line); total development spend about US$0.10 of S$13.20.

## 2026-11-21 | P6 | Pose-jump guard; scenes need two queries
- By: agent (Claude); approved by Anton
- Changed (branch `perception/p6-reporter`):
  - `core/pose_guard.py` (new): untrusted pose on a step of at least `pose_jump_min_m` (0.4) faster than `pose_max_speed_mps` (2.0), trusted again after `pose_hold_s` (10) without another. The reporter then drops the pass in progress (`CellTrigger.abandon`), sends no queries, survivor votes or hints, and alerts on both changes.
  - `core/cell_map.py`: `scene_min_requests` (2) different queries before a scene resolves; `leading()` and `scene_cells(finishing)`, which `core/tasks.py` uses at FINISHING.
  - Spec 10.1 and 10.4. Tests: `test_pose_guard.py` (new), `test_cell_map.py`, `test_cell_trigger.py`, `test_reporter_node.py` (one pass submits only at FINISHING; pose jump pauses queries and resumes). The rig keeps `scene_min_requests` 1 for the tests of other behaviour.
- Why: the two decisions from the stress test, with Anton's approval. Pose speeds measured on walk A: walking peaks at 1.4 m/s (99th percentile 0.9); the SLAM failure starts at 76.5 s with 2.8 m/s and reaches above 15 m/s.
- Tests:
  - `colcon test`: 524 tests, 0 failures, 7 skipped (bag and NET tests).
  - Live Gemini on walk A (development runs):
    - Full bag: queries 51 down to 5; the guard fired at 76.6 s and held to the end; no submission from the runaway (before: M03 at (-96.9, 15.3)). US$0.0026.
    - To 76.6 s at 1x and at 2x: no wrong submission; M05 (0, 1) market at FINISHING (before, at 2x: (1, 1) market).
    - Full bag, remaining case: (1, 1) was queried on two passes, and both mosaics looked into the market over the low wall (left and right views, then the front view), so it resolved market and M05 was briefly (1, 1); FINISHING corrected it to (0, 1). Two leaky views can still agree.
  - Cost of the change: on walk A most cells got one query, so submissions now come at FINISHING unless the robot passes again or answers a SECOND_VIEW request.
- Open: the low-wall leak remains possible when two passes look the same way; next step is a prompt that judges only the cell the camera stands in (needs V3-style runs). Cloud spend of these runs: US$0.0058.

## 2026-11-21 | P6 | Provisional submissions; run deadline flush
- By: Claude (Anton approved strategies 1 and 2, 2026-11-21)
- Changed: `core/tasks.py` (confirmed and provisional candidates, preferred candidate, replacement rules), `nodes/reporter_node.py` (`provisional_submissions`, `run_deadline_s`, final-submission floor kept after FINISHING or the deadline, kind in the submit log), `lite3_perception_interfaces/msg/TaskSubmission.msg` (`bool provisional`, diagnostics only), `mission_replay.py`, `test_bag_mission.py`, `config/perception.yaml`, spec 4, 10.4, 11.3, 11.4 and the P6 gate table.
- Why: nobody can yet confirm that FINISHING arrives in time or that submissions count after the final cell (`docs/SPEC.md` section 10), so one-query scenes could be lost behind the two-query rule. Only the latest valid submission counts and a wrong one scores the same as none, so one-query (provisional) candidates are now submitted during the run and a confirmed one replaces them. The comparison between kinds is symmetric: a provisional candidate is preferred only when it leads the best confirmed one by `overwrite_margin`. A first draft in which a provisional candidate never replaced a confirmed one was rejected: on the walk A full bag (g1, 2026-11-21) two queries of (1, 1) both saw the market over the low wall, and only the survivor votes (5 against 4, one query) put M05 in (0, 1). The run deadline (300 s after the mission leaves UNKNOWN or PAUSED) runs the final submissions if FINISHING never comes.
- Gate change (owner approval, Anton 2026-11-21, with strategy 1): P6 R5 "zero wrong submissions at any time" became "no wrong confirmed submission at any time; a wrong provisional one passes only if a later submission replaces it"; the last submission per task must still be right (now also checked explicitly).
- Tests: `colcon test --packages-select lite3_perception`: 530 tests, 0 failures, 7 skipped (bag and network). New: 5 in `test_tasks.py`, 2 in `test_reporter_node.py` (provisional submission before FINISHING; deadline flush without FINISHING, and no clock before the mission starts). Live Gemini walk A replays with no FINISHING sent: full bag, M05 (0, 1) market at 78.9 s (provisional, correct) and M04 "My friend is in the market." at 85.5 s, no wrong submission; 2x to 76.6 s, M05 (0, 1) market at 76.6 s (provisional, correct), M04 not yet decoded by then. 0 tracebacks. Cloud spend US$0.004.
- Open: `run_deadline_s` 300 is UNVERIFIED (run is about 6 min including the drone launch, tentative; when the run clock starts relative to the drone launch is unknown). The deadline flush has unit and node tests only; walk A is shorter than 300 s.

## 2026-11-21 | P6 | Run deadline confirmed and tested on walk A; cell-only prompt trial
- By: Claude (Anton)
- Changed: spec 11.4 (deadline and clock start), `tools/vlm_eval.py` (`--prompts`, for prompt comparisons).
- Why: Anton confirmed 300 s, with the clock starting when the robot is switched to autonomous mode in the start cell; a mission start signal from mission_nav is being discussed with Luke (contract change). Until then the first mission state outside UNKNOWN and PAUSED starts the clock. The prompt trial tests a prompt that judges only the robot's own cell, against the low-wall leak.
- Tests: walk A, live Gemini, no FINISHING, `run_deadline_s` 60 (config copy): "run deadline (60 s): final submissions" at 60 s of bag time (sim clock, started before the bag's first /clock); nothing was due then; M05 (0, 1) market at 77.9 s (provisional) and M04 at 85.5 s, both right; 0 tracebacks. Prompt trial (`vlm_eval.py`, gemini-3.1-flash-lite, grid, 11 walk A stops; results in `~/perception_logs/2026-11-21_P4_vlm/prompt_cell_only/`): current prompt scene 8/11, objects 5/11, printed person 8/11; (1, 1) called market at 3 of 4 stops; (0, 1) market 3 of 3. Cell-only prompt (2 repeats) scene 15/22, objects 17/22, printed person 20/22; (1, 1) market 3 of 8 (the 69 s view sees the market across open floor with no wall between); (0, 1) market only 2 of 6 (at 86 s the market stands right in front of the camera; at 114 s it is barely in frame). Cloud spend US$0.019.
- Open: the cell-only prompt is not adopted: it trades leaks for missed scenes. Its printed person and object answers are much better (the current prompt reports a person in empty cells).

## 2026-11-21 | P6 | Cell-only prompt, version 2 (distance)
- By: Claude (Anton)
- Changed: none in the code; prompt and results in `~/perception_logs/2026-11-21_P4_vlm/prompt_cell_only/` (`prompts_v2.yaml`, `v2_prompt/`).
- Why: version 1 missed the real market; version 2 judges the robot's own cell by distance (about half a metre around the cameras; close props count even when cut off; far props count for another cell with or without a wall).
- Tests: `vlm_eval.py`, gemini-3.1-flash-lite, grid, 11 walk A stops, 2 repeats: scene 15/22, objects 19/22, printed person 18/22; (1, 1) called market 2 of 8 (both at 69 s, which still says the market is inside the cell); real market (0, 1) found only 1 of 6 (worse than version 1, 2 of 6; current prompt 3 of 3). Cloud spend US$0.013.
- Open: wording does not let the model place props in cells: it errs both ways on the same views. Not adopted; the current prompt stays.

## 2026-11-21 | P6 | Open-view check: TF fallback; only the queried cell's walls close a view
- By: Claude (Anton approved investigating the open-view check)
- Changed: `core/frames.py` (`cell_exit_distance`), `nodes/reporter_node.py` (`_view_open` uses the queried cell and `_lookup_near`), `config/perception.yaml` (`wall_beyond_cell_m` 0.1, `view_tf_tolerance_s` 0.3), spec 10.2.
- Why: on walk A both (1, 1) views that reached the VLM showed the market in (0, 1). Request mosaics saved from VLM-free replays showed two causes. (1) The side camera frames are stamped about at bag time, while `odom -> base_link` comes at about 10 Hz with stamps 0.02-0.26 s behind; a centre query fires at once, so the TF lookup at the frame stamp failed (ExtrapolationException) and `_view_open` silently kept the view (3 views in one replay; which views slipped through changed from run to run). (2) Request 4's front view: no wall between (1, 1) and (0, 1) there; the ray's first hit within 0.8 m was the market stand itself, so the view counted as closed. Now a lookup falls back to the newest transform if it is at most 0.3 s older (else a log line), and a hit closes a view only within the queried cell's boundary + 0.1 m.
- Tests: `colcon test --packages-select lite3_perception`: 532 tests, 0 failures, 7 skipped; new `test_cell_exit_distance`. VLM-free walk A replay to 80 s, before and after: before, (1, 1) request 3 kept a side view after a failed lookup and request 4 sent the front view of the market; after, no skipped check, (1, 1) request 3 sends only its right wall (no market), its second query has no usable view and is not sent; (0, 1) still sends the market (front) and its wall (right).
- Open: walls 0.35-0.5 m tall are about camera height, so cameras see over walls the 2D map treats as closing (walk A (0, 0) left view shows the market sign over the wall). Needs 3D (lidar points or wall heights) if it matters on walk B. No live VLM run of the change (not needed: the leaking views are no longer sent).

## 2026-11-23 | P6 | Side-camera loss fallback: driver supervisor, front fallback rates, lost camera's side
- By: Claude (Anton asked for options 1, 3 and 4 of the fallback discussion, 2026-11-23)
- Changed (branch `perception/p6-reporter`):
  - Option 1: `core/camera_supervision.py`, `nodes/side_camera_supervisor_node.py`, `config/side_camera_supervisor.yaml` (new); `launch/side_cameras.launch.py` runs the supervisor by default, `supervise:=false` launches the drivers directly; `setup.py`. Spec 5.
  - Option 3: `core/camera_health.py` (new); `nodes/detector_node.py`, `nodes/qr_reader_node.py`, `config/perception.yaml` (`fallback_*`, `camera_lost_s`, `camera_startup_s`). Spec 6.1, 6.3.
  - Option 4: `core/frames.py` (`blind_point`, `point_in_view`), `core/hints.py` (`blind_view` kind and priority), `nodes/reporter_node.py`, `config/perception.yaml` (`blind_view_*`). Spec 10.7.
  - Spec 3 and 15 (P6 gate rows added), `PLAN_P6_PERCEPTION.md` (tasks 11-13, R8-R10, R10 procedure).
- Why: the side-camera connection is spotty, probably a USB re-enumeration under gait vibration (UNVERIFIED); in the container a re-enumerated camera leaves a dead node. The pipeline already degraded per camera, but nothing recovered a driver, used the freed compute, or recovered the lost coverage.
  - The supervisor watches `camera_info` (published 1:1 with images: 4451 each in `p2_overlay_2026-11-20`) instead of the 1.8 MB images, so watching costs nothing. A launch `respawn` was rejected: `v4l2_camera` 0.6.2 logs "Error dequeueing buffer" and keeps running when capture fails (from its library strings), so it would never exit.
  - Fallback rates: each node judges from its own image arrivals, so no new topic and no dependency on the supervisor (bags work the same). Provisional values: detector front 13/16 Hz with one/two sides lost (the total frame rate stays the same), front scan 3/5 Hz.
  - Lost camera's side: SECOND_VIEW with a `point`, an existing contract field, so no contract change. Rejected: a camera-status topic for mission_nav (a contract change, close to the freeze; still possible if the requests are not enough).
- Tests: per task: `test_camera_supervision.py` 7 and `test_side_camera_supervisor_node.py` 6 passed, `test_side_cameras_launch.py` 22 passed; `test_camera_health.py` 4 passed, `test_qr_reader_node.py` 7 passed, `test_detector_node.py` (launch_test) 4 cases + exit codes passed; `test_frames.py`, `test_hints.py`, `test_reporter_node.py` 42 passed (14 in the reporter). Full suite (`colcon test --packages-select lite3_perception`, `ROS_DOMAIN_ID` 77, localhost only): 559 tests, 1 failure (pep257 D401 in a new test docstring, fixed; `ament_pep257` and `ament_flake8` on the package then report no problems), 7 skipped (bag and network tests, as before).
- Test changes, approved by Anton (2026-11-23): `test_side_cameras_launch.py::test_launch_file_creates_two_v4l2_camera_nodes` (P1 G5) now passes `supervise:=false`, checks unchanged; the two existing instances in `test_detector_node.py` run with `fallback_camera: ""` (the test sends no right-camera frames), pass criteria unchanged.
- Open: R10 (HUMAN, robot standing) not run. UNVERIFIED: the driver's live behaviour on a USB loss; whether a replugged camera works in the container without a restart; whether mission_nav turns towards a SECOND_VIEW `point` (ask Luke); fallback rates on the NUC's CPU. Rebasing this branch onto `main` conflicts in this file at the first of 64 commits (aborted, not resolved); Anton decides how to bring the branch up to date.

## 2026-11-24 | P2-P8 | Bags of 23 Nov imported; walk A SLAM failure measured
- By: Claude (asked by Anton)
- Changed: none in the code. Bags extracted to `bags/walk_cells_{A,B,HAZARDS}_2026-11-23/` (outside git); HAZARDS had no `metadata.yaml` and was reindexed. Pose analysis in `docs/perception/logs/2026-11-23_session/slam_analysis_{A,B}.txt`.
- Why: walk A's SLAM failed mid-walk; this measures where, to decide what A is still good for. The arenas used on 23 Nov did not match the layouts in `RECORDING_DAY_2026-11-23.md`; Anton is supplying truth sheets for the actual layouts.
- Findings:
  - **walk B** (253.0 s): no pose step at the reporter guard's thresholds (0.4 m faster than 2 m/s), no `map -> odom` step over 0.2 m or 11 deg, the whole bag.
  - **walk A** (296.4 s): poses valid **0-92.3 s** (31 %). At 92.4 s, with the robot nearly still (video frames 91.8 and 94.0 s show the same view), `odom -> base_link` steps about 0.4 m sideways and 0.35 m down within 0.2 s; its height then drifts to -0.6 m by 109 s and -0.85 m by 163 s (walk B stays within +-0.13 m). `tools/bag_video.py`'s guard (over 0.25 m per 0.1 s) marks the pose lost at 92.5 s. 92.4-175.9 s is degraded: horizontal track smooth but offset by about 0.4 m, so not for truth positions or cell assignment. From 175.9 s the robot walks and FAST-LIO overestimates the motion (5.6 m against 1.75 m of leg odometry by 182 s); first guard-level jump at 177.48 s; 180-229 s the pose sits about 4-8 m off; from 230 s it runs away (thousands of metres, map grows to 34054 x 8393 cells). First analysis (same day) checked only horizontal steps at the reporter guard's thresholds and gave 0-175.9 s; corrected after the video tool flagged 92.5 s. Use `truth_from_csv.py --pose-valid 0 92.3`.
  - **walk A zip is damaged:** CRC-32 mismatch on the `.db3` (same SHA-256 on D: and on a local copy, so in the archive itself). Extracted ignoring the CRC: full size, SQLite `integrity_check` ok, per-topic counts equal `metadata.yaml`, all 226689 messages deserialize, all JPEGs decode, no non-finite or non-unit `/tf` values. The damaged bytes are not located; 3 front JPEGs give libjpeg "premature end of data segment" (B: 0). Extracted `.db3` SHA-256 `2cfe13bc30fdf547461397d639fc0793072cb1f93cac976b71cf484a1ddc4802`, to compare with the NUC or workstation copy.
  - Annotation videos (left | front | right, bag time, clock, arena pose and cell; `tools/bag_video.py`, 10 fps, defaults): `bags/walk_cells_{A,B,HAZARDS}_2026-11-23.mp4`. A shows "POSE LOST" from 92.5 s; HAZARDS has no `/tf`, so no pose.
  - All three bags record both `map -> arena` (static) and the six camera topics; sides at about 10 Hz through `/bag/cam_*`.
- Tests: none (data analysis).
- Open: truth sheets for the actual layouts; whether walk B's actual layout covers every gate's requirements (segments, prints, QR sizes, people stops, features) is unknown until then. A clean walk A copy from the source machine, if it still exists.

## 2026-11-24 | P2-P6 | Walk A (23 Nov) truth; CSV grid offset; referable hazards and objects
- By: Claude (Anton filled items.csv and stops.csv)
- Changed (branch `perception/p6-reporter`, `270ab9b`):
  - `core/truth.py`: `shift_rows()` moves CSV rows from an annotator's grid into arena; object and hazard rows also become `scene_items` with ids, so `in_view` can name them (they still add their label to the cell).
  - `tools/truth_from_csv.py`: `--cell-offset I J`, applied to items, stops and tasks; recorded in the truth's `notes`.
  - `docs/perception/truth/walk_cells_A_2026-11-23/`: items, stops, tasks, README, generated `truth.yaml` (`--pose-valid 0 92.3 --cell-offset 0 1`).
- Why: the 23 Nov arenas differ from the plan; Anton's map puts (0, 0) bottom-left and the start in his (0, 1), so arena = CSV - (0, 1). CSVs kept in his grid so he can read them against his map. Edits to his CSVs (each needed for conversion or from evidence):
  - stops 26.9, 40.7, 52 s: cell (1, 1) -> (2, 1). SLAM (valid window) puts them at arena (1.98, 0.02), cell (2, 0) = his (2, 1); the video agrees (slots `o1` ahead at the start, stairs beside the robot at 30 s, `o1` in the next cell when facing back at 56 s).
  - stops 233 and 256 s: cell ranges "1-0" and "3-4" -> the first cell, the crossing in `notes`.
  - `o3`: kind terrain -> curtain (its note said curtain). `o5`: y_m 2.04 added (x was its cell centre). `s4`: scene cleaning -> cleaning_room. `start_pos`, `end_pos` rows (no kind) moved to the README.
  - `tasks.csv` from items: M02 high_voltage in his (0, 0); M03 kitchen (0, 0); M04 "My friend is in the market."; M05 (4, 0) cleaning_room. No M01 row (no `medical_kit` in items).
- Tests: `test_truth.py` 19 passed (2 new); flake8 and pep257 clean. Converter: SLAM at the two checked stops matches the annotated cells; 0 consistency checks.
- Curtain `o3`: Anton confirmed it hangs between his (3, 1) and (3, 2), as annotated (`+y` of (3, 1)); my reading of the 235-240 s frames, which suggested (3, 0)-(3, 1), was wrong.
- Open (asked Anton): M05 answer (q1 names the market, which has no survivor); M01 and objects (no object rows, so V3 object accuracy cannot be scored on A).

## 2026-11-24 | P2-P6 | Walk A (23 Nov) SLAM failure: IMU starvation
- By: Claude
- Changed: none (analysis of the bag and `docs/perception/logs/2026-11-23_session/`).
- Why: to know whether the walk or the system caused the failure, for future recordings and runs.
- Findings: `/livox/imu` rate in the walk A bag per 10 s: about 196 Hz to 70 s, 116 Hz at 80 s, 87-118 Hz at 90-130 s, 49 Hz at 160 s, 18 Hz at 170-180 s. Gaps of 693 and 648 ms at 90.9 and 91.7 s just before the first SLAM step (92.4 s); `/imu/data` and `/leg_odom` (a different device) have the same gaps, so delivery stalled on the NUC, not in one sensor. Walk B: about 191 Hz average, 3 gaps over 150 ms in the whole bag. The live rate check before walk A (`check_rates_A.txt`) already showed 475 ms gaps on `/leg_odom` and `/livox/imu` (walk B's check: under 50 ms). NUC CPU stayed about 45% idle with load average about 10.5 through both failure times (`top_walk_A.txt`), so not plain CPU saturation. Cause UNVERIFIED: the bag's receive times include the recorder, but the matching live check points to the NUC (VM scheduling, network or DDS).
- Tests: none.
- Open: tell Luke (SLAM is mission_nav's): FAST-LIO diverged when its IMU input thinned out, not obviously from the walking. A check of IMU rate and gaps before each run would catch it (`tools/topic_rate.py`).

## 2026-11-24 | P2-P3 | Walk A (23 Nov) bag tests, first development run
- By: Claude
- Changed: none in the code. Logs: `~/perception_logs/2026-11-24_A/` (replay cache, launch log, `truth_tests.txt`; commit `270ab9b`).
- Why: first runs on the new tuning bag (layout A, not gate runs; spec 15).
- Tests (`ROS_DOMAIN_ID` 77, localhost only, `pose_valid_s` [0, 92.3]):
  - H2 `test_bag_cells.py`: FAIL. Only p1@right (76-82 s, true arena (0, -1)) is inside the valid window, and it has no track. `tools/detect_bag.py` at score 0.05: p1 is detected as `survivor` in every sampled frame of the stop at the same box (about x 171-251, y 278-395 of 1280 x 720), score 0.10-0.27, below `score_threshold` 0.35. The right-camera detections at 72-73 s are the helper standing in the arena, correctly rejected (top too high). Coverage minimums (6 prints, 4 cells) cannot be met by A: 2 prints in the layout, 1 in the valid window.
  - Q3 `test_bag_qr.py`: q1 (10 cm) decodes 18 times at the centre stop (right) and 12 times 0.5 m off centre (left); 49 decodes in the bag, no wrong text. FAIL only on coverage: layout A has no 15 cm code. Q5: 1.9% of one core (pass).
  - H3 `test_bag_people.py`: FAIL, no people stops in walk A.
- Open: the print recall of the COCO model (same as the 20 Nov misses): P8 fine-tuning or a lower survivor threshold (decision for Anton). G3, P1 rates and R5 on walk A not run yet.

## 2026-11-24 | P2 | People sweep tool; walk A (23 Nov) run
- By: Claude (Anton asked for it)
- Changed (`138bef5`): `core/bag_eval.py` (`people_sweep`, `SweepTrack`), `tools/people_sweep.py` (new), `test/test_bag_eval.py` (2 tests).
- Why: people walked past the arena throughout walk A, too often to annotate as people stops. The sweep turns it round: prints are few and their positions known, so every survivor track the reporter would vote with (most detections valid, at least one position) must lie within `--match-m` (0.5 m) of a print, or in its cell if the print has no xy. The rest are candidates; the owner labels them (person, print, other) from one image each instead of annotating timings. Labelled persons can become people stops for `test_bag_people.py` (H3), unchanged.
- Tests: `colcon test --packages-select lite3_perception` (domain 77, localhost only): 559 tests, 0 failures, 7 skipped (bag and network tests); flake8 and pep257 clean.
- Walk A, 0-92.3 s (`~/perception_logs/2026-11-24_A/sweep/`): 32 persistent survivor tracks, 6 accepted, 11 valid but never positioned (cannot vote). Matched: front#11 (66-70 s) and front#17 (70.5 s) to p1, at (0.21, -1.48) against true (0.25, -1.52). Candidates, all real people on my reading (Anton to label): c1 front 11.5 s (background person, placed on a wall at 1.7 m, 1 detection); c2 front 60-62 s and c3 front 63.4 s (a helper's legs, box cut off by the image top, start cell); c4 left 89-91 s (a person seated outside the arena behind the low wall, placed at the wall 0.64 m away).
- Open: Anton's labels. If they are people, walk A shows 4 accepted people in 92 s (2 in the start cell (0, 0), 1 in (2, 0), 1 in (1, -1)): the height check fails on boxes cut off by the image top and on people seated behind low walls.

## 2026-11-24 | P2 | Walk A (23 Nov) people stops from the sweep; H3 development run
- By: Claude (Anton labelled the candidates)
- Changed: `docs/perception/truth/walk_cells_A_2026-11-23/`: `people_sweep/candidates.csv` (labels), `stops.csv` (4 `people` stops: track span +-0.5 s, the robot's cell from SLAM in Anton's grid, the seeing camera, no prints in view), regenerated `truth.yaml` (19 stops, 0 checks).
- Why: Anton labelled c1-c4 all `person`. As people stops they feed `test_bag_people.py` (H3) unchanged. At 62.9-64 s p1 is also in the front image (top left of `c3.jpg`); not added to `in_view`, since its distance was not measured.
- Tests: H3 on walk A (cached replay, development run): FAIL, 6 false tracks over the 4 stops: front#1 (11 s, 1.70 m, cell (2, 0)), front#7 (60-62 s, legs cut off by the image top, (0, 0)), front#9 (63 s, (0, 0)), left#52 (89-91 s, seated behind the low wall, (1, -1)), and right#25 and right#27 (89-91 s, valid most of the time but never at a usable position; H3 counts any valid track, the sweep only positioned ones). No missed or unchecked prints.
- Open: height-check changes for boxes cut off at the image top and for people seated behind low walls, to be proposed to Anton and tested on these stops (tuning on A).

## 2026-11-24 | P2 | Height check: boxes cut off by the image top; walls 0.55 m
- By: Claude (Anton approved the top-edge fix and gave the wall height)
- Changed (`4139803`): `core/fusion.py` (`survivor_top_edge_px`), `core/geometry.py` (`REJECT_TOP_CUT_OFF`), `nodes/lidar_fusion_node.py`, `config/perception.yaml` (`survivor_top_edge_px` 8), `test/test_fusion.py` (1 test); spec 9.3 step 5, wall height in spec 9.3, 10.2, 15, 16 and `PLAN_P2_PERCEPTION.md`. Shared `docs/SPEC.md` (arena section) edited at Anton's request, not committed (needs Anton with `ALLOW_SHARED=1`).
- Why: on walk A the people sweep's c1-c3 are boxes cut off by the image top; the height check measured only the visible part (legs: 0.36-0.54 m, under the 0.6 m limit). A box whose top is within 8 px of the image top now has an unknown height and is rejected. Walls are 0.55 m tall (Anton, 2026-11-24; were 0.35-0.5 m), above the side cameras (about 0.43 m, replay records).
- Tests: `colcon test --packages-select lite3_perception` (domain 77, localhost only): 560 tests, 0 failures, 7 skipped. Walk A fresh replay (`~/perception_logs/2026-11-24_A_topedge/`, development run):
  - Sweep 0-92.3 s: accepted tracks 6 -> 2 (p1 front#11, and c4 left#52); c1-c3 rejected as cut off.
  - H3: false tracks 6 -> 3 (left#52 seated behind the wall; right#19 and right#22 at 89-91 s, valid but never at a usable position). Still FAIL.
  - H2: unchanged (p1@right at 76 s missed: detector score, not the height check).
  - Cost: valid p1 detections (all front) 44 -> 23; at 0.35-0.6 m p1's own box runs off the front image's top. 62 positioned detections rejected as cut off in 0-92.3 s, 21 of them p1. p1's track stays accepted and matched.
- Open (for Anton): keep the rule as is, or narrow it. In the competition no person stands inside the arena, and 0.55 m walls above camera height hide the legs of people outside, so the legs case may be rarer than on walk A, while close prints lose votes. Check on walk B. Luke's slice band (`slice.yaml` `max_height` 0.30, "below the lowest wall top, 0.35 m") still lies below 0.55 m; its comment is his to update.

## 2026-11-24 | P2-P6 | Own missions for walks A and B; walk B truth; side-camera mount fits disagree between bags
- By: Claude (Anton: missions per bag, B tables, "mounts changed, about 10 deg down")
- Changed (`df7c2eb`): `docs/perception/truth/walk_cells_{A,B}_2026-11-23/` (`tasks.csv`, `competition.yaml` per bag, B CSV fixes and `truth.yaml`, READMEs); `mission_replay.py` (`competition_path`), `test_bag_mission.py` (`LITE3_COMPETITION`, optional, default installed); `tools/overlay.py` (reads `/bag/cam_*` throttled side images).
- Why, missions: the booklet tasks have no answer in these arenas. One task per theme, answers chosen from the tables and the video:
  - A: M01 hand_tools, workshop (his (0, 2), tool bench at 119/140 s; A has no clinic); M02 high_voltage, kitchen (0, 0); M03 kitchen (0, 0), p1; M04 "My friend is in the market."; M05 `scene_type: any`, p2, cleaning room (4, 0).
  - B: M01 medical_kit, clinic (0, 2) ("MEDICAL" cart, 118/123 s); M02 radioactive, clinic (0, 2); M03 kitchen (3, 2), p2; M04 the same message; M05 `any`, p1, workshop (0, 1).
  - M05 uses `any`: q1 names the market in both layouts and neither market has a survivor, so `from_qr` has no answer; `from_qr` stays untested on these bags. Object labels are my reading of the video (no object rows in the tables).
- B CSV fixes: `start_pos`/`end_pos` rows to README; stops with only a mission_state got kinds (169 s terrain; 195 s curtain and terrain, `PUSHING_CURTAIN` only, one state per stop, cell (2, 0) from the stops either side; 215 s stairs, (4, 1)); typo "scene_passl"; `hazard` dropped from stop kinds (not a stop kind; signs stay in `in_view`); 135 s cameras + right; 226 s cell (4, 2) -> (4, 1) from SLAM (4.46, 1.30). B needs no grid offset; SLAM agrees with every other annotated cell.
- Mount fits (`overlay.py --fit`, rotation only, xyz kept, started from the old rpy with pitch +10 deg; also from the old rpy for A left):
  | bag (time UTC) | left rpy | right rpy |
  |---|---|---|
  | old file (20 Nov) | -0.25, -0.50, 88.75 | 1.75, -4.25, -90.50 |
  | A (15:46) | -3.5, -0.75, 83.25 (old start: -0.5, -1.5, 84.75) | -1.5, -2.25, -92.5 |
  | B (16:18) | 0.0, 7.25, 88.75 | 10.0, 7.25, -95.75 |
  | HAZARDS (16:25) | 3.25, -1.5, 86.75 | -1.75, 2.0, -88.5 |
  Per-frame fits agree within each bag (B pitch 6.25-8.75 on all frames). Same intrinsics and image size in all three bags. A's fit is visibly better than the old file (posts line up; stair steps); B's lidar sees only the upper wall band on the sides, so its fit rests mostly on the wall-top edge. Only B shows the stated pitch-down. Nothing written to `extrinsics.yaml`.
- Tests: `test_truth.py`, `test_competition.py` 55 passed; flake8 and pep257 clean on the changed files.
- Open: which mounts each bag was recorded with (asked Anton). Replays (G3, H2, H3, R5) wait for the extrinsics; R5 also needs VLM replies for these bags (live Gemini or a `vlm_eval.py` cache).

## 2026-11-24 | P2-P8 | Owner decisions before the development push
- By: Anton (recorded by Claude)
- Changed: none (decisions).
- Decisions:
  - Mounts: the 10 deg pitch-down mount was on the robot for both walks; it moved during the walks. Each walk uses its own fitted calibration for replays (the walks are for testing the navigation stack). The cameras will be mounted more securely for later testing and the challenge, so the final calibration comes from a new recording.
  - Hazard signs: the HAZARDS bag supplies test frames; include unclear views (blurred, partly hidden, oblique, far) to stress the prompt, not only clear ones.
  - P8 labelling: Gemini (cloud VLM) may be used to annotate training and evaluation frames, every label still checked; the whole cloud budget (S$13.20) may be spent, Anton can top up on request. Planned first: a pilot to measure the cost per image.
- Tests: none.
- Open: downloads (training venv with CUDA 12.6 PyTorch, YOLO-World weights, ros-humble-slam-toolbox and ros-humble-pointcloud-to-laserscan) by Anton.

## 2026-11-24 | P2-P8 | Unattended development session (Anton away, decisions logged here)
- By: Claude. Anton's instruction (2026-11-24): finish the remaining development and bag testing before integration on the robot; decide from the spec and the test data, pause only for decisions that need him. Gemini Tier 1 limits (from Anton): 4000 RPM, 4M TPM, 150K RPD for gemini-3.1-flash-lite.
- Per-walk mounts (`2c251fb`): `replay.py` `mount_statics()`/`walk_extrinsics()` replace the bag's recorded side-camera mounts with `extrinsics.yaml` next to the walk's `truth.yaml` (or `LITE3_EXTRINSICS`); both replay paths. Fits from 2026-11-24: A left (-0.5, -1.5, 84.75), right (-1.5, -2.25, -92.5); B left (0, 7.25, 88.75), right (10, 7.25, -95.75). Anton: the 10 deg pitch-down mount was on for both walks and moved; cameras will be fixed more securely, so the robot's `config/calibration/extrinsics.yaml` is unchanged until a new recording.
- Hazard signs (`ef260ed`): `tools/hazard_eval.py`, `core/hazard_score.py`, 25 annotated HAZARDS samples (clear, blur, oblique, edge, far, none; `docs/perception/truth/walk_cells_HAZARDS_2026-11-23/hazard_samples.yaml`), each sent alone and in a three-view grid. Current prompt: single 124/126 required signs, grid 117/126, 0 false alarms in 100 answers; 6 of 9 misses were `chemical` (corrosive pictogram). Prompt now names each pictogram: single 126/126, grid 125/126, 0 false alarms. Walk A scene stops (V3-style, 20 queries each): scene 8/20 vs 7/20 (one answer), objects and printed person equal, hazard answers right 16 vs 15 of 20 but the old prompt's two wrong ones were `chemical` for the kitchen's high_voltage. Adopted. Cost US$0.13.
- Survivor rules (spec 9.3 steps 5-7): top cut off by the image (`4139803`), seen through a gap (`5d8803c`: < 0.35 of box points near the range, >= 30 points, range >= 0.45 m), box bottom above 0.45 m at its range (`45f6324`, the 0.55 m wall top). Walk A (own mounts, 0-92.3 s): only p1 is an accepted survivor track; the seated person is rejected (8-10% of box points near). The bottom-height rule came from walk B's sweep (a head over a panel 0.4 m away), so it was checked on walk A only.
- People sweep counts a track as the reporter votes (any valid, positioned detection; `793e476`): with the majority rule p1's track dropped out at exactly 21 valid of 42.
- Walk B baseline (COCO model, `b42224f`, B mounts): H2 3/8 print sightings found (p1 never; p2 3 of 5); Q3 q1 decoded at every centre stop, no wrong text, fails only on coverage (no 15 cm code in B); H3 with the sweep's people stops (labelled by Claude, to confirm): FAIL, 3 valid tracks: the head over the panel (2 tracks, 0.39-0.41 m) and a far person placed on a wall at 1.56 m. Recorded as the held-out result before the bottom-height rule.
- P8: plan `PLAN_P8_PERCEPTION.md`; tools `dataset_frames.py`, `gemini_label.py`, `label_review.py`, `p8_dataset_yaml.py`, `eval_detector.py`, `core/labels.py` (AP50, recall, precision). Dataset `bags/p8_dataset` (outside git): 1821 training frames (A 23 Nov, HAZARDS, A 20 Nov, 17 Nov, 11 Nov, overlay, snapshots), 310 walk B frames for evaluation. Labeller: pilot of 50 images; gemini-3.1-flash-lite at US$0.00043 per image boxed hazard triangles as QR codes and a stage outside the arena as terrain; a tighter prompt removed most of it; gemini-3.5-flash (US$1.50/9.00 per M tokens, about US$0.0026 per image) was slightly better. Decision: flash-lite for training labels, 3.5-flash for the walk B evaluation labels. Review: every walk B image with a survivor or QR box and every unboxed B image in the print and QR stops (no missed print found; a few tiny far survivor boxes left as Gemini gave them); training survivor boxes spot-checked on the 17 Nov bag (prints boxed well, no real people on the sample). Terrain, stairs and curtain labels are spot-checked only.
- Compute fallback (`bd12184`, `1e0b2f2`): `image_relay` node, `perception_workstation.launch.py`, `compute` and `detector_model` launch arguments, `build_commit` check, detector boxes scaled to `camera_info` size (`scale_to_camera`), detection latency in lidar_fusion and qr_reader stats; tests `test_relay_scaling.py` (P7 box scaling), `test_relay_config.py`, `test_latency.py`, `test_bag_compute_fallback.py` (P7 AUTO, bag).
- Hints test (`6e5264d`): replays record `/perception/hints` in the cache; `core/bag_eval.hint_check`; `test_bag_hints.py` (P8): one hint_id per feature, right kind and cells, no hint matching no feature (added criterion, stricter); truth keeps a curtain's wall.
- Cloud spend this session: about US$1.6 so far (ledger `~/perception_logs/vlm_ledger.jsonl`, US$0.05 too low for the 3.5-flash pilot, priced at a guess).
- Open (for Anton): see the open-decisions entry at the end of the session.

## 2026-11-24 | P2-P8 | Open decisions for Anton (from the unattended session)
- By: Claude
- Each needs Anton; nothing below was decided silently.
  1. **Branch.** `perception/p6-reporter` (pushed earlier) is unchanged since `08273f1`. `perception/p6-reporter-rebased` is the same work rebased onto `origin/main` (`f8d9976`: the contract samples), with later commits on it. The rebase used a local union merge for this file (`.git/info/attributes`, not committed) and one fix-up commit removed a duplicated entry. Which to keep and push: Anton.
  2. **H2/H3 track rule.** `bag_eval.persistent_tracks` calls a track valid when most of its detections are valid; the reporter votes per detection (valid and positioned). Tracks with valid but never-positioned detections fail H3 without causing any vote (walk A 88.9 s: three such tracks; the people sweep already counts as the reporter does), and a print track with exactly half its detections cut off by the image top fails H2 while it votes 21 times. Proposed: make the gate tests count as the reporter votes. A gate-test change needs Anton's approval (AGENTS.md 4.4).
  3. **Walk B as held-out.** The survivor bottom-height rule (spec 9.3 step 7) was designed after seeing walk B's sweep (a head over a panel); its threshold comes from the wall height and was checked on walk A only. B's people stops were labelled by Claude (c1-c4, c6 person, c5 other), to be confirmed. Whether B still counts as held out for H3: Anton.
  4. **Q3 coverage.** Q3 needs 10 cm and 15 cm codes at centre stops; walks A and B have 10 cm codes only, so Q3 cannot pass on these bags (both pass otherwise: every centre sighting decodes, no wrong text). Options: a short QR recording with a 15 cm code, or an approved change.
  5. **R5 coverage on walk B.** The robot passed the clinic (0, 2) and workshop (0, 1) about 0.45 m from their centres, so the reporter never queried them (spec 10.1), and no scene cell got the two queries `scene_min_requests` needs: R5's 80% resolved target cannot be met on B, and M01, M02 and M05 of B's mission have no query to come from. A walk that passes near the centres is needed for R5 (mission_nav does this in a real run).
  6. **Missions for A and B** (`competition.yaml`, `tasks.csv` in the truth folders): M01 labels read from the video; M05 uses `scene_type: any` because the QR names the market and neither market has a survivor.
  7. **Shared `docs/SPEC.md`** (walls 0.55 m): edited at Anton's request, stashed during the rebase (`git stash list`: "shared wall height edit"), to be committed by Anton with `ALLOW_SHARED=1`.
  8. **For Luke:** walk A's SLAM failure follows IMU starvation (2026-11-24 entry); his slice comment "below the lowest wall top (0.35 m)" is out of date (walls 0.55 m); whether mission_nav acts on a SECOND_VIEW `point`; mission_nav was built from `main` here only to run the P7 joint test.

## 2026-11-24 | P8 | Fine-tuned detector trained, evaluated and deployed
- By: Claude (unattended session; Anton approved Gemini labelling)
- Changed: `models/lite3_p8_y11n_416_openvino/`, `models/lite3_p8_y11n_416_int8_openvino/`, `tools/models.yaml`, `config/perception.yaml` (`model_path` the P8 model, `class_map: auto`), `config/classes.yaml` (`lite3_p8`), spec 7.
- Training: YOLO11n from COCO weights, imgsz 416, batch 32, degrees 10, early stop at epoch 76 (best 56), 1.7 h on the GTX 980. Validation (last 15% of each training bag): mAP50 survivor 0.906, qr_code 0.598, curtain 0.733, stairs 0.682, uneven_terrain 0.640.
- Held-out walk B (310 frames, Gemini 3.5-flash labels, survivor and QR labels reviewed), our OpenVINO pipeline, score 0.35:
  | model | survivor AP50 (IoU 0.25) | survivor R / P | qr AP50, R | curtain AP50 | stairs AP50, R | terrain AP50 |
  |---|---|---|---|---|---|---|
  | COCO baseline | 0.001 (0.024) | 0.000 / 0.000 (IoU 0.25: 0.069 / 0.049) | none | none | none | none |
  | P8 FP32 | 0.744 (0.855) | 0.638 / 0.787 | 0.995, 1.00 | 0.738 | 0.354, 0.21 | 0.715 |
  | P8 INT8 | 0.738 (0.849) | 0.690 / 0.800 | 0.995, 1.00 | 0.745 | 0.322, 0.19 | 0.713 |
  The COCO model boxes the person inside a print, the labels the whole sheet (IoU about 0.37), so its AP50 is near 0 by convention; at IoU 0.25 it is still far below.
- Gate (P8): evaluation on the held-out set: survivor >= baseline, PASS. INT8 vs FP32: survivor recall +5.2 points and qr_code recall equal: INT8 is not worse, but strictly outside "within 5 points" (it is higher); reported for Anton. Parity (`check_parity.py`, 16 walk B frames, both exports): PASS. Stairs is the weak class (labels spot-checked only).
- Decision: deploy FP32 as the default (survivor recall far above the baseline, and hints need the curtain, stairs and terrain classes); INT8 is the onboard fallback in the compute ladder.
- Open: P1 rates and P8 hints with the new model on walk B (running); inference time on the NUC (P8 inference-time test: same architecture and imgsz as P1, so the dev-machine check applies).

## 2026-11-24 | P2-P8 | Gate status at the end of the unattended session
- By: Claude. Branch `perception/p6-reporter-rebased` at `f07fb6a` (rebased onto `origin/main` `f8d9976`). `colcon test --packages-select lite3_perception lite3_perception_interfaces` (domain 83, localhost only): 653 + 4 tests, 0 failures, 10 skipped (bag and network tests, run separately below). An earlier failure of `test_detector_node.py` (front fallback rate) was CPU starvation by an orphaned detector process from a bag test; killed, 3/3 alone and the full suite pass.
- Bag runs with the deployed P8 model on walk B (held out; B's own mounts for replays; commit `cfdc54f`, tests re-read on `615774d` after a cache-format fix):
  | Gate | Result |
  |---|---|
  | P1 G3 rates (`test_bag_rates.py`) | PASS: front 9.86 Hz (99%), sides 3.00 Hz (100%) |
  | P2 G3 located (`test_bag_located.py`) | PASS: 96% of persistent detections positioned (target 80%) |
  | P2 H1 overlays | REVIEW for Anton: `~/perception_logs/2026-11-24_B_H1_overlays/` (B mounts) |
  | P2 H2 survivor cells | FAIL 6/8 (COCO: 3/8): p1@front 91 s placed in (1, 1) not (0, 1) (print 0.05 m inside its cell, measured 0.2-0.3 m off); p2@left 162 s detected but never positioned |
  | P2 H3 people outside | PASS: no valid track at any people stop (labels to confirm, decision 3) |
  | P3 Q3 QR stops | every centre sighting decodes (96 decodes, no wrong text); FAIL only on coverage, no 15 cm code (decision 4) |
  | P4 V3 cloud | recorded: 64/64 valid, latency median 1.42 s, p95 1.98 s; scene 42/64, hazards 48/64, printed person 49/64 (objects not annotated) |
  | P4 V3 course, P6 R6 | NET, for Anton (RI_network) |
  | P6 R5 mission replay | FAIL on coverage (decision 5): no wrong submission at any time, no query during injected states; M04 right, M03 right (provisional); M01, M02, M05 never submitted (cells never queried); 0/4 scenes resolved |
  | P7 joint launch, compute fallback, box scaling | PASS (`PLAN_P7_PERCEPTION.md`) |
  | P8 evaluation, parity, inference time | PASS: survivor AP50 0.744 vs 0.001; parity both exports; 23.09 vs 23.15 ms per frame |
  | P8 INT8 within 5 points | survivor recall +5.2 points (higher), qr equal: for Anton |
  | P8 hints (`test_bag_hints.py`) | spec criterion PASS: every feature one hint_id, right kind and cells, curtain from both sides; added criterion (no hint matching no feature) FAIL, 17 extra ids (most 1-4 messages; minimum-count proposal for Anton, not tuned on B) |
  | P8 REVIEW debug images | not made yet |
- Walk A (development, P8 model): sweep: only p1 accepted, no people; H2 p1@right 76 s still missed; H3 2 tracks valid but never positioned (decision 2); hints right for every feature in the valid window.
- Cloud spend of the session: about US$2.18 (ledger `~/perception_logs/vlm_spend.jsonl`, US$2.12, plus the 3.5-flash pilot priced low by about US$0.05 and the live R5 run, about US$0.005, logged only in scene_query's stats).

## 2026-11-24 | P2 | Gate change: H2 and H3 count a track as the reporter votes
- By: Claude; approved by Anton (2026-11-24, option A of open decision 2)
- Changed: `core/bag_eval.py` (`TrackSummary.votes`; `is_valid` = at least one valid, positioned detection, was "more than half of all detections valid"), `test/test_bag_eval.py` (`test_tracks_count_as_the_reporter_votes`: fails on the old rule, passes on the new), docstrings of `test_bag_cells.py` and `test_bag_people.py`, spec 15 P2 table. Walk A truth: p1 added to the people stops at 62.9 s (front, 1.5 m) and 88.9 s (front, 0.95 m), distances from the SLAM pose and p1's annotated position, not from the detector.
- Why: the reporter votes per detection that is valid and positioned. Under the majority rule a track with only never-positioned valid detections failed H3 without casting a vote (walk A 88.9 s), a print track with exactly half its detections cut off failed H2 while casting 21 votes, and a person with a minority of valid positioned detections passed H3 while casting votes. The new rule is stricter on the last case.
- Tests: `test_bag_eval.py` 10 passed; lint clean. Re-run on the P8 replay caches: walk B H2 6/8 (unchanged: p1@front 91 s voted into (1, 1), p2@left 162 s no vote), H3 PASS (unchanged); walk A (development) H3 PASS (was 3 false tracks, then 2 that were p1 missing from the stops' in_view), H2 still misses p1@right 76 s (no track).
- Open: none from this change.

## 2026-11-24 | P8 | Stairs labels to one convention; retraining
- By: Claude (Anton asked for step 1 of the stairs plan)
- Changed: `tools/gemini_label.py` (`--relabel CLASS`, `--min-area`, a stairs prompt; replaces only that class's boxes), `tools/eval_detector.py` (`--ignore-small CLASS:AREA`). Dataset (outside git): stairs re-queried with gemini-3.5-flash on the 370 images that had stairs boxes and the 42 where the P8 model saw stairs without a label (backup `labels_before_stairs_fix/`); 276 boxes kept (>= 2% of the image); two wrong walk B boxes removed by hand after review (`front_0196.08`, `front_0198.09`). Cost US$0.95 (ledger US$2.43).
- Why: stairs looked weak (AP50 0.354, recall 0.21 on walk B) because of the labels: Gemini had boxed the whole frame on head-on views where the model boxes the steps, and labelled tiny distant staircases and railings. Pilot of 12 frames: "steps plus frame and rails" still gave whole-frame boxes, so the convention is the steps only (treads, risers, stringers beside them), no handrails or posts above, nothing under 2% of the image. The stairs hint's floor point comes from the box bottom (spec 8.3), which the steps define.
- Tests: the deployed P8 model on the relabelled walk B test set (`--ignore-small stairs:0.02`, 21 labels): stairs AP50 0.769 (was 0.354), recall 0.571 (was 0.212), precision 0.857 at score 0.35. Remaining misses: partial step views at the image edges, close to the stairs. Retraining on the relabelled training set (same settings, `~/perception_logs/p8_train/y11n_416_stairsfix`).
- Open: deploy the retrained model if it is at least as good on every class on walk B; then step 2 (a short stairs recording) at the next robot session.

## 2026-11-24 | P8 | Stairs hints from the front camera only, point moved away from the camera
- By: Claude (Anton: stairs only matter head-on from the cell before or after, for the gait switch; "yes, implement")
- Changed: `core/hints.py` (`FeatureSighting.camera_name`; `HintTracker` `stairs_cameras`, `stairs_depth_bias_m`), `nodes/reporter_node.py` (params `stairs_hint_cameras`, `stairs_depth_bias_m`), `config/perception.yaml` (`[front]`, 0.25 m), spec 8.3, `test/test_hints.py` (commit `ee6994a`). `tools/bag_video.py --model` draws a detector's boxes (`91b4140`); the walk B P8 review is now one video, `docs/perception/logs/2026-11-24_P8_review_B/walk_cells_B_P8_detections.mp4` (frame images deleted), and the H1 overlays moved to `docs/perception/logs/2026-11-24_B_H1_overlays/` (both untracked, commit for Anton to decide).
- Why: side cameras see the stairs obliquely and from cells where the gait switch does not apply, and they gave the stray stairs hints. The box bottom of a head-on staircase is its first step, the near edge, so the floor point snapped to the cell before the stairs at the margin; moving it 0.25 m away from the camera puts it inside the stairs' cell. A separate head-on-only model was rejected: the front camera already sees the stairs head-on in the training data, and fewer views would cost more than they gain.
- Tests: `test_hints.py` passed; replays: walk B stairs one hint_id in (4, 1) (right), stray stairs hints 3 -> 1 (5, 0); walk A stairs right, no stray stairs hint. Stray terrain and curtain hints unchanged (the added no-extra-hints criterion still fails).
- Open: none from this change.

## 2026-11-24 | P8 | Retrained detector (relabelled stairs) not deployed
- By: Claude
- Changed: nothing deployed. Candidate exported for reference: `models/lite3_p8s_y11n_416_openvino` (untracked; weights `models/lite3_p8s_y11n.pt`, from `~/perception_logs/p8_train/y11n_416_stairsfix`, best.pt). The run was OOM-killed at epoch 15 while a video rendered alongside it and resumed from `last.pt` with `workers=2`; it ran to 80 epochs.
- Why: rule set beforehand: deploy only if at least as good as the deployed model on every class on walk B. Walk B test set (310 images, relabelled stairs, `--ignore-small stairs:0.02`, score 0.35), AP50 deployed -> candidate: survivor 0.744 -> 0.690, qr_code 0.995 -> 0.986, curtain 0.738 -> 0.767, stairs 0.769 -> 0.877 (recall 0.571 -> 0.857), uneven_terrain 0.715 -> 0.723. AP25: survivor 0.855 -> 0.798, stairs 0.783 -> 0.918. Front camera only (101 images): survivor 0.845 -> 0.807, stairs 1.000 -> 0.917 (3 labels), uneven_terrain 0.720 -> 0.659. Survivor is the scored class (H2) and drops 5.4 points; the stairs gain matters less now that the stairs hint is front-only and the deployed model finds all 3 head-on stairs labels on walk B. The deployed model stays.
- Tests: `tools/eval_detector.py` on both models, IoU 0.5 and 0.25, full and front-only test lists.
- Open: with the step 2 stairs recording, retrain once more and compare by the same rule (the survivor drop may be run-to-run variance; a second seed would tell).

## 2026-11-24 | P2-P8 | Anton's answers to the open decisions
- By: Claude, recording Anton's decisions (2026-11-24)
- Decisions:
  1. Branch: keep `perception/p6-reporter-rebased`; pushed to origin. `perception/p6-reporter` (local and on origin) is superseded, not deleted.
  2. H2/H3 track rule: option A (entry above).
  3. Walk B stays held out for H3, with the survivor bottom-height rule and Claude's labels of B's people stops as they are.
  4. Q3 gates 10 cm codes only (`fdb2932`; `test_bag_qr.py`, spec 15 P3). Re-run on the walk B P8 cache: PASS (every 10 cm centre sighting decodes, 87 decodes, no wrong text); Q5 2.2% of one core.
  5. R5 coverage: open, Anton asked how blocked centres are handled (entry below).
  6. Missions for A and B (`competition.yaml`, `tasks.csv`): approved.
  7. Shared `docs/SPEC.md` (walls 0.55 m): Anton commits it.
  8. P8 INT8 vs FP32: survivor recall 5.2 points higher with INT8 accepted as a pass ("within 5 points" read as not more than 5 points worse).
  9. Tuning on walk B is allowed from now on (the next step is live integration), so walk B is no longer held out for tuning hints or other parameters; it stays the H3 test bag.
- Tests: `test_bag_qr.py` on `~/perception_logs/2026-11-24_B_p8_stairshint/replay`: 2 passed.
- Open: R5 coverage (blocked or unentered scene cells), hint tuning on walk B (running).

## 2026-11-24 | P8 | Hint tuning on walks A and B (offline simulator)
- By: Claude (Anton: tuning on walk B is allowed)
- Changed: `core/bag_eval.py` (`simulate_hints`: located records through the reporter's per-camera Tracker and a HintTracker, offline), `replay.py` and `Record` (score and floor point recorded; caches from 2026-11-24 15:00), `core/hints.py` (`terrain_min_score`), `nodes/reporter_node.py` and `config/perception.yaml` (`hint_persist_frames` 4, separate from the tracks' `persist_frames` 3; `terrain_hint_min_score` 0.55), spec 10.6, tests (`test_simulate_hints_follows_the_reporter_path`, `test_terrain_below_min_score_does_not_count`; `test_hint_with_stable_id` sends 6 frames, since 5 now give 3 hint sightings). Commit `95fe986`.
- Why: the hints criterion that no hint may match no feature failed with 15 ids on B and 7 on A; most lasted 1-5 messages. Simulator parity with the live replay on B (`fdb2932` cache): the same hint keys, message counts within 5. Sweep (persistence 3-8, window 2-3 s, curtain floor 0.6-0.7, terrain floor 0-0.7): 4 sightings and a 0.55 terrain floor give 7 (B) and 4 (A) false ids, every feature still hinted, first hints at most 1.0 s later. Rejected: 5 sightings (5 false ids on B, but first hints up to 2.6 s later, about 1 m of walking before a stairs or curtain hint); terrain 0.65 (loses B's (3, 0), score 0.62); a longer window (more false ids).
- Tests: unit tests (`test_hints.py`, `test_bag_eval.py`, `test_reporter_node.py`, flake8, pep257) 57 passed. `test_bag_hints.py` live on walk B (`~/perception_logs/2026-11-24_B_p8_hinttuned`): spec criterion PASS (o1-o5 and stairs one hint_id each, right cells, curtain from both sides); added criterion FAIL, 8 ids (was 15): terrain (0, 0), (2, 0), (-1, 1), (6, 1); curtain (1, 1)-(2, 1), (3, 0)-(3, -1), (2, 0)-(2, -1); stairs (5, 0).
- Open: mission_nav should treat a single hint as a candidate (Luke); the outer-wall curtain pairs would go if perception knew the layout (part of the blocked-cell question for Luke).

## 2026-11-24 | P6 | Cells passed without entering: edge band 0.05 m and neighbour passes
- By: Claude; Anton chose options 1 and 2 of the blocked-cell question (2026-11-24)
- Changed: `core/cell_trigger.py` (`update_neighbours`, `refund`), `core/frames.py` (`ray_cell_exit`: the ray through a cell from outside), `nodes/reporter_node.py` (neighbour queries use only cameras whose HFOV holds the cell centre; open-view check through the cell with `neighbour_wall_max_range_m`; no blind-view request; a neighbour query with no view is refunded), `config/perception.yaml` (`query_min_inside_m` 0.15 -> 0.05, `query_neighbour_radius_m` 0.75, `neighbour_wall_max_range_m` 1.6), spec 10.1 and the P6 trigger gate row (criteria added), tests (`test_cell_trigger.py` 5 new, `test_frames.py` 1 new). Commits `5b60590`, `1184a53` and the refund commit.
- Why: walk B passed its workshop, clinic and market without entering their inner regions (measured from TF: closest 0.46-0.88 m from the centres), so they were never queried. A blocked centre alone was already handled (closest approach on a pass).
- Tests: unit tests pass (trigger 15, frames 16, reporter node 16, lint). R5 mission replay on walk B, live cloud VLM (course VLM unreachable from here; 15 requests, about US$0.005; `~/perception_logs/2026-11-24_R5_B_neighbour`): 15 queries (was 10). Workshop (0, 1) now queried (closest, 0.46 m, through the 0.05 m band; three views), but the cloud answered none. Clinic (0, 2): its neighbour pass fired at about 129 s but no camera faced it (no view, refunded). Market (4, 2): closest 0.88 m, outside the radius. One neighbour query sent, (5, 2), answered none. Kitchen (3, 2) right (one query). No wrong submission; M04 right, M03 kitchen provisional right; M01, M02, M05 never submitted; 0/4 resolved, since no scene cell got the two queries `scene_min_requests` needs. R5 still FAILS on coverage on this walk.
- Open: (a) the neighbour pass takes frames only at its closest approach; picking, within the pass, the frame time when a camera faces the cell would have caught the clinic (to try); (b) cells further than 0.75 m from any position (market) need mission_nav: its list of cells and the ones it cannot enter (option 3, for Luke); (c) on walks like B, a single query per scene cell cannot resolve a scene (`scene_min_requests` 2); at FINISHING the leading scene is still submitted.

## 2026-11-24 | P4/P6 | Experiment: VLM scene boxes placed by lidar
- By: Claude (Anton asked for it; Luke may stop visiting every cell, so scenes must be found from neighbouring cells)
- Changed: `core/scene_boxes.py` (box prompt and schema, parsing, per-cell evidence), `tools/scene_boxes.py` (query, inject, run, score), `core/fusion.py` and `lidar_fusion` (`scene_class_prefix` 'vlm:': VLM scene boxes get the survivors' seen-through check; no detector class has the prefix, so the live pipeline is unchanged), tests (`test_scene_boxes.py`, `test_fusion.py`). Nothing in the reporter or scene_query changed.
- Method: each camera sampled once a second in the pose window (B 736 frames, A 269), each frame sent to gemini-3.1-flash-lite twice: the current cell prompt (credited to the robot's cell, as the reporter does) and a box prompt (a box around every object, scene prop, hazard sign and printed person, each with the scene it suggests). The boxes are published on `/perception/detections/<camera>` when their image is replayed, so lidar_fusion places them as detector boxes; survivor margin rule, then snap. A frame counts each scene once per cell; a cell's scene is its top scene other than none. Cost about US$0.55 (pilot US$0.08).
- Results (right / wrong / missing of the 4 scene cells; then cells that are not scene cells with a leading scene):
  | Walk | Cell prompt | Boxes | Boxes + seen-through check |
  |---|---|---|---|
  | B | 1 / 0 / 3; (1, 1) workshop 30, (1, 2) clinic 19, (2, 2) kitchen 16, 4 more | 3 / 1 / 0; (3, 1) kitchen 35, (1, 1) clinic 13, (1, 2) workshop 11, 12 more | 3 / 1 / 0; (3, 1) kitchen 24, (4, 1) kitchen 8, others 1-5 |
  | A (0-92 s) | 0 / 0 / 4 (no scene cell entered) | 3 / 0 / 1 | 2 / 0 / 2 (workshop had 2 votes); no false cell within 3 m |
  B boxes: workshop 37 frames, clinic 53 (medical_kit and radioactive found), kitchen 35, market (never entered) kitchen 10 vs market 9. A boxes: kitchen 46 from the next cell (high_voltage and the print found), market 6.
- Placement variants on the same data: moving items away from the camera before snapping (as stairs, 0.25 and 0.4 m) was worse; ignoring items within 0.15-0.2 m of a boundary halved (3, 1) but did not remove it; a 3 m range cap removes far stray cells. (3, 1) comes from the kitchen unit seen over the wall boards from (1, 1), about 2.3 m away: the box's lower edge covers the wall in front, the nearest lidar cluster.
- Open: whether to build it into the reporter (Anton); before that: the remaining (3, 1) case, the kitchen/cleaning-room confusion of the kitchen prop (both methods), cost and rate (one box call per frame per camera, about US$0.0005, versus one mosaic per cell), and whether the course VLM can return boxes (UNVERIFIED).

## 2026-11-24 | P6 | scene_boxes: one cell per scene type
- By: perception agent
- Changed: core/scene_boxes.py (distinct_views, resolve with unique off/lead/greedy), tools/scene_boxes.py score (--min-views, --view-sep, --min-frames, --unique), test_scene_boxes.py (3 tests).
- Why: Anton confirmed each scene type appears once in the arena. Scored on the saved replies only (no API calls), boxes alone, right/wrong/missing of 4 scene cells. A 2 m range cap or two camera positions alone left B at 3/1/0 with the kitchen's neighbours (3,1), (4,1) as false cells and cost A its market. Unique "lead" (a cell keeps its scene only where it has the most votes): B 3/0/1, A 2/0/2. Unique "greedy" (assign in falling vote order, each cell and scene once): B 4/0/0 (market from 9 votes once the kitchen goes to (3,2)) with one false cell (1,3) cleaning_room 3; A 2/0/2, no false cells. Greedy with --min-frames 4: B 4/0/0, A 2/0/2, no false cells on either walk. Adding the range cap or two views to greedy costs A its market (6 votes, one position, beyond 2 m). A's missing workshop and cleaning_room have no box votes at all (SLAM fails at 92 s).
- Tests: test_scene_boxes, flake8, pep257: 9 passed.
- Open: min-frames 4 is tuned on B (allowed) with thin margin (false 3, true market 6 on A). Not yet in the reporter; needs Anton's approval.

## 2026-11-24 | P6 | scene boxes in the live stack (scene_source boxes)
- By: perception agent
- Changed: SceneBoxRequest.msg (lite3_perception_interfaces); reporter (box requests on an image-time grid, picked and encoded on a worker thread; located vlm: boxes vote for their cell; assignment and timing logs); scene_query (box workers, box prompt and schema, Detection2DArray on /perception/scene_boxes/<camera>, box replay by camera and stamp, record lines kind box); lidar_fusion (subscribes to the box topics, scans kept scene_box_max_delay_s); cell_map (scene_source, add_box, greedy one-cell-per-scene assignment, box_confirm_frames); scene_boxes (box_labels, vote_labels, resolve keep); vlm_backends (BoxReplayBackend, load_box_replay); perception.yaml; spec 10.9; tests (cell map 4, backends 2, scene_query 2, reporter 2, scene_boxes 1).
- Why: Anton approved building the box method in (2026-11-24) after the experiment, so scene cells seen only from neighbours, or never entered, still get their scene (mission_nav may stop visiting every cell). Cell query scenes are no longer used with scene_source boxes (their item and survivor votes still count); scene_source cells keeps the old path. Confirmation at 15 votes: replaying walk B's box votes in time order, a neighbour of the true cell held the workshop ((0, 0), 5 votes) and the kitchen ((3, 1), 11 votes) before the true cell overtook it; earlier assignments are submitted as provisional (only the last submission counts). The 6 existing reporter tests of the cell-query scene rules now set scene_source cells (criteria unchanged). Frame picking moved to a fixed image-time grid after the first replay of a live run matched almost no recorded box replies; a tie now keeps the previous holder after a replay lost the kitchen to a tie.
- Tests: unit tests 661 passed (lint included). R5 mission replay on walk B (test_bag_mission.py):
  - live, cloud only (course unreachable), commit 60cce35 (~/perception_logs/2026-11-24_R5_B_boxes), about US$0.29: FAIL. Every task's last submission right (M01, M02, M03, M04, M05; before: M01, M02, M05 never submitted); no wrong confirmed submission; one wrong provisional (M05 workshop (0, 0) at 58 s, replaced at 70 s); 3/4 scene cells resolved (workshop, clinic, kitchen; market leading right with 4 votes, below 15); blocked-centre cell (4, 2) not queried (unchanged: never approached); a cell query of (4, 0) recorded at 215.0 s, the injected ON_STAIRS at 215.01 s.
  - live with grid sampling (~/perception_logs/2026-11-24_R5_B_boxes2), about US$0.31: same result (M05 wrong provisional twice, replaced; (4, 0) query at 215.1 s).
  - replay of that recording, commit af5605c (~/perception_logs/2026-11-24_R5_B_boxes4_replay): FAIL only on 3/4 resolved and the blocked-centre cell; the (4, 0) centre query went out 0.24 s before ON_STAIRS. That query sits within 0.2 s of the window start in every run (214.9 s before this change), and the reporter received ON_STAIRS 0.13 s later than the other states: a race at the window edge, not decided. About 15% of box frames find no recorded reply in replay.
- Open: (1) R5 coverage: the market (never entered) leads right with 4 votes but cannot reach box_confirm_frames 15; the gate counts confirmed scenes only (decision for Anton). (2) Blocked-centre (4, 2) not queried: unchanged cell trigger issue. (3) The (4, 0) stairs-window race. (4) Course VLM box replies UNVERIFIED (box_backends [cloud]). (5) Memory of the 5 s scan buffer and CPU of box encoding on the NUC: measure at integration. (6) Cloud spend of the two live runs (about US$0.60) is in scene_query's logs, not the ledger.

## 2026-11-24 | P6 | Booklet v6.4: differences reviewed; mission design approved
- By: Claude (Anton: "Agreed on your revised proposal for this, as well as your implementation of (2)")
- Changed: `docs/perception/plans/PLAN_P6_PERCEPTION.md` (section "Added 2026-11-24: booklet v6.4 missions", tasks 14-20, R1 change, R11, R12). No code yet.
- Why: booklet v6.4 fixes the missions. M01 is `hand_tools`; M02's hazard varies by arena; M03 is the survivor beside the one QR code and M05 the other; QR messages no longer name a scene; 8 scene types; `medical_kit` becomes `medical_equipment`. Decisions:
  - Approved config: v6.4 vocabulary; M02 `label: any`; M03 and M05 `scene_type: any` with `qr: with | without`; `from_qr` retired.
  - Approved QR link: decodes placed by lidar and snapped with the usual margin rule (one placement rule for every print); M03 is the survivor in the QR's cell, or in the cell sharing a side with it when the code's raw points lie within the margin band of that boundary (a code near a doorway, read from the neighbouring cell, is pushed out of its cell by the bias towards the camera).
  - Rejected: placing codes without snapping (proposed first). Linking at cell level matches how survivors and scenes are held; only boundary cases need the raw point.
- Tests: none.
- Open: plan approval; R1 criteria change (needs Anton's approval); restart handling (relaunch per attempt or a reset message, a contract change); QR placement relative to survivors in walks A and B; shared `docs/SPEC.md` changes for v6.4 (not proposed yet).

## 2026-11-24 | P6 | Booklet v6.4 missions built (tasks 14-20)
- By: Claude (Anton approved the plan, the R1 change and relaunching perception per attempt, 2026-11-24)
- Changed:
  - `core/competition.py`: hazard `label: any`; survivor tasks take `qr: with | without`; `from_qr` and `fallback` removed.
  - `core/tasks.py`: hazard `any`; QR-linked survivors; M04 from the linked text; stray list. `QrTally` takes `ignore` and records placed decodes (`place`) and placed `qr_code` boxes (`add_code`).
  - `core/cell_map.py`: VLM `qr_visible` votes.
  - `core/fusion.py`: per-class rules by the class part before the first `:`.
  - `qr_reader` publishes each decode as a `qr:<text>` detection on `/perception/qr_boxes/<camera>`; `lidar_fusion` places them (`qr` added to `blind_zone_classes`); the reporter records them and logs QR cell and link changes; new `fake_report_scene_type`.
  - Config: `competition.yaml` to v6.4; `perception.yaml` gets `qr_ignore_texts`, `qr_class_prefix`, `qr_code_class`, `qr_link_band_m`, `qr_boxes_topic_prefix`; `qr_message_min_words` removed.
  - Contract samples (M01 `hand_tools`; M03/M05 wording), `tools/score_check.py` and `test_scoring.py` moved to the v6.4 p. 14 examples.
  - Walks A and B: `competition.yaml` M03/M05 in the new form. B's `tasks.csv` and the `tasks` block of `truth.yaml` now have M03 = workshop (0, 1) (p1, with q1) and M05 = kitchen (3, 2). `truth.yaml` was edited by hand, since regenerating it needs the bag's arena arguments and only these two rows changed. A's answers are unchanged (q1 and p1 share the kitchen cell).
  - Spec 6.2, 6.3, 9.4, 10.8 (MANUAL), 11.1-11.4 (restarts: relaunch per attempt), 14, 15 (P5 row; P6 R1 changed; two rows added).
- Why:
  - Booklet v6.4 fixes the missions, and M03/M05 are told apart by the one QR code. Design approved in session (snap with the margin rule, adjacent-cell tolerance within the margin band).
  - Deviation from the plan: `qr_text.py` is kept, since its pytest is a P3 gate test; the tasks no longer call it.
  - Found on the first walk B replay (`~/perception_logs/2026-11-24_R5_B_v64_replay2`, link logging): the front camera saw q1 (x 0.24, y 1.50 on the workshop's +y wall) from (1, 1), and the margin bias put 3 of 4 placements in (1, 1). (1, 1) had leaked survivor votes, so the link moved there; M03 had no candidate, and M05 was submitted to the workshop at 77.6 s, until 139.5 s. Fix: only a scene cell with survivor votes can hold the link; otherwise the band test applies to the neighbours. A point pushed across a boundary by the bias always lies within `cell_margin_threshold_m` (0.15) of it, the band's width. Regression test `test_survivor_votes_leaking_into_a_corridor_do_not_take_the_link`.
  - Fusion test placement: a code with its bottom 0.25 m up and 0.5 m away gets no blind-zone position (its floor hit is 1.33 m out, past `blind_zone_max_range_m` 1.2); the test uses a lower code. The limit is spec 9.4's, unchanged.
- Tests:
  - Unit, launch and lint, non-bag (`pytest test/ --ignore-glob='test/test_bag_*'`): 671 passed before the last two commits; then 43 passed (reporter node, fake report, tasks, lint) and the R12 qr_reader test.
  - R5 replay on walk B of the 2026-11-24 box recording (`~/perception_logs/2026-11-24_R5_B_v64_replay3`, no API spend): FAIL on the same two criteria as before this work (3/4 scene cells resolved; blocked-centre (4, 2) not queried). Each task was submitted once and every submission is right: M03 workshop (0, 1) at 71.0 s, M04 "My friend is in the market." at 71.0 s, M02 clinic radioactive, M01 clinic medical_kit, M05 kitchen (3, 2) at 139.5 s. No wrong submission at any time.
- Open:
  - Walk A not replayed: there is no recorded box reply file for A, and a live run costs cloud credit (about US$0.1 for the 92 s of valid pose). For Anton.
  - Restart procedure (relaunch perception per attempt): to be written into the run procedure with mission_nav.
  - Shared `docs/SPEC.md` v6.4 changes: not proposed yet.
  - Codes high on a wall close to the robot get no blind-zone position (spec 9.4 bound); the competition code height is unknown.

## 2026-11-25 | P6 | R5 coverage counts leading scenes from FINISHING
- By: Claude (gate change approved by Anton, 2026-11-25)
- Changed:
  - R5 criterion (spec 15 P6 row, `PLAN_P6_PERCEPTION.md`, `test_bag_mission.py`): ">= 80% of scene cells resolved" now counts, from FINISHING, a cell's leading scene, since that is what the final submissions report. The check that every scene shown matches `truth.yaml` now applies to those leading scenes too, which makes it stricter.
  - `reporter_node`: from FINISHING the cell map shows `CellMap.scene(c, finishing=True)` and is republished after the final submissions; spec 11 debug-topic line updated. New test `test_cell_map_shows_leading_scenes_from_finishing`.
- Why: with scene boxes the market (4, 2) leads correctly at 4 votes but the robot never gets close enough for the 15 votes that confirm it (`box_confirm_frames`). Anton chose to keep the 15-vote bar, since wrong neighbours led a scene with up to 11 votes on walk B, and to count the leading scene for coverage. Rejected: lowering `box_confirm_frames`.
- Tests:
  - `test_reporter_node.py` with flake8 and pep257: 20 passed.
  - R5 replay on walk B of the 2026-11-24 box recording (`~/perception_logs/2026-11-25_R5_B_leading_replay`, no API spend): FAIL only on the blocked-centre (4, 2) not queried (pre-existing). Scene cells 4 of 4: workshop (0, 1), clinic (0, 2), kitchen (3, 2), market (4, 2); no wrong scene in any other cell. Every task submitted once and right (M03 71.0 s, M04 71.0 s, M02 79.6 s, M01 108.1 s, M05 139.4 s); no wrong submission at any time; no query in ON_STAIRS or ON_TERRAIN in this run.
- Open: blocked-centre query (4, 2); the stairs-window race at (4, 0) (passed in this run); walk A not replayed (no box reply file).

## 2026-11-25 | P7 | Dual-homed network dropped
- By: Claude (decision and gate-test removal approved by Anton, 2026-11-25)
- Changed:
  - Spec 15 P4 (note that the dual-homed test moved to P7) and P7 (ROBOT row "Dual-homed network") removed; spec 16 open facts: second interface, route metrics and the hotspot latency removed; spec 17 mapping-table row no longer claims the hotspot covers an internet-only outage.
  - `PLAN_P7_PERCEPTION.md`: gate row and procedure R3 removed.
  - Shared `docs/SPEC.md` (at Anton's request): section 3 "Dual-homed robot" bullet, the "dual-homed network" part of the 21 Nov milestone and the open-question row removed.
- Why: in the interest of time the robot uses RI_network only; no hotspot or second interface will be set up. Rejected: keeping the gate test open as a P7 blocker.
- Tests: none (documentation only).
- Open:
  - An internet outage on RI_network now stops both VLM backends (the course server needs internet too); scenes then go unresolved and only the circuit breakers and FINISHING fallbacks apply.
  - Luke to confirm for mission_nav (the P7 gate is shared); no mission_nav files mention the hotspot.

## 2026-11-25 | P6 | Neighbour-pass radius 0.75 -> 0.85 m; R5 passes on walk B
- By: Claude (Anton approved 0.85, 2026-11-25)
- Changed: `query_neighbour_radius_m` 0.75 -> 0.85 in `config/perception.yaml`; spec 10.1 neighbour-pass paragraph.
- Why:
  - The blocked-centre market cell (4, 2) was never queried. From the bag's base_link track in the arena frame (`map -> odom -> base_link`, then the truth arena transform; the same track gives the kitchen (3, 2) 0.37 m, matching the reporter's closest-approach log), the robot passed it no closer than 0.78 m from its centre, at 222.8 s in (4, 1), just after the stairs.
  - CellTrigger offline on that track (5 Hz, ON_TERRAIN and ON_STAIRS blocked, without the HFOV and open-view checks): radius 0.75 gives 33 queries, 11 of them neighbour passes, and none of (4, 2); 0.80 gives 37 and queries (4, 2) at 0.78 m; 0.85 gives 39; 0.90 gives 43. 0.85 chosen for margin over 0.78 m, since 0.80 would be fitted to this one walk.
  - Rejected: changing the R5 criterion to "the blocked-centre cell gets a scene, from boxes or a query". The query is the only source of items and survivors inside a cell the robot cannot enter.
  - In boxes mode the extra queries cannot set a scene; their item and survivor labels count, and a neighbour view can include the robot's own cell (risk unchanged in kind from 0.75 m).
- Tests (commit 855d795):
  - Unit, launch and lint, non-bag (`pytest test/ --ignore-glob='test/test_bag_*'`): 674 passed.
  - R5 replay on walk B of the 2026-11-24 box recording (`~/perception_logs/2026-11-25_R5_B_radius085_replay`, no API spend): PASS. (4, 2) neighbour-queried at 0.78 m (223.8 s) and 0.79 m (230.3 s), left camera; the replay has no recorded cell reply for these new requests. Scene cells 4 of 4 right (market leading from FINISHING); no wrong scene in any other cell. Every task submitted once and right (M03 and M04 at 71.1 s, M02 79.6 s, M01 107.8 s, M05 139.4 s); no wrong submission at any time; no query in ON_STAIRS or ON_TERRAIN. 19 cell queries in all.
- Open:
  - The stairs-window race at (4, 0): passed here, failed in both live runs on 2026-11-24; still undecided.
  - A live run would get real replies for the (4, 2) queries (about US$0.3); not run.
  - How close the robot gets to a blocked cell depends on the props and mission_nav's path: to raise with Luke.
  - Walk A not replayed (no box reply file).

## 2026-11-25 | P2-P8 | Walk A (23 Nov) SLAM failure: chain of events; correction
- By: Claude (asked by Anton)
- Changed: `docs/perception/notes/2026-11-25_walk_A_slam_failure.md` (the analysis); scripts in `docs/perception/logs/2026-11-23_session/imu_starvation_A/`. No code.
- Why: to test the suggestion that an IMU dropout combined with fast motion broke SLAM, and to set out the sequence with timestamps.
- Findings:
  - Direct cause: IMU starvation. `/livox/imu` gave 26 samples in 88.5-92.0 s (about 700 due), with stamp gaps of 0.69 s (90.13) and 0.65 s (91.04). FAST-LIO's pose steps in the first scans after them (stamps 91.75-91.95 s: 0.30, 0.20, 0.22 m; seen in `/tf` at 92.4 s because the lidar arrived about 0.65 s late). Wobbles first appear at 89.85 s and 90.85 s. Degradation began at 76 s (one bad second) and from 79 s (93-187 Hz).
  - Fast motion not supported: leg odometry shows the robot shuffling in place, at 0.32 m/s at most, from 85.5 to 93 s. Gyro at most 0.9 rad/s in the gaps, against 6.1 rad/s handled earlier at the full rate. The motion mattered only because the few IMU samples were mid-step readings (0.65 rad/s roll and about 0.4 g off rest at 91.04 s). The exact FAST-LIO mechanism is inferred: no replay is possible, because `/livox/lidar` (the custom message FAST-LIO reads) is not in the bag.
  - Ruled out: lidar degeneracy (full frames, stable pose just before the step, first "No Effective Points!" at about 265 s); losses only in the recorder (FAST-LIO's output lagged by the same 1.1 s as the bag's lidar); one sensor failing (the Livox IMU, the robot's `/imu/data` and `/leg_odom`, and the USB front camera all have stamp gaps at the same instants).
  - Root cause of the stall: not determinable from the recorded data. ROS runs in an LXC container on Proxmox, where `top` cannot show host contention or cgroup throttling. Hypotheses UNVERIFIED: container CPU throttling or host contention (the only one that also explains the USB camera gaps), network, DDS. The note lists the checks.
- Correction to the entry "Walk A (23 Nov) SLAM failure: IMU starvation" (2026-11-24): "walk B's check: under 50 ms" holds for `/leg_odom`, `/leg_odom2` and `/joint_states` only. Walk B's `check_rates_B.txt` has `/livox/imu` at 17.6 Hz with a 272 ms gap, although walk B's bag is clean (about 191 Hz). The Python probe, subscribed to camera topics too, drops messages itself, so the 475 ms gaps in `check_rates_A.txt` are weak evidence of a fault before walk A. That entry's statement "the matching live check points to the NUC" no longer rests on the probe. It now rests on the simultaneous stamp gaps across independent sources in the bag.
- Tests: none (data analysis).
- Open: tell Luke (SLAM is mission_nav's). Check the container's `cpu.max` and `cpu.stat` and ask the course staff about host load. Run future rate checks with `/livox/imu` and `/leg_odom` only.

## 2026-11-25 | P6 | AUTO gate run on 1233340: two failures
- By: Claude
- Changed: none (test run). Branch `perception/p6-reporter-rebased` already contains `origin/main` (f8d9976; main has not moved), so no rebase or clean build was needed. The three commits on top of `590162a` change docs only.
- Tests (all in `~/perception_logs/2026-11-25_P6_gate`):
  - `colcon test --packages-select lite3_perception lite3_perception_interfaces`: 699 tests, 0 errors, 0 failures, 10 skipped (the bag tests, run below). Covers R1-R4, R8, R9, R11, R12 and the P0-P5 unit, launch and lint tests: pass.
  - P1 G3 rates, walk B: PASS (front 99%, left 100%, right 100% of target).
  - P2 G3 located, walk B: PASS (95% of persistent detections positioned, target 80%).
  - P2 H2 survivor cells, walk B: FAIL 6/8, unchanged since 2026-11-24 (p1@front 91 s voted into (1, 1); p2@left 162 s never positioned). Pre-existing; P2's gate has not passed.
  - P2 H3 people, walk B: PASS. P3 Q3 (10 cm codes) and Q5, walk B: PASS (95 decodes, no wrong text).
  - P6 R5, walk B, replay of the 2026-11-24 box recording: FAIL only on "query of (4, 0) at 215.0 s in ON_STAIRS". Everything else passes: 4/4 scene cells, blocked-centre (4, 2) queried, every task's last submission right, no wrong confirmed submission, first submission at 52.0 s.
- The R5 failure is a timing question in the test, not a wrong decision by the reporter: the reporter's (4, 0) centre query has frames at bag 214.50 s and was sent at 214.58 s; ON_STAIRS starts at 215.01 s. The test times each request by its own bag clock when the message arrives (215.0 s), not by the request's frame stamp, which is the time spec 10.1 and the reporter use for the mission-state rule. The same pattern explains both live failures on 2026-11-24 (215.0-215.1 s).
- Open: proposed R5 measurement change (time a query by its frame stamp, as spec 10.1) needs Anton's approval; H2 (P2); R6 (NET) and R10 (HUMAN) not run, so the P6 gate has not passed.

## 2026-11-25 | P8b | Plan: slots class and final-cell tape
- By: Claude (requested by Anton, 2026-11-25)
- Changed: `docs/perception/plans/PLAN_P8b_PERCEPTION.md` (new). Branch `perception/p8b-slots-tape` from `perception/p6-reporter-rebased`, since the P8 work it extends is not on `main`. Reference photos in `bags/refs/p8b/` (not committed).
- Why:
  - Slots: the robot has trouble crossing the slots obstacle, and mission_nav needs to know it apart from other terrain to use a specific gait. It becomes a sixth detector class.
  - Final cell: the competition layout changes before the day, so mission_nav cannot configure the final cell (Anton). The red tape across the final cell's opening is the source instead. It is found by colour segmentation and a line fit, not as a detector class: a full-width line a few pixels tall is a poor box target, there is one final cell per arena to train on, and a box does not give the line's geometry. The yellow-and-black stripe is ignored: it may be covered and it appears to continue along the arena edge.
  - Override: Anton asked for this work while the P6 gate is still open (AGENTS 4.3.5).
- Tests: none (plan only).
- Open:
  - Contract proposal (`KIND_SLOTS=4`, `KIND_FINAL_BOUNDARY=5`) needs Luke's agreement.
  - Bags F1 and F2 (tape) and possibly S1 (slots) needed in the practice arena on 26 Nov.
  - Proposed gate thresholds need Anton's approval.
  - Tape colour, other red on the floor, and detection range are UNVERIFIED.

## 2026-11-25 | P8b | Plan approved
- By: Anton (approval), logged by Claude
- Changed: none
- Why: Anton approved `PLAN_P8b_PERCEPTION.md` with its proposed gate thresholds (B2 slots recall >= 0.6 and at most 20% confused; B3 old classes within 0.05 AP50; T4 position within 0.15 m and first hint at >= 1.0 m; T6 tape step under 5 ms). Work starts on the tape finder (task 2) and the slots relabelling (task 6).
- Tests: none
- Open: contract proposal to Luke; bags F1 and F2 on 26 Nov.

## 2026-11-25 | P8b | Tape finder (task 2) and terrain relabel tool (task 6, part)
- By: Claude
- Changed: `core/tape.py`, `test/test_tape.py`, `test/fixtures/tape/` (Anton's two photos, cropped and scaled to 640 x 480); `tools/relabel_terrain.py`; `core/labels.py` (`terrain_relabel`) and its tests.
- Why:
  - Tape: the red mask on the photos is clean against the grey floor (tape HSV median about (175, 185, 168)). OSB specks are removed by the shape checks. One line per photo, post to post. `cv2.inRange` and a box-based elongation pre-check bring a 640 x 480 frame to about 4-5 ms on the dev machine (3.5 ms with the lower 60% only). The NUC and real-frame timing are T6.
  - Relabel, `geom`: the floor-ray cells of terrain boxes cluster on the truth's terrain cells (walk B: 37 each on blocks (1, 0), slots (2, 1), slants (1, 1)). By the floor ray, 53 (A 20 Nov), 66 (A 23 Nov) and 43 (B) boxes are on the slots cell. Of the walk frames where the projected slots footprint is in view, those with no terrain box on it are almost all views blocked by walls, the stairs or the curtain (checked on 6), so few boxes are missing (task 7 is small).
  - Relabel, Gemini pilot (40 walk A boxes, gemini-3.5-flash, US$0.06): agrees with the floor ray on 32 of 33 boxes that both placed. It also calls distant, unplaceable boxes slots when the slots is elsewhere in the frame, so every Gemini-only slots answer goes to review (as `terrain_relabel` already does).
- Tests: `pytest test/test_tape.py test/test_labels.py`: 32 passed; flake8 and pep257 pass.
- Open:
  - Full Gemini pass costs about US$0.0015 per box (about US$1.1 for all 764 left; the plan estimated US$0.2). Waiting for Anton's choice.
  - About 119 training slots boxes from the walks: below the plan's 200, so bag S1 is likely needed.

## 2026-11-25 | P8b | Tape through the pipeline (tasks 3, 4); walk B tape replay; terrain relabel merged for review
- By: Claude (Anton approved the full Gemini pass, 2026-11-25)
- Changed:
  - Detector: `tape_*` parameters; the tape published as a rotated `final_tape` box.
  - Fusion: `floor_line_*` rules, including `line_on_object`.
  - `LocatedDetection.floor_yaw` (perception's own interface package).
  - Hints: `slots`, `final_tape` (sticky); the reporter logs these kinds until `Hint.msg` has them.
  - `cells.boundary_pair`.
  - `relabel_terrain.py` `merge` with `drop` overrides; `label_review.py` shows `slots` and box numbers.
- Why:
  - The red rim of a toy trolley passes the image checks (lab snapshot 9). Lidar points above the floor along the line reject it (`line_on_object`).
  - Walk B replay (`~/perception_logs/2026-11-25_P8b_tape_B`, then `_B2`): 118 tape detections, 93 valid, all 242.8-252.7 s. Props at 76-98 s, 140 s and 216 s were rejected as short, far, off-axis, off the floor or on an object.
    - First run: one hint, but on the wrong boundary, near (6, 1) far (6, 2). `curtain_pair` takes the nearest boundary (y, 0.35 m) over the one the line lies on (x, 0.39 m).
    - Fixed by choosing the boundary axis from the line's arena direction (`floor_yaw`). The near side now comes from the viewing direction, not from the camera against the snapped boundary, since the camera was 0.01 m from it.
    - Second run: one hint for the whole walk, near (5, 1) far (6, 1), boundary midpoint (5.61, 1.02). No other tape hint.
  - Image-only scan of the front camera in walks A (20, 23 Nov), B and HAZARDS: red props are frequent (market toys, logos, toolbox, pink trolley). The end of walk A (23 Nov, 265-287 s) shows a red strip on the floor profile at an opening.
  - Gemini on all 804 terrain boxes (gemini-3.5-flash, US$1.14; ledger US$5.40): 256 slots, 474 other, 34 unsure. Where the floor-ray cell disagrees, Gemini was right in nearly all of 18 checked. The floor-ray errors are blocks next to the slots and wall panels mislabelled as terrain. So `terrain_relabel` now proposes Gemini's class on a disagreement (still reviewed).
  - Merge: 116 slots and 453 terrain agreed. 235 boxes in 233 images to review: `bags/p8_dataset/review_p8b/`, 20 sheets.
  - The P8 terrain labels also contain errors: wall panels and boards outside the arena boxed as terrain, and slots views with no box (walk A 20 Nov, 10 s and 19 s), so task 7 is needed after all.
- Tests: `test_tape`, `test_fusion`, `test_hints`, `test_cells`, `test_labels`, `test_bag_eval`, `test_detector_node`, `test_lidar_fusion_node`, `test_reporter_node`, `test_launch`, flake8, pep257: pass.
- Open:
  - Anton to confirm whether the 23 Nov layouts had the final-cell tape, and where. Walk B's end cell is annotated (5, 2); the hint says (5, 1), with the robot 0.12 m from the (5, 2) boundary by SLAM.
  - Review of 233 images.
  - Task 7 (slots views with no box): Gemini box pass needed.
  - Contract proposal to Luke.

## 2026-11-25 | P8b | Walks A and B have the tape; saturation 35; wall check reworked; task 7 boxes
- By: Claude (Anton, 2026-11-25: the 23 Nov walks have the red tape at the end cell (5, 2), under a wall in walk B; wall check off as first proposed, then reworked here; Gemini box pass approved)
- Changed:
  - `tape_sat_min` 100 -> 35 (config and `TapeParams` default).
  - Fusion: `floor_line_wall_*` reworked (gap 0.3 m, skipped close to the line), reject reason `line_behind_wall`.
  - `LocatedDetection.floor_yaw` in spec 4 and `test_interfaces.py`.
  - Tape fixtures from walk A (265.2 s, 267.8 s with tape; 275.3 s without) and their tests.
  - `relabel_terrain.py boxes`.
  - Plan: F1/F2/S1 procedures.
- Why:
  - Correction to the entries above: walk B's end-cell detections (242.8-252.7 s) are the real final-cell tape, lying under the end wall's panel. They are not a false positive. The 23 Nov layouts closed the final cell with a wall; the competition leaves it open (booklet p. 8).
  - Map offset at the end of walk B: the lidar at 244-248 s puts the end cell's side walls at y 1.08 and 2.06 and its end wall at x 5.84. The grid has cell (5, 2) at y 1.53-2.55 and the boundary at x 5.61. So by then the map is about 0.47 m off in -y and 0.23 m off in +x, and the hint names (5, 1) for the true (5, 2). Mid-walk the terrain boxes landed on the right cells; the stairs crossing (215-230 s, SLAM mapping paused) is the likely cause. Mission_nav shares the map, so its stop is consistent with the hint, but cell-centre stops carry this error.
  - Saturation: in walk A (23 Nov) the tape under the hall lighting and blur is H 0-11, S 31-53 (median 40), V about 126; the floor is S <= 21. With S >= 100 the finder missed it from about 2 m and in most frames of the approach. With S >= 35, 260-268 s (approach to the open final cell, tape across its opening): found in nearly every frame from about 1 m (265 s on), about a third of the frames at 2 m; none once the robot is past the tape (269-281 s). Image-level candidates rise (walk B 127 -> 242, walk A 23 Nov 32 -> 125, A 20 Nov 13 -> 79, HAZARDS 11 -> 12).
  - Wall check:
    - As first written (wall on or before the line), it rejected all 92 real detections on walk B, so it was turned off (Anton).
    - With S >= 35 a false hint appeared, near (-1, 1) far (-2, 1) at 94 s: red on a toolbox prop seen over the arena's wall.
    - Reworked: lidar points 0.2-0.6 m high count only from 0.1 m past the camera to 0.3 m short of the line, so a panel standing on the tape does not count. The check is skipped when that band is under 0.2 m.
- Tests:
  - Walk B replays (`~/perception_logs/2026-11-25_P8b_tape_B5` to `_B8`):
    - S 100, wall check off: one hint, near (5, 1) far (6, 1).
    - S 35, wall check off: that hint plus the false (-1, 1).
    - S 35, reworked check (B8): one hint, near (5, 1) far (6, 1). 95 valid detections, all at 231-253 s. `line_behind_wall` only at 59 s and 94 s.
  - `pytest --ignore-glob='test/test_bag_*' test/`: 735 passed, 1 failed (`test_interfaces`, `floor_yaw` missing from the spec), fixed and re-run: pass.
  - Task 7: Gemini boxes on 203 walk frames with the slots in view (US$0.28, ledger US$5.69). 129 boxes, 15 not overlapping an existing box, added for review. Review set: 243 images, 21 sheets.
- Open:
  - Fusion on walk A (23 Nov) is impossible: poses are invalid from 92 s.
  - T4/T5 still need bags F1 (open final cell, as in competition) and F2.
  - Review of 243 images (Anton).
  - Contract proposal to Luke, now with the map offset: mission_nav should stop relative to the measured tape, not only the cell centre.

## 2026-11-25 | P8b | Slots review applied
- By: Claude (review by Anton)
- Changed: `tools/relabel_terrain.py` (merge reads the review `sheets.csv` directly; blank rows keep the automatic label); `bags/p8_dataset/labels_p8b/` regenerated (not in git; previous copy in the session scratchpad, previous review list in `p8b_review_round1.txt`).
- Why: Anton reviewed all 243 images on the 21 sheets. Blank rows mean the labels were correct. 52 box corrections: 24 drop, 4 slots, 24 uneven_terrain.
- Tests: merge output: slots 261 (117 agreed, 129 reviewed, 15 added by Gemini), uneven_terrain 536, dropped 22.
- Open: two `drop` rows point at survivor boxes (walk A 20 Nov left_0043.25 box 0; walk B 23 Nov right_0155.96 box 1). Both look like real survivors, and the merge only changes terrain boxes, so they were not applied; waiting for Anton. 8 boxes marked missing (3 slots, 5 uneven_terrain) still to draw by hand.

## 2026-11-25 | P8b | Slots labels final
- By: Claude (decisions by Anton)
- Changed: `tools/relabel_terrain.py` (`boxes --missing` boxes the review rows marked missing with a prompt per class; merge adds them with their class, skipping any that overlap an existing box by IoU 0.3 or more); `bags/p8_dataset/labels_p8b/` regenerated; `p8b_missing_boxes.jsonl` (not in git).
- Why: Anton corrected the two survivor-box drop rows to the terrain boxes (walk A 20 Nov left_0043.25 box 1; walk B 23 Nov right_0155.96 box 0). Gemini boxed the 8 missing rows (US$0.012; ledger US$5.70). Accepted on Claude's recommendation: 6 terrain boxes and 1 slots box. On walk B front_0026.44, g2 was removed (it sat inside g0). The two slots rows where Gemini found nothing (walk A 20 Nov front_0038.99, walk B 23 Nov front_0129.43) were left without a slots box; Claude could not see slots in either.
- Tests: final labels_p8b/, 2131 label files: survivor 768, qr_code 421, curtain 233, stairs 274, uneven_terrain 540, slots 262; 24 terrain boxes dropped. Every merge row marked review=True was reviewed by Anton.
- Open: none for labels. Next: train P8b (task 8).

## 2026-11-25 | P8b | Final-boundary position is the measured tape midpoint
- By: Claude (approved by Anton)
- Changed: `core/hints.py` (final_tape hint `position` = measured floor midpoint; cells still snapped); `test/test_hints.py` (two position assertions follow); contract proposal in `PLAN_P8b_PERCEPTION.md`.
- Why: the snapped boundary is the grid's position, so it is off by the map drift (walk B end: about 0.23 m along the approach). The measured midpoint shares the robot's pose error, so a stop a fixed distance before it holds under drift. Rejected: snapping, which only removes measurement noise when the map is good (noise not yet measured; bag F1).
- Tests: `pytest test/test_hints.py test/test_cells.py`: 61 passed.
- Open: contract proposal still to send to Luke.

## 2026-11-25 | P8b | Contract: slots and final-boundary hints (task 1)
- By: Claude, at Anton's request; approved by Luke (2026-11-25)
- Changed (shared, committed by Anton with `ALLOW_SHARED=1`): `src/lite3_interfaces/msg/Hint.msg` (`KIND_SLOTS=4`, `KIND_FINAL_BOUNDARY=5`, field comments); `docs/SPEC.md` 7.2 (the message and the near/far rule), 7.3 (rows "Slots hints" and "Final boundary hints"; the "Final cell" row names the tape as its source), section 10 (open question on finding the Drone Launch Area removed), change log. Perception: `test/test_contract.py` expects the two new constants.
- Why: the proposal in `PLAN_P8b_PERCEPTION.md` as revised: the final boundary `position` is the measured tape midpoint, not snapped, so a stop relative to it holds under map drift. With the constants present, the reporter publishes slots and final-boundary hints (it looked them up with `getattr` and only logged them until now).
- Tests: `colcon build --packages-up-to lite3_perception`; `pytest test/test_contract.py test/test_hints.py test/test_interfaces.py test/test_reporter_node.py`: 64 passed.
- Open: mission_nav's use of the new kinds (Luke).

## 2026-11-25 | P2-P8b | Merged to main for the integration test (gate override)
- By: Claude; Anton told Claude to merge (2026-11-25), ahead of an integration test due before P8b training finishes.
- Changed: `main` fast-forwarded from `f8d9976` to `fb33b99` (branch `perception/p8b-slots-tape`, kept for the rest of P8b): the P2-P8 work of `perception/p6-reporter-rebased`, P8b so far (tape finder, final-boundary hints, slots plumbing, relabelling tools) and the shared contract commit `82d22d1`. Before merging: `ab99e02` untracks the unused candidate model `lite3_p8s_y11n_416_openvino` (committed by mistake in `a51ee89`, not in `models.yaml`; files kept locally, still in history); `fb33b99` fixes a pep257 docstring.
- Why: the integration test needs the current stack and the new `Hint` kinds. Override of AGENTS 4.3: P8b is not gated (training running; T4/T5 need bags F1/F2), and open items from the 24 Nov gate status remain (P2 H2 6/8, P6 R5 coverage, P8 extra hints, P8 debug-image review). Deployed detector unchanged (`lite3_p8_y11n_416_openvino`; `class_map: auto` picks `lite3_p8`), so no slots detections yet; final-boundary hints (kind 5) are published when the tape is seen. mission_nav's latest branch (`mission-start`) rejects kinds 4 and 5 as unknown, so they are ignored until it handles them.
- Tests: `colcon test --packages-select lite3_interfaces lite3_perception lite3_perception_interfaces` (domain 83, localhost only): 764 tests, 1 failure (pep257 D401 in `core/labels.py`, fixed in `fb33b99`; `ament_pep257` and `ament_flake8` then clean), 10 skipped (bag and network tests). `main` had not moved, so no rebase.
- Open: Luke needs a clean build after pulling (`lite3_interfaces` changed). The P8b model merges later, once its gate passes.

## 2026-11-25 | P7 | One-command bring-up of both stacks
- By: Claude (Anton asked for a consolidated bring-up)
- Changed: `tools/bringup.sh` (new). It wraps mission_nav's `run_robot.sh` (`rr`) in the order of `docs/mission_nav/plans/ROBOT_GUIDE_INTEGRATED.md`: navigation first (`rr up`, which publishes `/map` and the arena frame), then perception (`rr perception up`, side cameras and `perception.launch.py`, dry run by default). Perception's additions:
  - preflight before anything starts: domain 9, no stale overlay, `Hint` with kind 5, both side-camera devices read-write;
  - the cloud VLM key loaded from `~/.config/lite3/cloud_vlm.env` into rr's environment (rr does not load it);
  - course VLM and scoring server health;
  - after start: `/perception/located` rate, `arena -> base_link`, and a mission_nav subscriber on `/perception/hints`.
  It never starts the run: auto mode, `rr rec` and `rr go` stay with the operator.
- Why: a wrapper, not a change to `run_robot.sh` (mission_nav's file).
- Tests: `bash -n`; `bringup.sh check` on the dev machine (domain 83, localhost): runs end to end; the expected failures are the robot-only ones (no `/dev/camera*`, no stacks). `up` not run here, since it starts navigation with robot output enabled. UNVERIFIED on the robot.
- Open: run on the NUC at the integration test.

## 2026-11-25 | P7 | bringup.sh merged to main
- By: Claude; Anton told Claude to merge (2026-11-25), for the integration test.
- Changed: `main` fast-forwarded `ff124c7` -> `bdea6f0` (branch `perception/p8b-slots-tape`, kept for P8b); only `tools/bringup.sh` and its history entry.
- Why: mission_nav's `deploy_robot.sh` deploys `main` to the NUC.
- Tests: none re-run (a new shell script; `bash -n` and `check` mode as in the previous entry). `main` had not moved.
- Open: none.

## 2026-11-25 | P7 | bringup.sh --no-side-cameras
- By: Claude (Anton asked; at the integration test both side cameras failed: one `c---------`, one missing from `lsusb`)
- Changed: `launch/side_cameras.launch.py` (`drivers` argument, default true; false publishes only the side-camera frames); `tools/bringup.sh` (`up --no-side-cameras`: missing cameras are a warning; perception is started by bringup.sh itself, with rr's pid files and log names so `rr perception status|down` still work, and `side_cameras.launch.py drivers:=false`); `test/test_side_cameras_launch.py`; `plans/BRINGUP_QUICK.md`.
- Why: `rr perception up` (mission_nav's script) always starts the drivers. The frames stay because the reporter's SECOND_VIEW for a lost camera's side needs them (spec 10.7). The detector and QR reader's lost-camera fallback (spec 6.1, 6.3) needs no change.
- Tests: `test_side_cameras_launch.py` 23 passed (1 new); `bash -n`; `side_cameras.launch.py drivers:=false` on the dev machine (domain 83): static_frames only, 4 transforms. `up --no-side-cameras` not run here (it starts navigation). UNVERIFIED on the robot, as is the lost-camera fallback itself (R10).
- Open: none.

## 2026-11-25 | P7 | bringup.sh --no-side-cameras and BRINGUP_QUICK.md merged to main
- By: Claude; Anton told Claude to merge (2026-11-25), during the integration test.
- Changed: `main` fast-forwarded `1663aed` -> this commit (branch `perception/p8b-slots-tape`, kept for P8b): `824ab3c` (quick bring-up commands), `bea1ec9` (`--no-side-cameras`), this entry.
- Tests: as in the previous entry; `main` had not moved.
- Open: none.

## 2026-11-25 | P8b | P8b model trained and tested; not deployed
- By: Claude (unattended, as Anton asked)
- Changed: nothing deployed (`model_path` still `lite3_p8_y11n_416_openvino`). Untracked candidates: `models/lite3_p8b_y11n.pt` (from `~/perception_logs/p8_train/y11n_416_p8b`, best.pt), `models/lite3_p8b_y11n_416_openvino/` and `_int8_openvino/` (sha256 in the export output; to go in `tools/models.yaml` only if deployed). Dataset view `bags/p8b_dataset/` (symlinks to `p8_dataset/images` and `labels_p8b`; 2 images dropped: walk A 20 Nov front_0038.99, walk B front_0129.43).
- Training: from the deployed P8 weights, P8's settings (imgsz 416, batch 32, degrees 10, patience 20, seed 0, workers 2). Early stop at epoch 77, best 57, 1.7 h. Validation mAP50 0.794: survivor 0.925, qr_code 0.623, curtain 0.747, stairs 0.948, uneven_terrain 0.599, slots 0.900 (epoch 43 check).
- Gate (walk B test set, 309 images, `--ignore-small stairs:0.02`, score 0.35):
  | Test | Result |
  |---|---|
  | B1 survivor >= pretrained baseline | PASS: AP50 0.717 vs 0.001 |
  | B2 slots recall >= 0.6; <= 20% as uneven_terrain or stairs | PASS: recall 0.657, precision 0.920; 35 slots boxes: 23 slots, 2 uneven_terrain (6%), 10 missed |
  | B3 survivor, qr_code, curtain, stairs within 0.05 AP50 of P8 | FAIL: curtain 0.738 -> 0.687 (-0.051). Survivor 0.744 -> 0.717, qr 0.995 -> 1.000, stairs 0.769 -> 0.756 within. uneven_terrain (slots merged) 0.745 -> 0.752 |
  | B4 rates (replay stats; `test_bag_rates.py` not run) | front 9.7-9.9 Hz, sides 3.0 Hz, as P8 |
  | B5 `test_bag_hints.py` | FAIL: o3 slots one hint_id in (2, 1) (right kind), but also an uneven_terrain hint in (2, 1) (86 terrain sightings there, 28 at >= 0.55), which the added criterion forbids; o5 (roller, (3, 0)) no hint (6 sightings >= 0.55, in pairs at 199, 205, 215 s: never 4 within the window); 8 hint ids match no feature (P8: 8), one of them the true final tape (the check has no final-boundary features; the map offset puts it at (5, 1)) |
  | B6 INT8 within 5 points of FP32 | PASS: survivor recall -3.6 points, qr equal; slots recall equal (0.657) |
  | B7 inference time (replay stats) | 35-36 ms per frame vs P8's 40-42 ms in its replay (load differs): not worse |
  | Parity (`check_parity.py`, 16 walk B frames) | PASS, FP32 and INT8 |
- Also seen: the tape step took 7.8-10.5 ms per front frame in this replay (3.5-5 ms alone); T6's proposed 5 ms target is not met under full load.
- Decision for Anton: B3 and B5 fail. Options: retrain with another seed; accept the curtain drop; tune slots/terrain hint rules (a cell hinted as slots suppressing terrain hints there). The gate tests were not changed.
- Open: Anton's decision; T6 tape timing under load.

## 2026-11-25 | P8b | One terrain hint per cell, kind by majority; retrain with seed 1
- By: Claude (Anton approved: hint rule fix and a second-seed retrain in parallel)
- Changed: `core/hints.py` (terrain features keyed by cell, `('terrain', cell)`, not by kind; `_Feature.votes`; kind = majority of the cell's sightings, a tie keeps the current kind; the hint_id stays); `test/test_hints.py` (`test_slots_placed_as_terrain_and_kept_apart_from_it`, which encoded the earlier design from this phase, replaced by a majority test and a tie test); plan task 9. Retrain: `~/perception_logs/p8_train/y11n_416_p8b_s1` (seed 1, otherwise as the first run), started 2026-11-25.
- Why: B5 found a slots hint and an uneven_terrain hint on the slots cell (2, 1), with two hint_ids for one feature.
- Tests: `test_hints.py` 25 passed; flake8, pep257 clean. Offline hint simulation on the P8b walk B replay records (`bag_eval.simulate_hints`, reporter parameters): (2, 1) now one hint_id. Its first 3 of 69 messages (132.4-135.1 s) are `uneven_terrain` and the rest `slots`: the first 8 sightings of the cell, from afar, were all uneven_terrain (no slots sighting yet); the final count is 230 slots to 22 terrain. So B5's "no uneven_terrain hint for (2, 1)" still fails, on those 3 messages. o5 (roller) still unhinted (3 sightings): a model miss, not a hint rule. The simulation shows 4 final_tape hints where the live replay had 1: the offline path does not model the reporter's separate tape path, so tape is not judged from it.
- Open: Anton/Luke: whether a hint's kind may change under the same hint_id (a correction as the robot gets closer); if so B5's wording needs Anton's approval to count the hint by its kind once settled. Seed-1 model gate.

## 2026-11-25 | P8b | Slots off the course; P8 stays deployed; P8b training stopped
- By: Claude; decision by Anton (2026-11-25)
- Changed: nothing deployed (`model_path` stays `lite3_p8_y11n_416_openvino`). The seed-1 retrain (`y11n_416_p8b_s1`) had already stopped at epoch 43 when the previous session ended; nothing to cancel.
- Why: the organisers confirmed the slots and roller obstacles are removed from the competition course, so the slots class gains nothing. Anton: run P8 provided it is the strongest. All candidates on the walk B test set (309 images, slots scored as uneven_terrain, `--ignore-small stairs:0.02`, score 0.35), AP50:
  | model | survivor (R / P) | qr_code | curtain | stairs | uneven_terrain |
  |---|---|---|---|---|---|
  | P8 (deployed) | 0.744 (0.649 / 0.787) | 0.995 | 0.738 | 0.769 | 0.745 |
  | P8s (stairs retrain, 24 Nov) | 0.690 (0.684 / 0.886) | 0.986 | 0.767 | 0.877 | 0.755 |
  | P8b run 1 | 0.717 (0.632 / 0.800) | 1.000 | 0.687 | 0.756 | 0.752 |
  | P8b seed 1, epoch 43 best | 0.717 (0.667 / 0.809) | 0.972 | 0.666 | 0.794 | 0.776 |
  P8 has the best survivor AP50 (the scored class), passed its full gate and ran on the robot today; none of the others is at least as good on every class (the 24 Nov rule). P8s has a better survivor operating point and stairs; noted for Anton, not chosen.
- Kept from P8b (all work with P8): the tape finder and final-boundary hints, `KIND_SLOTS`/`KIND_FINAL_BOUNDARY`, one terrain hint per cell. With P8 the slots path never fires.
- Tests: `eval_detector.py` as above. P8b phase tasks 8-10 (slots model) closed without deploying; the tape gates (T4, T5 on bags F1, F2) remain.
- Open: bags F1/F2 for the tape.

## 2026-11-25 | tooling | Operator dashboard plan approved
- By: Claude (agent), approved by Anton
- Changed: `docs/perception/plans/PLAN_DASHBOARD_PERCEPTION.md` (branch `perception/dashboard`)
- Why: one laptop window for both stacks' topics and the ssh operator commands, replacing scattered terminals, RViz and rqt. Read-only on ROS (commands only through ssh) to avoid the domain bridge's first-publisher QoS trap. Owner approved all open questions as recommended: own plan outside P0-P9 with acceptance tests D-A1..D-A5, D-H1..D-H3; new package `src/perception/lite3_dashboard/`; ssh key login; `rr go` button with typed confirmation; stage 1 first. NUC address is always 192.168.1.79 (cable or robot hotspot). Workstation ssh (192.168.10.109, RI_network) deferred: two-Wi-Fi routing and DDS over two interfaces untested; done from a separate laptop.
- Tests: none
- Open: `lite3_eai` / `lite3_xai` definitions UNVERIFIED; `bash -ic` alias execution over ssh UNVERIFIED

## 2026-11-25 | tooling | Operator dashboard stage 1
- By: Claude (agent)
- Changed: new package `src/perception/lite3_dashboard/` (laptop only): status bar (NUC link, mission state, run clock, launch status, AI file, scoring mode, stacks, recording, robot vs laptop commit, course servers from the robot, NUC CPU and memory, ROS message age), Tasks and Alerts tabs, command panel with risk tiers and preconditions, console with a log file; plan section 11 (how to run, D-H2 stage 1 procedure)
- Why: plan PLAN_DASHBOARD_PERCEPTION.md, stage 1. Status comes from the dashboard's own ssh probes printing key=value lines (pid files, launch logs and AI file of run_robot.sh), not from parsing `rr status` wording. Mode commands are blocked until a launch log newer than the robot's boot exists (bridge QoS trap); blockers can be overridden with a logged reason. Stop uses a fresh ssh connection so a hung shared connection cannot delay it. The node disables rosout; its only publisher is rclpy's /parameter_events (checked by test).
- Tests: `colcon test --packages-select lite3_dashboard`: 54 tests, 0 failures (flake8, pep257; D-A2 commands and preconditions, D-A3 probes in a local bash, D-A4 stage 1 part on an isolated domain with the contract samples, D-A5 runner with a fake run_robot.sh, window smoke test offscreen)
- Open: D-H2 (stage 1 part) by the owner; `lite3_eai` / `lite3_xai` definitions and `bash -ic` over ssh UNVERIFIED; stages 2-3 (map, cameras, scenes, health) not started

## 2026-11-25 | tooling | Operator dashboard stage 2 (map)
- By: Claude (agent)
- Changed: `src/perception/lite3_dashboard/`: `core/arena.py` (geometry, hint shapes, occupancy image, arena state, cell panel text), `ui/map_view.py` (top-down map), bridge subscriptions for the map, TF, plan, hints, attention, mission_nav cell lists and final boundary, lidar-covered, exploration markers, perception cell map, scene results and located detections; Hints / attention and Cell tabs; Stop moved out of the scrolling command list so it is always visible; plan section 12 (D-H1 procedure)
- Why: plan stage 2. Drawn with Qt, not RViz, so cell-level contract data (hint kinds, task status, attention expiry, mission_nav's view of the hints) shows on one screen. The x-right, y-up orientation matches perception's contract sample layout. Attention expiry uses the request's own lifetime to avoid the robot-laptop clock offset.
- Tests: `colcon test --packages-select lite3_dashboard`: 66 tests, 0 failures (new: `test_arena.py` 10, bridge test with TF, map, hint and attention samples, mission_nav lists, markers, plan, scene results, located detections (D-A4 complete), map click test)
- Open: D-H1 (bag replay) and D-H2 by the owner; whether the walk bags carry `map -> arena` UNVERIFIED; stage 3 (cameras, scenes, QR, health) not started

## 2026-11-25 | tooling | Throttled debug images for the dashboard; enabled in competition runs
- By: Claude (agent), decision by Anton
- Changed: `core/detection.py` (`DebugImageGate`), `nodes/detector_node.py` (debug images built only while subscribed, each form only for its own subscribers, at most `debug_image_rate_hz` per camera), `config/perception.yaml` (`publish_debug_image: true`, `debug_image_rate_hz: 1.0`), `launch/perception.launch.py` (`publish_debug_image` default true; the bag launch keeps false); spec 6.1 and section 4 table
- Why: a ROS subscriber cannot make a publisher send fewer frames, so a laptop camera view must be limited on the robot. Subscribing to the side cameras' raw topics would put about 55 MB/s each on Wi-Fi, and to their `/compressed` topics would start full-rate JPEG encoding on the NUC. The detector already holds the decoded frame, so its debug image adds no camera subscription; with no viewer it now costs nothing, with one about one 640 px JPEG per camera per second. Rejected: a second image_relay instance (another Python subscriber to the raw side images; its commit check would raise false alerts), topic_tools throttle (apt install on a NUC without internet, still subscribes to the full stream). Owner: allowed in competition runs.
- Tests: `colcon test --packages-select lite3_perception`: 765 tests, 1 failure, 10 skipped. New: three `DebugImageGate` unit tests; `test_detector_node.py` gains a check of at most 2 debug JPEGs from 1 s of 30 Hz frames (added check, nothing loosened). The failure is `test_contract.py::test_constants_match_contract[MissionState]`, pre-existing on `main` since the shared commit a3d4e34 added `STATE_LAUNCH_ALIGN = 9`: the test's expected constants lack it. Not changed (AGENTS.md 4.4); owner to decide. The 10 skips are the bag gates without bag paths set, as before.
- Open: needs a redeploy to the NUC before the run; NUC CPU with a viewer connected to be checked with `rr cpu` (D-H2)

## 2026-11-25 | P7 | LAUNCH_ALIGN in the contract test; reporter treats LAUNCH_ALIGN as FINISHING
- By: Claude (agent), approved by Anton
- Changed: `test/test_contract.py` (MissionState constants gain `LAUNCH_ALIGN: 9`), `nodes/reporter_node.py` (final submissions on LAUNCH_ALIGN as on FINISHING), `test/test_reporter_node.py` (`test_launch_align_submits_remaining`)
- Why: the shared contract change of 2026-11-25 (commit a3d4e34) added `STATE_LAUNCH_ALIGN`; the contract test's expected constants were not updated, so it failed on main (owner approved updating it: it follows the agreed contract, nothing loosened). The same contract says perception treats LAUNCH_ALIGN as FINISHING (SPEC 7.3), but the reporter flushed only on FINISHING. LAUNCH_ALIGN can follow MANUAL or PAUSED directly (manual entry to launch alignment), so without this the final submissions would never go out after a teleoperated finish.
- Tests: `pytest test/test_reporter_node.py test/test_contract.py` and lint: all pass (35)
- Open: needs the redeploy with the debug-image change

## 2026-11-25 | tooling | Operator dashboard stage 3 (camera, scenes, QR, health, laptop commands)
- By: Claude (agent)
- Changed: `src/perception/lite3_dashboard/`: `core/media.py` (camera feed, scene queries with their answers, QR log, topic statistics), `ui/media_panels.py` (camera panel, Scenes, QR and Health tabs), bridge (per-topic counts and bytes on every subscription; a camera subscription only while a camera is selected; scene requests, QR), command step kind `local` with `{robot}`, `{date}`, `{rviz}` from the configuration (deploy, copy logs, RViz), `config/arena.rviz`; plan section 13 (stage 3 additions to D-H2)
- Why: plan stage 3. The camera view reads only the throttled detector debug images (same day's entry), replacing the plan's fallback to the camera topics, which would load the NUC and the link. `test_commands.py::test_every_command_resolves` now passes the laptop workspace and context, which the new laptop commands need (same checks, extended to laptop steps; nothing loosened).
- Tests: `colcon test --packages-select lite3_dashboard`: 75 tests, 0 failures (new: `test_media.py` 5; laptop commands and quoting; bridge stage 3 with the camera subscription present only while selected, checked from the publisher side; window test of camera, Scenes, QR and Health; runner test of laptop steps)
- Open: D-H1, D-H2 (with steps 9-11) by the owner; the debug-image change must be deployed to the NUC first; `arena.rviz` not yet opened in RViz (D-H2 step 11)

## 2026-11-25 | tooling | Dashboard, throttled debug images and LAUNCH_ALIGN fix merged to main (owner override)
- By: Claude (agent), on Anton's instruction
- Changed: branch `perception/dashboard` fast-forwarded into main after rebasing on origin/main (17 mission_nav commits, no shared paths; the only `run_robot.sh` change adds topics to `rr rec`, which the dashboard's probes do not read)
- Why: owner asked to merge before the HUMAN tests: D-H1 (bag replay) and D-H2 (live, with the stage 3 steps 9-11, including NUC CPU with the camera view on) are still to run. Logged as an override of AGENTS.md 4.3. The run stack changes with this merge: detector debug images on (built only while subscribed, 1 Hz), and final submissions on LAUNCH_ALIGN.
- Tests: re-run after the rebase on e35441b: `colcon test --packages-select lite3_dashboard lite3_perception`: dashboard 75 tests, 0 failures; perception 766 tests, 0 failures, 10 skipped (bag gates without bag paths, as before)
- Open: deploy to the NUC; D-H1, D-H2

## 2026-11-25 | tooling | Dashboard D-H1 (bag replay) run by the agent; two fixes
- By: Claude (agent), on Anton's instruction; the pass judgement is the owner's (HUMAN test)
- Changed: `ros_bridge.py`, `core/arena.py`, `ui/map_view.py`, `config/dashboard.yaml`: the robot pose falls back from `base_footprint` to `base_link` (`frames.robot_fallback`), and the map overlay names the frame used; Fit frames the robot, trail, hints, tasks and attention targets instead of the whole SLAM map; cell-map labels that are only "?" are not drawn. Tests: `test_robot_falls_back_to_base_link`, `test_fit_ignores_a_large_slam_map`, and the arena test now checks `base_footprint` is preferred.
- Why: D-H1 replayed walk B (`bags/walk_cells_B_2026-11-23`) through the R5 mission replay (`test_bag_mission.py`, VLM replies `~/perception_logs/2026-11-24_R5_B_boxes2/replies.jsonl`, domain 42, localhost only), with the real dashboard offscreen on the same domain in `--local` mode (no robot contact), saving screenshots every 30 s and its state every 2 s with the bag clock. First run: no robot pose at all, since `base_footprint` comes from mission_nav's `odom_bridge`, absent in a perception-only replay (and on the robot whenever navigation is down). Second run: pose present, but Fit zoomed to the 37 x 37 m SLAM map (the lidar maps the hall), leaving the arena an unreadable cluster.
- Tests: `colcon test --packages-select lite3_dashboard`: 77 tests, 0 failures. D-H1 evidence (third run, with the fixes), compared with `docs/perception/truth/walk_cells_B_2026-11-23/truth.yaml`:
  - Robot cell at the truth stops: 27 of 30 stops match. The 3 mismatches: (0, 2) at 117-125 s shown as (1, 2) with x = 0.54 m, 3 cm past the 0.51 m boundary (map drift on walk B); (2, 0) at 195-198 s shown as (3, 0): that stop is the curtain push, the robot moving through into (3, 0). The dashboard draws the TF as RViz would.
  - Scene labels on the map: workshop (0, 1), clinic (0, 2), kitchen (3, 2), market (4, 2), as truth. Final tasks M01-M05 as truth (dry run). QR text "My friend is in the market." shown. Map drawn from the second message on.
  - Hints shown at truth features: terrain (1, 0), (1, 1), (2, 1), (3, 0); curtain on the (2, 0)/(3, 0) side; stairs (4, 1); final tape. Also perception's false hints (for example terrain (0, 0), curtains (2, 0)/(2, -1) and (3, 0)/(3, -1), stairs (5, 0) at 0.56): shown as published, which is the dashboard's job; they are perception findings, not dashboard faults.
  - The R5 gate itself passed in run 1 and failed in runs 2 and 3 only on the known stairs-window race (query of (4, 0) at 215.0-215.1 s, just after the injected ON_STAIRS at 215.0 s; open item of 2026-11-25). Scenes 4 of 4 and all final tasks right in all three.
  - Evidence: `~/perception_logs/2026-11-25_D-H1_dashboard_walkB/` (screenshots `shot_*.png`, `final_cell_3_2.png`, `final_hints.png`, `final_scenes.png`, `states.jsonl`, `replay.txt`, the recorder script).
- Open: owner's judgement of D-H1 from the screenshots (RViz comparison not done: the agent cannot view RViz); the stairs-window race at (4, 0) (perception, pre-existing); D-H2 on the robot

## 2026-11-25 | tooling | perception/dashboard-dh1 merged to main
- By: Claude (agent), on Anton's instruction
- Changed: fast-forward of main to the D-H1 fixes (9ad8d20 plus this entry); main had not moved, so the AUTO tests run on 9ad8d20 (dashboard 77, 0 failures) stand, not re-run
- Why: owner asked to merge after the agent-run D-H1 replay; the owner's D-H1 judgement and D-H2 are still open
- Tests: as above
- Open: D-H1 judgement, D-H2 on the robot

## 2026-11-26 | P7 | Side views dropped once a scene is known; detector on the workstation via bringup.sh
- By: Claude (Anton agreed both recommendations of the run1/run2 bag review, 2026-11-26, and asked for them to be implemented)
- Changed:
  - Side views (spec 10.7): `core/cell_map.py` `CellMap.scene_known()` (the resolved scene, else the assigned box scene, else the top non-none scene of any counted VLM answer); `reporter_node.py` sends no lost-camera SECOND_VIEW for a cell whose scene is known, and cancels a live one when a scene result or a box assignment makes it known; `perception.yaml` `blind_view_until_scene: true`.
  - Workstation detector (spec 6.8): `tools/bringup.sh` `up --workstation` (adds `compute:=workstation`; stops before starting anything unless `/detector` answers with this machine's commit; after start-up checks `/perception/detections/front` has a rate whenever image_relay runs) and `bringup.sh workstation` (the detector in the foreground on the workstation, warning on a domain other than 9 or `ROS_LOCALHOST_ONLY=1`); `plans/BRINGUP_QUICK.md`; spec 6.8, 10.7.
- Why:
  - run2 (2026-11-25, `run2_101055`, front camera only): the reporter asked for left and right views of (-1, 0) at 559.8 s; the cloud VLM named it a clinic at 561.6 s and the box scene was assigned at 563.2 s, yet the robot spent 22 s on two detours, the first spinning its rear into a wall (Luke). Owner chose "once a scene is known" over "once resolved": with `scene_source: boxes` a cell resolves only at 15 box votes, so a rule on resolution would not have changed run2. Rejected: no side views at all in front-only mode (side walls of queried cells would go unseen).
  - run2 CPU: load average 18 with both stacks, the detector about 120% of a core; Nav2's controller missed 10 Hz 90 times. Owner decision: competition runs use the workstation detector. A flag, not the default, so a run without the workstation still works.
- Tests:
  - `pytest test/test_cell_map.py test/test_hints.py test/test_reporter_node.py` (domain 83, localhost): 64 passed, 3 new cell-map and 3 new reporter tests (cancel on a known scene; no request for a cell with a known scene, still queried; behaviour unchanged with `blind_view_until_scene: false`). flake8 clean.
  - `bash -n tools/bringup.sh`; `bringup.sh workstation` on the dev machine (domain 83, localhost only): warnings for both, detector started, `ros2 param get /detector build_commit` = HEAD (`3a69899`), the comparison `up --workstation` makes. `up --workstation` itself not run here (it starts navigation).
- Open:
  - HUMAN on the robot: `up --workstation` with the detector on the workstation over RI_network; record the NUC's load (`rr cpu`), detection latency (lidar_fusion stats) and relay rate. Relay bandwidth and latency over Wi-Fi were UNVERIFIED since P2 (2026-11-20) and still are.
  - A Wi-Fi drop mid-run stops all front detections (QR crops, hints, survivor votes) until it returns; there is no fallback to the onboard detector during a run.
  - Not changed: the final M03 answer reusing M05's survivor, and the course server's HTTP 429 "group_busy" in run2 (both from the same bag review).

## 2026-11-26 | P7 | Side views and workstation detector merged to main
- By: Claude; Anton told Claude to merge (2026-11-26)
- Changed: `main` fast-forwarded `683750c` -> this commit (branch `perception/side-view-and-workstation`): `3a69899` (side views dropped once a scene is known), `9987937` (`bringup.sh --workstation`, `bringup.sh workstation`, docs), this entry.
- Tests: as in the previous entry; `main` had not moved, so the AUTO tests were not re-run.
- Open: the HUMAN robot test of `up --workstation` (previous entry).

## 2026-11-26 | tooling | Guide: bring-up with the detector on the workstation, from the dashboard
- By: Claude (agent), on Anton's request for a markdown guide
- Changed: new `docs/perception/plans/BRINGUP_WORKSTATION_DASHBOARD.md` (linked from `BRINGUP_QUICK.md`); `lite3_dashboard/config/dashboard.yaml` three commands: `bringup.sh up --workstation` and `up --no-side-cameras --workstation` (Bring-up tier), `up --workstation -- dry_run:=false` (Live scoring tier, typed `LIVE`); `test_commands.py` checks them
- Why: the dashboard had no button for `--workstation` and no free-text command, so the guide's main step would have needed a terminal. The workstation itself stays a terminal step (dashboard plan 3.7: workstation ssh deferred). In workstation mode the camera view reads the debug images of the workstation detector, which the laptop on the cable cannot reach; the guide says so, and gives a Wi-Fi config copy (`hosts.nuc.address` 192.168.10.79) for when images are needed.
- Tests: `colcon test --packages-select lite3_dashboard`: 78 tests, 0 failures (1 new)
- Open: UNVERIFIED: laptop ROS discovery over RI_network (192.168.20.x to 192.168.10.x); the NUC on RI_network while the laptop uses the cable; the workstation path on the robot (previous entries); dashboard D-H2 not run

## 2026-11-26 | tooling | Workstation bring-up guide and dashboard buttons merged to main
- By: Claude; Anton told Claude to merge (2026-11-26)
- Changed: `main` fast-forwarded `794fb00` -> this commit (branch `perception/workstation-guide`): `0d4ccd7` (guide, three dashboard commands, test), this entry
- Tests: as in the previous entry; `main` had not moved, so the AUTO tests were not re-run
- Open: as in the previous entry

## 2026-11-26 | tooling | Lab alias definitions verified (lite3_eai, lite3_xai)
- By: Claude (agent); Anton pasted the four `lite3_*` aliases from the robot's `~/.bashrc`
- Changed: `plans/PLAN_DASHBOARD_PERCEPTION.md` section 3.4 (table of the four aliases) and section 7 (no longer UNVERIFIED)
- Why: the dashboard's Robot mode buttons run these aliases. Verified: each is `ros2 topic pub /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: <code>, type: 0}" --once`, with `lite3_auto` `0x21010C03`, `lite3_manual` `0x21010C02`, `lite3_eai` `0x21010528` (enter AI), `lite3_xai` `0x2101052B` (exit AI). The AI codes match mission_nav spec 2.7, so the presumption in the plan was right. No code change: the dashboard runs the aliases by name.
- Tests: none (documentation)
- Open: running the aliases through `bash -ic` over ssh is still UNVERIFIED (dashboard D-H2 step 2)

## 2026-11-26 | tooling | Dashboard ssh side confirmed on the robot; workstation guide corrected for WSL NAT
- By: Claude (agent); confirmation by Anton
- Changed: `plans/BRINGUP_WORKSTATION_DASHBOARD.md`: the laptop on RI_network Wi-Fi (`192.168.10.79`; on 26 Nov the cable address did not answer); the dashboard opened by `deploy_robot.sh` step 6 (mission_nav, `1e54458`), or by hand with a Wi-Fi config copy; each check gets an ssh equivalent (`bringup.sh check`, `rr status`, `rr perception status`) for when the ROS views are empty; a troubleshooting row for empty ROS views; verified / not verified list
- Why:
  - Verified (Anton, 2026-11-26): bring-up and Auto mode run from the dashboard's buttons on the robot. Auto mode runs `lite3_auto` through `bash -ic` over ssh, so alias execution over ssh is no longer UNVERIFIED (open item of the stage 1 entry and of the alias entry above).
  - Verified (mission_nav history, 2026-11-26, `563ea0b`): with WSL NAT networking the robot's ROS topics do not reach the laptop, so the dashboard's ROS views stay empty while its ssh side works; fix is WSL mirrored networking (owner's decision, Windows setting). The guide had leaned on the Health tab, the map and the Alerts tab for its checks, and marked laptop ROS discovery UNVERIFIED.
- Tests: none (documentation)
- Open: the ROS views with mirrored networking; the camera view in workstation mode (needs topics from the workstation too); the rest of D-H2 (ROS views, stage 3 steps 9-11)

## 2026-11-26 | tooling | Alias definitions and guide correction merged to main
- By: Claude; Anton told Claude to merge (2026-11-26) after confirming the dashboard on the robot
- Changed: `main` fast-forwarded `4189df9` -> this commit (branch `perception/ai-aliases-verified`, rebased onto mission_nav's dashboard-deploy commits, which touch only mission_nav files): `88f7038` (alias definitions), `937bec6` (workstation guide for Wi-Fi and empty ROS views), this entry
- Tests: documentation only; none
- Open: as in the previous entry

## 2026-11-26 | tooling | Dashboard: one-click commands, Survivors tab, panel without scrolling, map legend
- By: Claude (agent), on Anton's instructions
- Changed: `src/perception/lite3_dashboard/`: `ui/main_window.py` (one-click `_press`, amber marking of failed preconditions, column layout of the command groups, Survivors tab, Legend drop-down), `core/commands.py` (no confirmations; optional `short` button text), `core/preconditions.py` (informative only), `core/media.py` (`SurvivorLog`), `ros_bridge.py` (survivor sightings from `/perception/located`, person answers from `/perception/scene_results`), `ui/media_panels.py` (`SurvivorsTab`), new `ui/legend.py`, `config/dashboard.yaml` (`short` texts, `survivors` block); plan section 14
- Why: owner: "one click should run the relevant command" (no reason, no confirmation, no typed word), a survivor tab like the QR tab, no scrolling for buttons, and a legend for the map colours. Preconditions now inform instead of block; rejected: keeping a confirmation for GO and LIVE (owner asked for none). The tier lock went with them, so a running bring-up does not block `down`.
- Tests: `colcon test --packages-select lite3_dashboard`: 82 tests, 0 failures. New: one-click GO with failed preconditions runs with notes and refuses a second press without a dialog; every button visible with no vertical or horizontal scrolling at 1900 x 1060; legend has one row per entry; Survivors tab per-cell row with its task; `SurvivorLog` unit test; bridge test for survivors. Test changes approved by the owner's instruction: `test_commands.py` no longer asserts the GO/LIVE confirmations (it checks the tiers instead).
- Open: none

## 2026-11-26 | tooling | perception/dashboard-ux merged to main
- By: Claude (agent), on Anton's instruction
- Changed: fast-forward of main to 2ca11f4 (one-click commands, Survivors tab, command panel without scrolling, map legend) plus this entry; main had not moved, so the AUTO tests run on 2ca11f4 (dashboard 82, 0 failures) stand, not re-run
- Why: owner asked to merge after reviewing the screenshots
- Tests: as above
- Open: none

## 2026-11-26 | P7 | No-side-camera contingency: LIVE bring-ups and a check without side cameras
- By: Claude (agent), on Anton's instruction
- Changed: dashboard `config/dashboard.yaml`: `bringup_up_no_side_live` (`bringup.sh up --no-side-cameras -- dry_run:=false`) and `bringup_up_workstation_no_side_live` (`... --no-side-cameras --workstation -- dry_run:=false`), both LIVE tier; `bringup_check_no_side` (Read). `tools/bringup.sh`: `check [--no-side-cameras]`, where missing side cameras are a warning as in `up --no-side-cameras`. New `test/test_bringup_script.py`.
- Why: if the side cameras die on the day, the only LIVE bring-ups ran the full preflight, which fails on unopenable `/dev/camera1|2`, so there was no way to score for real without side cameras; and `bringup.sh check` always failed then. Verified on Humble that `ros2 launch` takes the last `dry_run:=`, so `-- dry_run:=false` overrides the `dry_run:=true` bringup.sh (and `rr perception up`) put first; no change to the start-up path itself.
- Tests: `test_bringup_script.py` 2 passed (stand-in workspace, ros2 and curl stubbed: missing side cameras FAIL by default, WARN with `--no-side-cameras`); perception flake8 and pep257 pass; dashboard `colcon test`: 83 tests, 0 failures (new `test_no_side_camera_contingency`; the no-scrolling check still passes with the Bring-up group at 6 rows).
- Open: the new LIVE buttons need only the dashboard updated on the laptop; `check --no-side-cameras` needs a deploy of this commit to the NUC

## 2026-11-26 | P7 | perception/no-side-live merged to main
- By: Claude (agent), on Anton's instruction
- Changed: fast-forward of main to 7ecdf4c (LIVE bring-ups and a check without side cameras) plus this entry; main had not moved, so the AUTO tests run on 7ecdf4c (dashboard 83, 0 failures; test_bringup_script 2 and perception lint) stand, not re-run
- Why: owner asked to merge; contingency for dead side cameras on the day
- Tests: as above
- Open: deploy to the NUC for `bringup.sh check --no-side-cameras`; update the dashboard on the laptop

## 2026-11-26 | P2 | Guide for recording the overlay bag after a mount change
- By: Anton (request); Claude Code (agent)
- Changed: new `docs/perception/plans/RECORD_OVERLAY_BAG.md`.
- Why: the side-camera mounts are being swapped, so the extrinsics need a new overlay bag and fit. The guide makes the 20 Nov procedure (PLAN_P2 A.5) repeatable and adds the lessons since: a fixed 120 s schedule (4 poses, 20 s still each) so the `--times` are always `5 12 35 42 65 72 95 102`; pre-recording checks (device permissions, topic rates, `/tf_static`, left/right with `side_check.py`); scene rules from the 20 Nov curtain frames and walk B's wall-top-only fit; tape xyz and an inclinometer pitch as the starting guess, since the fit is a local search; acceptance criteria for the fit before `--write`.
- Tests: none (documentation).
- Open: the recording and fit after the mount swap.

## 2026-11-26 | P2 | Merged the overlay-bag guide
- By: Anton (instruction); Claude Code (agent)
- Changed: `perception/overlay-bag-guide` fast-forwarded to `main` at `2b6910c`; branch deleted (it was never pushed).
- Why: Anton asked to merge.
- Tests: none (documentation only; main had not moved, so no re-run).
- Open: none.

## 2026-11-26 | P7 | Operator finish: /perception/finish and the dashboard FINISHED button
- By: Claude (agent), on Anton's instruction
- Changed: `lite3_perception`: reporter `finish_service` (`/perception/finish`, `std_srvs/Trigger`) calls the existing `_final_submissions` (once; a second call answers "already made"); `config/perception.yaml` `finish_service`; `package.xml` depends on `std_srvs`; `tools/bringup.sh finish` calls the service (fails on no answer in 10 s or `success` not true). `lite3_dashboard/config/dashboard.yaml`: `finish` button (mode tier, allowed in a run, `bringup.sh finish`). Spec 11.4 sentence. New `docs/perception/proposals/2026-11-26_operator_finish_launch_align/README.md` for mission_nav.
- Why: the owner wants FINISHING and LAUNCH_ALIGN triggerable from the dashboard. Only mission control publishes `/mission/state`, and no branch enters LAUNCH_ALIGN or gates `/launch_seq/cmd_vel` yet, so the state changes need mission_nav services (proposal for Luke: `/mission_nav/finish`, `/mission_nav/launch_align`, a gated `/cmd_vel/launch` mux input, two SPEC 7.3 additions). Until then the button flushes perception's submissions on its own, so the reports go out whatever mission_nav does. Rejected: the dashboard publishing `/mission/state` itself (a second publisher; mission control would overwrite it and keep driving).
- Tests: lite3_perception `pytest test/test_reporter_node.py test/test_bringup_script.py test/test_flake8.py test/test_pep257.py`: all passed (reporter tests, including new `test_finish_service_submits_remaining`: the service flushes in MANUAL and a second call answers "already made"; `test_bringup_script.py` 4, including 2 new for `finish`; flake8, pep257). `colcon test --packages-select lite3_dashboard`: 84 tests, 0 failures (new `test_finish_button`; the no-scrolling check passes with the extra button).
- Open: deploy to the NUC (the service needs the new reporter; the button needs the new dashboard on the laptop). Mission_nav proposal not yet agreed; once merged, add `{rr: finish}` to the button and a LAUNCH ALIGN button (proposal section 7).

## 2026-11-26 | P7 | perception/operator-finish merged to main
- By: Claude (agent), on Anton's instruction
- Changed: fast-forward of main to 2170141 (`/perception/finish`, `bringup.sh finish`, dashboard FINISHED button, mission_nav proposal) plus this entry; branch deleted (never pushed)
- Why: owner asked to merge and push
- Tests: main had not moved, so the AUTO tests run on 2170141 (reporter and bringup script tests, lint; dashboard 84, 0 failures) stand, not re-run
- Open: deploy to the NUC and update the laptop dashboard; proposal to Luke

## 2026-11-26 | P7 | Scoring endpoint per arena (task_report_A / task_report_B) and the dashboard arena selector
- By: Claude (agent), on Anton's instruction
- Changed: `config/competition.yaml` `scoring` is now `urls: {A: .../task_report_A, B: .../task_report_B}` with `arena: A`; `core/competition.py` parses it (`scoring_urls`, `scoring_arena`, `scoring_url_for()`), still accepts a single `scoring.url` (old truth-walk copies). `scoring_client` parameter `arena` (`config/perception.yaml`, '' = the file's default; an arena with no endpoint refuses to start); its start-up log line carries `arena=<X>`. `perception.launch.py` launch argument `arena`. `tools/score_check.py --arena`. Dashboard: `scoring.arenas` / `default_arena` in `dashboard.yaml`, a "LIVE scoring arena" A/B selector beside the practice switch, the four LIVE bring-ups pass `arena:={arena}` (`{arena}` is a new context name), the slow probe reads `arena=` from the perception log and the status shows `scoring LIVE A`, amber with "(selector B)" if the running arena differs from the selector. Spec 13.4 and 14, `plans/BRINGUP_QUICK.md`.
- Why: organiser notice of 26 Nov: in practice, post to the endpoint of the arena in use (A left, B right, facing the canteen); in competition either endpoint is evaluated. Practice may be in A or B depending on which is free, so the arena is picked per bring-up, not edited in the YAML. Payload format unchanged (already the seven keys in the notice's order). Rejected: duplicating the LIVE buttons per arena (eight red buttons); a typed parameter field (a typo would only fail at start-up on the NUC).
- Tests: lite3_perception `pytest`: test_competition 49 (new: arena endpoints, single url has no arenas, shipped A/B, five rejected scoring shapes), test_scoring 43, test_scoring_client_node 18 (new `test_arena_selects_endpoint`: arena B posts to `/task_report_B`, arena C refuses to start; default posts to `/task_report_A`), test_reporter_node 23, test_scene_query_node 14, test_tasks 23, test_validation 18, test_contract_samples 70, test_vlm_backends 20, test_qr_text 14, test_cell_map 17, test_bringup_script 4; `colcon test -k "flake8 or pep257"` 2 passed; `ros2 launch ... --show-args` lists `arena`. `colcon test --packages-select lite3_dashboard`: 85 tests, 0 failures (new `test_live_bringups_take_the_arena`; probe and window tests extended).
- Open: not yet tried against the real server (this machine is not on RI_network): run `score_check.py --practice --arena A` (and B) before competing, as the notice asks. Deploy to the NUC and update the laptop dashboard. Shared `docs/SPEC.md` lines 47 and 167 still name `/task_report`: change proposed to the owners, not made.

## 2026-11-26 | P7 | perception/task-report-arena merged to main
- By: Claude (agent), on Anton's instruction
- Changed: rebased onto origin/main 4cd3a49 (mission_nav docs only, no shared paths), fast-forward of main to 3904bd4 (per-arena scoring endpoint, dashboard arena selector) plus this entry; branch deleted (never pushed)
- Why: owner asked to merge and push
- Tests: re-run after the rebase: `colcon test --packages-select lite3_dashboard` 85, 0 failures; pytest test_competition 49, test_scoring 43, test_scoring_client_node 18, test_bringup_script 4, all passed
- Open: mission_nav's `docs/mission_nav/plans/PATCH_D3_DASHBOARD.patch` (made against 4cd3a49) no longer applies plainly: `git apply --3way` applies all files but `ui/main_window.py`, which conflicts with the arena selector and needs a manual merge. Deploy to the NUC and update the laptop dashboard; `score_check.py --practice --arena A|B` on RI_network; shared `docs/SPEC.md` `/task_report` lines still to change by agreement

## 2026-11-26 | tooling | Dashboard: best-effort map and tf, a new run clears the last one, Status tab
- By: Claude Code (Luke's agent, mission_nav), as a patch; reviewed and approved by Anton 2026-11-26 (Status tab kept; survivor cells cleared on a new arena frame, QR and scene logs kept; entry wording unchanged), applied by Anton's agent with `git apply --3way` onto `main` `743deb0` (one conflict, the Qt import line, merged with the arena selector's `QComboBox`; `test_status_tab` also checks the scoring row shows the arena). Originally (overnight plan D3, `docs/mission_nav/plans/PATCH_D3_DASHBOARD.patch`); rebased onto `main` `77fafc0`. The overnight version's one-confirmation dialogs, button groups, plain labels, Pause/Continue and Robot mode buttons are dropped: Anton's one-click commands, column layout, short labels and mode buttons on `main` cover them.
- Changed: `src/perception/lite3_dashboard/`:
  - `ros_bridge.py`: `/tf` (depth 100), `/map` (newest only) and `/rosout` read best effort and volatile, so the robot's writers never wait for the laptop's acknowledgements over Wi-Fi (mission_nav run6 and run7: odom_bridge's transform 7 to 14 s late while the dashboard was connected; likely cause, not proven). `/tf_static` stays reliable and latched. A best-effort reader does not get the latched last map, so one reliable latched `/map` subscription takes it at start and is destroyed at the next tf tick.
  - `core/arena.py` `on_arena_frame`, called from the tf timer: a new `map -> arena` (moved more than 5 cm or 2 degrees, i.e. the robot software was started again) clears the last run's map, trail, robot pose, hints, attention, features, markers, path and results, with an alert. Before, they were drawn in the new run's frame (mission_nav run6: "residual pose data" at the start). `core/media.py` `SurvivorLog.clear()`, called at the same time (its cells are in the old run's frame); the QR and scene logs are kept (timestamped, not drawn on the map).
  - `ui/main_window.py`: Status tab after Cell: every status-bar field in full with its name and tooltip text, and the latest `rr status` output with a Refresh button (runs the `rr_status` command, one click).
- Tests: `test_arena.py` +1 (a new arena frame clears the last run; the same frame within tolerance does not), `test_media.py` (survivor log cleared), `test_window.py` +1 (Status tab after Cell, one row per status-bar field, `rr status` output shown after Refresh); `test_bridge.py` unchanged and passing (the latched map still arrives). Run on the applied branch: `colcon test --packages-select lite3_dashboard` 87 tests, 0 failures (85 on main + 2 new; flake8, pep257 and test_bridge included).
- Open: HUMAN: during a run over Wi-Fi, the map and robot pose keep updating and the robot's `/tf` stays fresh with the dashboard connected; a `rr restart` clears the map and trail with the alert.

## 2026-11-26 | tooling | perception/dashboard-ops (mission_nav's D3 dashboard patch) merged to main
- By: Claude (agent), on Anton's instruction
- Changed: fast-forward of main to 565d018 (best-effort map and tf, clearing the last run on a new arena frame, Status tab; Anton's approvals in that entry) plus this entry; branch deleted (never pushed)
- Why: owner approved the patch and asked to merge
- Tests: main had not moved since the AUTO run on 565d018 (`colcon test --packages-select lite3_dashboard` 87 tests, 0 failures), so not re-run
- Open: HUMAN H5 with Luke on the next robot run (map and pose keep updating over Wi-Fi; odom -> base_footprint under about 0.1 s old with the dashboard connected; `rr restart` clears the map and trail with the alert; Status tab shows `rr status` after Refresh; record a screenshot and the tf ages). Update the laptop dashboard; nothing changes on the NUC
## 2026-11-26 | P7 | Publishing-mode launch argument (synchronous by default); two timing-dependent scoring_client test checks fixed
- By: Claude (agent), on Anton's instruction
- Changed: `perception.launch.py` and `perception_workstation.launch.py`: launch argument `publication_mode` (`SYNCHRONOUS` default, `ASYNCHRONOUS`, `AUTO`; the values `rmw_fastrtps_cpp` 6.2.10 accepts), set as `RMW_FASTRTPS_PUBLICATION_MODE` for every node they start. `test_launch.py` checks every started process gets the default. `test_scoring_client_node.py` (P5 S2-S5 file): `test_invalid_payload_not_sent` skips health-probe records when it checks that the last exchange-log record is the invalid one, and waits for the INVALID alert; `test_rejected_not_retried_and_alerted` waits for the REJECTED alert. Spec section 4 "Publishing mode". Parked proposal `docs/perception/proposals/2026-11-26_async_publishing/README.md` (not sent).
- Why: QoS audit of streams leaving the NUC. Verified on our install that Humble publishes synchronously by default, so a send that blocks on a slow Wi-Fi reader stalls the publishing callback; asynchronous publishing moves the send to a per-process thread. Both modes pass the full suites, but the gain on the robot is unproven, so Anton chose to keep synchronous (lowest per-message latency, today's behaviour) the day before the competition, with asynchronous opt-in. The mission_nav proposal (async for its nodes, keeping locomotion_manager's shutdown zeros synchronous) is parked until H5 shows whether the tf lag survives the D3 reader-side fix. Test change approved by Anton (AGENTS.md 4.4): the old checks assumed an order between independent streams (the probe thread's first health record against the submission's record; the status topic against the alerts topic) and failed 10/20 synchronous and 6/20 asynchronous when the test ran alone. The criteria are unchanged: the invalid payload is logged and never sent, and the alert is raised, within the same 5 s wait as the file's other checks. No node code changed.
- Tests: with `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS`: `colcon test --packages-select lite3_perception lite3_dashboard`: dashboard 87, 0 failures; perception 786, 1 failure (`test_invalid_payload_not_sent`, the race above), 10 skipped (bag tests: `LITE3_BAG_WALK_CELLS` not set; not a pass). After the fix: the two tests 30 runs alone in each mode, 0 failures; `test_scoring_client_node.py` 18 passed in each mode; `colcon test -k "test_launch or flake8 or pep257"` 10 passed (launch test with the SYNCHRONOUS default).
- Open: bag tests not run in asynchronous mode; asynchronous on the robot (tf age, relay and detection latency, with the dashboard over Wi-Fi) only if H5 still shows lag

## 2026-11-26 | P7 | perception/qos-async merged to main
- By: Claude (agent), on Anton's instruction
- Changed: fast-forward of main to 5cb419c (publication_mode launch argument, synchronous default; two timing-dependent scoring_client checks fixed; parked async-publishing proposal) plus this entry; branch deleted (never pushed)
- Why: owner asked to merge
- Tests: main had not moved since the rebase onto 3ab9b05 (which added only a history entry), so the AUTO results in the previous entry stand, not re-run
- Open: bag tests in asynchronous mode (needs LITE3_BAG_WALK_CELLS); deploy to the NUC (launch files) and update the laptop dashboard; the async proposal for mission_nav stays parked unless H5 still shows tf lag

## 2026-11-26 | P7 | Start-cell reset, reporting only after GO, operator reporting switch
- By: Claude (agent), on Anton's instruction (branch `perception/arena-reset`)
- Changed:
  - `lite3_perception`: new `core/reporting_gate.py` (closed until GO, then operator-set; evidence counts only if stamped at or after the latest opening). Reporter: subscribes `/mission/start` (mission control's latched start, `mission_start_topic`), fallback start on the first state outside UNKNOWN, PAUSED and MANUAL (`start_on_mission_state`), `reporting_service` `/perception/set_reporting` (`std_srvs/SetBool`), latched status `reporting_topic` `/perception/reporting` plus an alert per change; while closed it drops located detections, QR decodes and scene results, sends no cell query, scene box or view request, and drops the pass in progress; the run clock (`run_deadline_s`) starts at GO (or the operator's first ON before GO) instead of the first state outside UNKNOWN/PAUSED. `report_before_start` parameter and launch argument (false in `perception.launch.py`, true in `perception_bag.launch.py`: the walk bags have no GO). `tools/bringup.sh`: `up` saves its options and arguments to `~/mn_logs/bringup_last_up.sh`; new `reset [--after-run]` (stop perception's nodes only, `rr restart` with the saved nav arguments, start `perception.launch.py` again with the saved perception arguments, output checks; refused once the running stack logged "mission start announced"); new `reporting on|off|status`; `status` shows the reporting state. Spec 10.8 table, new 10.10, 11.4 (run clock, reset paragraph).
  - `lite3_dashboard`: RESET (start cell) button (stack tier, `bringup.sh reset`); Reporter OFF (carrying) and Reporter ON buttons (mode tier, allowed in a run); status-bar and Status-tab field `reporting` from `/perception/reporting` (green on, amber off, grey waiting); on the reset's `== perception nodes start` line the dashboard clears its map, trail, tasks, run start, scenes, QR and survivor logs (`ArenaState.clear_run`, `RunModel.clear_run`, `ScenesAndQr.clear`).
  - `plans/BRINGUP_QUICK.md` steps 5 (reset) and 6 (carrying), `plans/BRINGUP_WORKSTATION_DASHBOARD.md` 5a and the run notes.
- Why: start protocol (Anton): bring-up just outside the arena, robot carried onto the start cell and stood up, then a clean slate before GO. Restarting perception's nodes rather than adding a reset service to each: nothing is read back from disk at start, so a relaunch is a guaranteed empty state (as spec 11.4 already planned for restarts), and the camera drivers stay up. Navigation already has its predefined restart (`rr restart`: new SLAM map, new `map -> arena` where the robot stands); reset calls it unchanged, no mission_nav file touched. Reporting gated until GO so setup and the operators are not reported; the operator switch for carrying the robot during a run. Decisions taken by the agent (owner to confirm): GO clears an OFF set before GO (a switch left off would lose the run), an OFF after GO stays across a second `rr go`; MANUAL does not open the gate by itself (the robot may be in manual before GO), so a run driven entirely by hand needs Reporter ON; hints are gated too (the robot's pose while carried is not where it will walk); the dashboard has no button for `reset --after-run` (one misclick mid-run would move cell (0, 0)). Rejected: clearing the dashboard at the press (the old stacks still publish for a few seconds) and at the end (it would wipe the new reporter's latched reports).
- Tests (ROS_DOMAIN_ID 57-59, ROS_LOCALHOST_ONLY=1): `colcon test --packages-select lite3_perception lite3_dashboard`: dashboard 91 tests, 0 failures (87 + 4 new: reset clears at the marker and not before, reporting field, `clear_run` in the same frame, scenes/QR clear; the no-scrolling check passes with the 3 new buttons); perception 806 tests, 1 failure, 10 skipped (bag tests: `LITE3_BAG_WALK_CELLS` not set; not a pass). The failure is `test_detector_node::test_front_rate_rises_while_left_is_silent` (detector untouched; a rate check under the load of the full run): passes alone (1 passed). New: `test_reporting_gate.py` 8; `test_reporter_node.py` +4 (nothing collected or queried before GO; operator OFF drops the carry and frames from it that arrive after ON; EXPLORING opens the gate, PAUSED and MANUAL do not; ON before GO opens it): 27 passed; the existing 23 run with `report_before_start=True` (the bag-replay setting; their criteria unchanged). `test_bringup_script.py` +8 (reset refused without a saved up and after GO; reset stops only perception's nodes, keeps the side cameras, runs `rr restart` with the saved nav arguments before starting `perception.launch.py` with the saved perception arguments; `--after-run`; `reporting on|off|status`): 12 passed. flake8 and pep257 pass; `ros2 launch ... --show-args` lists `report_before_start` (false; bag launch true). One per-file rerun of `test_reporter_node.py` under the parallel load of a second run had 1 failure, and it passed alone (27 passed) and in the full run.
- Open: HUMAN on the robot: `bringup.sh up` outside the arena, carry in, `reset` (or the dashboard button): `RESET DONE`, the map starts at the robot, `arena -> base_link` at about (0, 0), `reporting waiting for GO`; after `rr go`, `reporting on`; Reporter OFF / ON during a walk, no survivor of the carriers. `/mission/start` is not yet in the shared contract (`docs/SPEC.md` 7.1; mission_nav spec "Mission start": proposed, needs both owners); the state fallback covers a lost message. Deploy to the NUC and update the laptop dashboard.

## 2026-11-26 | P7 | /mission/start in the shared contract
- By: Claude (agent), on Anton's instruction; Luke agreed (Anton, 2026-11-26)
- Changed: shared `docs/SPEC.md` (separate commit, shared paths only): 7.1 row `/mission/start` (`std_msgs/Header`, mission_nav -> perception and laptop, reliable, transient local, keep last 1), 7.3 mission-start row, 11 changelog line. Perception: `contract_qos.MISSION_START` (the reporter subscribes with it instead of reusing `MISSION_STATE`, same profile), `test_contract.py` expects it; spec 10.10 cites the contract instead of mission_nav's proposal.
- Why: perception's reporting gate (10.10) depends on the topic, which mission control has published since 2026-11-23 but was only proposed in the mission_nav spec.
- Tests: `pytest test/test_contract.py test/test_flake8.py test/test_pep257.py`: 17 passed (new `MISSION_START` QoS check included); `test/test_reporter_node.py`: 27 passed
- Open: mission_nav's spec ("Mission start": "Not yet in the shared contract ... proposed") and its `contract_qos` (`LATCHED` used for the topic) are Luke's to update; the profile is the same, so nothing breaks.

## 2026-11-26 | P7 | Dashboard LAUNCH ALIGN button
- By: Claude (agent), on Anton's instruction
- Changed: `lite3_dashboard`: `launch_align` button (`rr launch-align`, mode tier, allowed in a run), marked when the mission state is not FINISHING, MANUAL or PAUSED (`state_launch_alignable`) or nothing has come on `/launch_seq/status` (`launch_seq_seen`), with a note and a warning when auto mode was not requested from the dashboard (mission_nav's open issue 3: after teleop the robot ignores our output). `Snapshot.launch_seen`. `plans/BRINGUP_QUICK.md` step 6 and `plans/BRINGUP_WORKSTATION_DASHBOARD.md`.
- Why: since Luke's change of 2026-11-26 (`launch_align_on_arrival: false`; contract 7.3 corrected in the same session) the robot waits in FINISHING for the operator's command, so the dashboard needs it (proposal `2026-11-26_operator_finish_launch_align` section 7).
- Tests: `colcon test`-equivalent `pytest test` in `lite3_dashboard`: 92 passed (new `test_launch_align_states_and_launch_seq`; no-scrolling check with the extra button).
- Open: the FINISHED button still runs only `bringup.sh finish` (perception's submissions); the proposal's `{rr: finish}` step (stop the robot, FINISHING with the lock) is not added, pending Anton's decision. HUMAN: the button on the robot after an arrival.

## 2026-11-26 | P7 | FINISHED is one button: submissions, then rr finish
- By: Claude (agent), on Anton's decision ("one button is best")
- Changed: `tools/bringup.sh finish`: perception's `/perception/finish`, then `rr finish` (mission_nav's operator finish: robot stopped, FINISHING with the lock), the second whatever the first answered; fails if either did not answer `success=True` (`rr finish` itself always exits 0, so its answer line is read), with a FAIL line naming STOP or Manual takeover if the robot was not stopped. Dashboard `finish`: label, short text, note, `after` (LAUNCH ALIGN next), timeout 20 -> 30 s. Spec 11.4 sentence; both bring-up guides.
- Why: proposal section 7 planned `{rr: finish}` as a second dashboard step, but steps stop at the first failure, so a perception fault would have left the robot running; in the script both always run, and the terminal command is the same as the button.
- Tests: `pytest test/test_bringup_script.py`: 13 passed; dashboard `pytest test`: 92 passed; perception flake8 and pep257 pass. Changed with this approval (AGENTS.md 4.4): `test_finish_calls_the_reporter_service` now also checks that `rr finish` runs once, after the flush (its stand-in rr answers success); `test_finish_fails_without_success` also checks the robot is stopped when perception does not answer; new `test_finish_fails_when_the_robot_refuses`.
- Open: HUMAN on the robot: FINISHED during a run stops it in FINISHING with the lock, then LAUNCH ALIGN.

## 2026-11-26 | P7 | Agreed: LAUNCH_ALIGN only by the operator command; launch_seq's note applied
- By: Claude (agent), on Anton's instruction, from launch_seq's note (WS's agent, 2026-11-26)
- Decision: **agreed by Anton, Luke and WS (2026-11-26):** mission_nav enters STATE_LAUNCH_ALIGN only on the operator command `/mission_nav/launch_align`, never by itself on arrival (the team has setup to do between finishing and alignment). Records: mission_nav history 2026-11-26 "Owner decision: LAUNCH_ALIGN only on the launch_align command"; launch_seq history 2026-11-26 "Owner agrees"; Anton, relayed by WS and confirmed in this session.
- Changed: shared `docs/SPEC.md` (uncommitted, for Anton's `ALLOW_SHARED=1` commit): 7.3 "Launch handover" and section 10 in WS's wording; changelog row "Anton; Luke; WS". "Manual entry" keeps the entry from a finished STATE_FINISHING, which the agreed handover needs (the robot waits there for the command; mission control accepts it there, as the note says). The "Operator finish" row (perception proposal section 5) is taken out until WS states agreement, as the note asks; mission_nav's `/mission_nav/finish` and our FINISHED button work without it. Dashboard: camera view choice `launch` (`camera.topics.launch` `/launch_seq/debug/image/compressed`, best effort, only in LAUNCH_ALIGN), beside the status bar's `launch` field; `ros_bridge` `camera_topics`. `bringup.sh` output checks: WARN when `/launch_seq/status` has no publisher (no bring-up starts launch_seq yet).
- Why: launch_seq's note sections 1-3 and 5.
- Tests: dashboard `pytest test`: 92 passed (`test_bridge_stage3` now also selects `launch`: its own topic, sensor-data QoS, frames arrive); `test_bringup_script.py` 13, flake8 and pep257 pass.
- Open: WS's agreement to the Operator finish row and to `/mission/start` (both changelog rows name Anton and Luke only; AGENTS.md 3 asks all owners). Who starts launch_seq on the robot (note section 5: shared bring-up or `run_robot.sh`; owners to decide); until then start it by hand. launch_seq is not on `main`.

## 2026-11-26 | P7 | Operator-finish row agreed by all owners
- By: Claude (agent), on Anton's instruction
- Changed: shared `docs/SPEC.md` (uncommitted, for Anton's `ALLOW_SHARED=1` commit): 7.3 "Operator finish" row restored (wording as proposed, perception proposal 2026-11-26 section 5) and a changelog row "Anton; Luke; WS".
- Why: WS agreed (relayed by Anton, 2026-11-26). Perception's FINISHED button relies on `rr finish` behaving as the row says.
- Tests: none (documentation)
- Open: WS's agreement to `/mission/start` (its changelog row names Anton and Luke).

## 2026-11-26 | P7 | perception/arena-reset merged to main (owner override of the HUMAN tests)
- By: Claude (agent), on Anton's instruction ("merge to main")
- Changed: rebased onto origin/main b7fdae3 (6 mission_nav commits, mission_nav paths only; `run_robot.sh` unchanged), fast-forward of main: start-cell reset, reporting gate and operator switch, MISSION_START QoS, LAUNCH ALIGN button, one-button FINISHED, launch_seq debug image and check, shared contract commit (`/mission/start`; launch alignment only by operator command; operator finish), plus this entry; branch deleted (never pushed)
- Why: owner asked to merge. Override logged (AGENTS.md 4.3): merged before the HUMAN tests on the robot (reset in the start cell, reporting switch during a carry, FINISHED, LAUNCH ALIGN)
- Tests: re-run on the rebased code (5fa0bc9): `colcon test --packages-select lite3_perception lite3_dashboard`: perception 808, 0 failures, 10 skipped (bag tests, `LITE3_BAG_WALK_CELLS` not set; not a pass); dashboard 92, 0 failures
- Open: the HUMAN tests above; deploy to the NUC and update the laptop dashboard; WS's agreement to `/mission/start` (changelog names Anton and Luke); who starts launch_seq on the robot
## 2026-11-26 | P2 | New side-camera mounts: tape xyz and the fit's starting guess
- By: Anton (measurements); Claude (agent)
- Changed: `config/calibration/extrinsics.yaml`: both cameras' `xyz` from Anton's tape after the mount swap (lens tip 220 mm behind the Livox centre, 80 mm off the midplane, 47 mm above the body top), converted with the Livox at [0.187, 0, 0.125] in `base_link` and the body top 7 cm below the Livox centre: [-0.033, +-0.080, 0.102]. `rpy_deg` reset to the starting guess [0, 0, +-90] (`RECORD_OVERLAY_BAG.md` step 5.1; no inclinometer pitch given); header and `source` updated, the pre-swap values kept in the header comment.
- Why: the old fitted rotations belong to the old brackets; the new overlay bag will be fitted from this guess.
- Tests: `pytest test/test_extrinsics.py`: 19 passed.
- Open: overlay bag and rotation fit (step 5.2-5.3). Until the fit, the published rotations are nominal, so lidar fusion on the side cameras is approximate.

## 2026-11-26 | P2 | Inclinometer pitch in the fit's starting guess
- By: Anton (measurement); Claude (agent)
- Changed: `config/calibration/extrinsics.yaml`: starting pitch left 8 deg, right 9 deg (lens down, REP 103 positive), roll 0, yaw +-90 unchanged; header and `source` updated.
- Why: the fit is a local search, so it should start from the measured pitch (`RECORD_OVERLAY_BAG.md` step 1.2).
- Tests: `pytest test/test_extrinsics.py`: 19 passed.
- Open: overlay bag and fit.

## 2026-11-26 | P2 | Side-camera rotations refitted on p2_overlay_2026-11-26 (new mounts)
- By: Anton (bag, tape, inclinometer); Claude (agent)
- Changed: `config/calibration/extrinsics.yaml` rotations: left [-1.0, 8.5, 90.0], right [-0.75, 11.0, -92.0] (roll, pitch, yaw deg); xyz unchanged from the 2026-11-26 tape [-0.033, +-0.080, 0.102]; header and `source` updated.
- Why: mounts swapped. Bag `p2_overlay_2026-11-26` (114.5 s, all 8 topics, `/tf_static` 4; side cameras about 60 Hz; lidar 5.8 Hz and front camera 6.6 Hz, arriving in bursts with gaps up to about 1 s, probably the recorder falling behind; enough for still frames). Fit `overlay.py --fit --times 5 12 35 42 65 72 95 102` from roll 0, inclinometer pitch (8 / 9 deg) and yaw +-90.
  - Left: score 0.1118 to 0.1130 (the inclinometer guess was already close). Single-frame fits: roll -6.0 to 1.25 (65 s the outlier), pitch 7.25 to 10.75, yaw 90.0 to 93.0. Overlays checked by eye on 5, 35, 65 and 95 s: the curtained table end, panel corner, cart frame and stanchions sit on their lidar depth edges.
  - Right: score 0.0863 to 0.0906. Single-frame fits: roll -0.75 to 2.25, pitch 8.5 to 11.5, yaw -92.0 to -99.0. A fit started at yaw -100.25 (the fit from the old pre-swap guess) stays there with a higher score (0.1008) and tighter single-frame yaw (-99.25 to -103.5, one frame at -105.5), but renders at yaw -92, -96 and -100 on 5, 42 and 95 s show -92 matching the stanchions, pillars and panel post, and -96 / -100 putting the lidar edges visibly left of them. Kept -92.
  - Deviation from `RECORD_OVERLAY_BAG.md` 5.2: neither camera meets "single-frame fits within about 1.5 deg" (pitch spread 3.5 deg left and 3 deg right; right yaw 7 deg); accepted on the overlays, pending Anton's approval. No frames dropped.
  - First fit run used the pre-swap values by mistake (the shared checkout had been switched to `main` by another session); discarded. The fit was then run from a separate worktree of this branch with `--extrinsics` given explicitly.
- Tests: `pytest test/test_extrinsics.py`: 19 passed.
- Open: owner approval of the right yaw choice and the spread deviation; merge; update and rebuild the NUC. Optional check on the robot: `overlay.py` export of a live short bag, or the detector's side-camera hints on known objects.

## 2026-11-26 | P2 | Side-camera pitch and yaw set by Anton from sweeps
- By: Anton (readings); Claude (agent)
- Changed: `config/calibration/extrinsics.yaml`: left [-1.0, 10.0, 90.0], right [-0.75, 10.25, -90.0] (roll, pitch, yaw deg); header and `source` updated. Replaces the fitted pitch and yaw of the previous entry (left 8.5 / 90, right 11 / -92); roll kept from the fit, xyz from the tape.
- Why: the fit's single-frame spread failed `RECORD_OVERLAY_BAG.md` 5.2 and its score preferred a wrong right yaw, so Anton read pitch and yaw by eye from 3x3 sweep grids (other angle held at the fit) at 5, 35, 65 and 95 s (`bags/overlay_sweep_1126/`). Readings: left pitch 10 (estimated), 10.5, 10 (estimated), 9.5, yaw 90 at all four; right pitch 10, 10, 10, 11, yaw -90 at all four. Values written are the means. Anton's decision: calibration is done this way from now on (fit first, then sweeps for him to read).
- Tests: `pytest test/test_extrinsics.py` (below, on the rebased branch).
- Open: update and rebuild the NUC.

## 2026-11-26 | P2 | perception/mount-refit merged to main
- By: Claude (agent), on Anton's instruction
- Changed: rebased onto origin/main 93c69a9 (arena-reset; no conflict), fast-forward of main to 87f710d (new side-camera tape xyz, inclinometer guess, fit, Anton's sweep readings) plus this entry; branch deleted (never pushed)
- Why: Anton asked to merge and push after checking the overlays and setting pitch and yaw himself
- Tests: on the rebased branch: `pytest test/test_extrinsics.py test/test_mount_fit.py` 26 passed, `test/test_side_cameras_launch.py` 23 passed
- Open: update and rebuild the NUC (`BRINGUP_QUICK.md` step 1) so `static_frames` publishes the new mounts

## 2026-11-26 | P9 | Course VLM only: Gemini removed from scene understanding; course server benchmark
- By: Claude (agent), on Anton's instruction
- Changed: `scene_query_node.py` course-only (any other name in `backends` or `box_backends` stops the node), no cost stats, `box_cooldown_s` replaces `cloud_cooldown_s`; `core/vlm_backends.py` without `GeminiBackend`, `response_schema`, `estimate_cost_usd` (moved to `tools/gemini_client.py`), `RawReply.server_s` (the server's `processing_time_s`); `core/competition.py` without `cloud_vlm` (`vlm.cloud` accepted and ignored, so truth-walk copies load); `core/scene_boxes.py` without `box_schema`, and `parse_items` unwraps a code fence and skips a non-list `box_2d`; reporter without `w_cloud`; `perception.yaml`: `backends: [course]`, cloud parameters removed, `box_backends: [course]`, `box_workers` 1, `scene_source: cells`, `scene_box_requests_topic: ""` in reporter and scene_query; `competition.yaml` without `vlm.cloud`; `bringup.sh` loads no key; `vlm_eval.py`, `hazard_eval.py`, `scene_boxes.py` course-only; `gemini_label.py`, `relabel_terrain.py` use `tools/gemini_client.py`. New `tools/course_vlm_bench.py`, `core/vlm_bench.py` (spec 12.5). Spec 1, 3, 6.4, 7, 10.4, 10.9, 12.2, 12.4, 12.5, 14. `SceneResult.msg` comment. Plan `plans/PLAN_COURSE_VLM_ONLY.md`; shared-spec proposal `proposals/2026-11-26_course_vlm_only/`.
- Why: rule update (Anton, 2026-11-26): no cloud VLM other than the course server for scene detection. Scene boxes came only from Gemini, so they are off and scenes come from the cell queries until the benchmark shows whether the course server returns usable boxes at a usable rate. Rejected: `box_backends: []` (Humble types an empty YAML list as BYTE_ARRAY and the node refuses it), and leaving boxes on with the course server at Gemini's 8 workers and 1 Hz x 3 cameras (the server takes one query at a time per group). The bench also asks for pixel `[x_min, y_min, x_max, y_max]` boxes, since `box_2d` 0-1000 is Gemini's convention and the course model (`gpt-6.1-terra` per `/health`, 12.1) may follow another.
- Tests: `colcon test --packages-select lite3_perception lite3_dashboard`: 925 tests, 0 failures, 10 skipped (`5ab82da`). Bench dry run on walks A and B: 12 moments, 48 request images. Course server not reachable from the dev machine (not on RI_network).
- Open: HUMAN benchmark run on RI_network (plan). Owner approval needed (AGENTS.md 4.4) for removing the P4 gate checks that need a second backend ("a slow backend does not delay the other", cloud cooldown, missing key). Owner to confirm whether the rule covers the offline Gemini labelling tools. Shared `docs/SPEC.md` proposal for all owners. Course server box support and latency UNVERIFIED.

## 2026-11-26 | P9 | Course VLM only: owner approvals, shared spec agreed
- By: Claude (agent), on Anton's instruction
- Changed: spec 15 P4 AUTO gate row (one mock course server; the two-backend checks removed); spec 12.2 (offline labelling allowed); `PLAN_COURSE_VLM_ONLY.md` risks; shared `docs/SPEC.md` sections 5 and 6 per the proposal (committed by Anton with `ALLOW_SHARED=1`).
- Why: Anton, 2026-11-26: (1) approved removing the P4 gate checks that need a second backend ("a slow backend does not delay the other", cloud cooldown, missing key) under AGENTS.md 4.4; (2) offline labelling tools for development may use Gemini, only live VLM tools are banned, so `gemini_label.py`, `relabel_terrain.py` and `gemini_client.py` stay; (3) all owners agreed the `docs/SPEC.md` change; (4) push the branch for the HUMAN benchmark on RI_network.
- Tests: none (documentation only; code unchanged since `5ab82da`).
- Open: HUMAN course server benchmark (plan); scene boxes stay off until it is in.

## 2026-11-26 | P9 | Course VLM benchmark: exported samples instead of bags
- By: Claude (agent), on Anton's instruction
- Changed: `tools/course_vlm_bench.py`: `--export DIR` (sampled frames as JPEG quality 97 plus `manifest.json` with the truth scene, then stop) and `--samples DIR` (run from such a folder); with a truth file, every stop in a scene cell is taken and the rest of `--frames` is spread over the others (`pick_stops`). Tests in `test_course_vlm_bench.py`. Plan procedure uses the samples.
- Why: the bags are too large to copy to the RI_network workstation over Wi-Fi. The even spread over stops picked only 4 of the 9 scene-cell stops of walks B and A, too few to score scenes.
- Tests: `test_course_vlm_bench.py`, flake8, pep257: pass. Export: `bags/course_bench_samples_2026-11-26.tar.gz`, 13 MB, 16 moments, 48 images (not committed; bags/ is ignored).
- Open: HUMAN benchmark run.

## 2026-11-26 | P9 | Course VLM benchmark results (HUMAN, run by Anton)
- By: Anton (run, RI_network workstation, branch `perception/course-vlm-only` at `954eb36`); Claude (agent, analysis)
- Changed: `docs/perception/logs/2026-11-26_COURSE_BENCH/` (summaries and replies of the main and sizes runs; frames and overlays not committed).
- Why: measure the course server, now the only scene VLM.
- Tests: `/health`: model `gpt-6.1-terra`. Main run (16 moments, cell + box in both formats, 1024 x 768): 64 of 112 requests refused with HTTP 429 `group_cooldown`, 1 HTTP 504 `openai_timeout` after 30 s. Sizes run (cell only, 1024 x 768 and 640 x 480, x2): 64 of 64 answered, 64 valid.
  - Rate limit (429 `group_cooldown` verified; the interval is inferred, UNVERIFIED): a request starting less than about 2 s after the previous accepted request's start is refused. The bench sends back to back, so that gap is about the previous reply's latency: both refusal bursts followed replies of 1.91 s and 1.69 s, and replies of 2.11 s or longer were always followed by an accepted request. Refused requests do not seem to restart the cooldown. Refusals take milliseconds and the bench did not wait, so each cooldown used up many samples; the 429 `Retry-After` header was not recorded. The server's own upstream timeout is 30 s (one HTTP 504 `openai_timeout`). (Corrected the same day: a second rule, refusal while the server is busy, was first inferred from a 28 s reply; the request after it was the 504, not a 429.)
  - Cell latency: median 6.5 s, p95 17-19 s, max 23.9 s; 23 of 70 answered cell queries took over 8 s (the production `timeout_s`). Moments in scene cells take longer (median 7.8 s) than empty ones (4.0 s). Image size does not matter: 1024 x 768 and 640 x 480 both median 6.5-6.6 s and 20/32 scenes right. Client latency equals the server's `processing_time_s`, so the upload is negligible.
  - Cell scenes (all valid answers): clinic 8/13, kitchen 9/19, cleaning_room 4/4, workshop 0/4; every miss in a scene cell is `none`, never a wrong scene. Truth `none`: 22/30 `none`, 8 a neighbour's scene (kitchen 4, workshop 4). A repeated mosaic gets the same answer every time.
  - Boxes (34 answered): valid JSON with `items` on every answer, no code fence; 8 of 18 (`box2d`) and 8 of 16 (`xyxy_px`) answers hold boxes, all well-formed, in range and with known labels; empty answers take 2.6 s, answers with items 15.5 s median (up to 28 s). Placement checked by eye on 4 frames (walk B 143.0 s, 148.5 s, 154.5 s; Claude): printed person, hazard signs, utensils and medical equipment placed well in both formats; `xyxy_px` tighter on large props (microwave, tap, cabinets) and found a workshop bench `box2d` missed, `box2d` had two misplaced prop boxes. Boxes rarely carry a scene type except `scene_prop`.
- Open: decisions in `PLAN_COURSE_VLM_ONLY.md` "Decisions it feeds", pending the owner.

## 2026-11-26 | P9 | Sparse scene boxes: offline test on Gemini answers; course-server experiment
- By: Claude (agent), on Anton's instruction
- Changed: new `tools/sparse_boxes.py` (subsample a scene_boxes.py output to a query budget and score it); `tools/scene_boxes.py query`: `--cameras`, `--kinds`, `--box-format`, `--gap`, `--url`, paced one at a time with 429 resend, resumes a stopped run, stores pixel answers as `box_2d` (`raw_text` kept); `core/vlm_bench.py`: `Pacer`, `query_paced`, `is_cooldown`, `BoxReport.box2d_items`; tests in `test_vlm_bench.py`. Results and the selective script in `docs/perception/logs/2026-11-26_SPARSE_BOXES/`; plan experiment 2.
- Why: with the course server's rate limit the scene-box method gets 10-20 times fewer answers. Owner's ideas (2026-11-26): query selectively, (1) cells bounded by three walls, (2) views straight down a grid row or column.
- Tests: on the recorded Gemini answers (A 92 s, B 253 s; full-rate production rule A 2/0/2, B 4/0/0): front camera every 6-8 s with `box_min_frames` 2 gives B a median of 3 of 4 scene cells (6 s: 3 on every offset), A 1 (max 2), no wrong or false scene; cameras in turn or sides alone do worse; `box_min_frames` 1 gives false cells, 4 loses almost all. Selective: three-walled cells viewed head-on, 1/0/3 on both walks from 2-6 queries; along grid lines, 0 and 1 of 4. Three-walled cells in the final map: walk A 3 of 4 scene cells plus 2 others, walk B 1 of 4 (walls missing from the map). `test_vlm_bench.py` 17 pass; flake8 clean; `scene_boxes.py query` against the mock with a 429: resent, starts 2.5 s apart, pixel boxes converted. Camera headings in the selective test use nominal mount yaws (UNVERIFIED against the calibrated ones).
- Open: HUMAN experiment 2 (course answers on the front frames every 2 s); then the decision on sparse boxes in the reporter.

## 2026-11-26 | P9 | Sparse boxes: line-of-sight coverage selection (offline, Gemini answers)
- By: Claude (agent), on Anton's instruction
- Changed: `docs/perception/logs/2026-11-26_SPARSE_BOXES/` (`coverage_sim.py`, `coverage2.py`, results, README section).
- Why: owner's refinement of method 2: query a camera (front or side) only when it looks along a grid row or column from that line's centre and the line of sight adds cells not yet seen from that direction; mission_nav drives along cell centre lines, so stops give axis-aligned front and side views.
- Tests: walk B: each line once, 26 queries, 3 of 4 scene cells with `box_min_frames` 1 (1 with 2); each line twice, gap 6 s, 29 queries, 3 of 4 with 2, no false cell; gaps 4 s and 8 s 2 and 1 of 4. Walk A: 1 of 4 throughout (7-12 aligned views in 92 s). Uniform front every 6 s: B 3 of 4 from 41 queries on every offset.
- Open: a mission_nav-driven bag (grid driving) to test coverage selection where it is meant to work; side-camera placement re-check with the refitted mounts.

## 2026-11-26 | P9 | Course experiment 2 extended with the coverage frames
- By: Claude (agent), on Anton's instruction
- Changed: `tools/scene_boxes.py query --keys` (send only listed frames; unlisted ones still advance the sampling so keys match a run with the same `--period`); `docs/perception/logs/2026-11-26_SPARSE_BOXES/coverage_keys_{A,B}.txt` (the coverage selection, each line twice, gap 6 s: A 10, B 29 frames) and `export_keys.py`; plan experiment 2 step 3.
- Why: score the owner's line-of-sight method on course answers, not only Gemini's; the bags are on the RI_network workstation, so the query reads them there directly.
- Tests: `--keys` against the mock on walk A: 10 of 10 listed frames found and sent, only those written; flake8 clean.
- Open: HUMAN experiment 2 run.

## 2026-11-26 | P9 | Course experiment 2: sparse front-camera boxes on course answers
- By: Anton (query run on the RI_network workstation, walks A and B, front camera every 2 s, `xyxy_px`); Claude (agent: lidar placement by replay here, `scene_boxes.py run`, domain 61 localhost; scoring `tools/sparse_boxes.py`)
- Changed: `docs/perception/logs/2026-11-26_COURSE_SPARSE/` (answers, located records, sweep).
- Why: whether the scene-box method works at the course server's rate, on its own answers.
- Tests: answers: B 122/125, A 44/46 (5 read timeouts at the tool's 20 s; 5 cooldown refusals, all resent); all valid JSON; median 2.6 s (B) and 4.3 s (A), about 11 s with items; back to back about 5.4-7.5 s a query, 8-11 a minute. Located: B 80 of 85 boxes with a position, A 38 of 42. Scene cells right / wrong / missing (unique greedy, every start offset): B 3/0/1 for one query every 2, 4, 6 or 8 s with `box_min_frames` 1 (2 at 4 s also 3; at 6 s median 2), A 2/0/2 every 2 s, median 1 at 4-12 s; no wrong scene and no false cell in any setting, `box_min_frames` 1 included (Gemini answers gave false cells at 1). Missed: B market (4, 2), A workshop and cleaning room: no front-camera box at all (out of the front camera's view on these walks). Labels in the found cells: survivors and hazard signs found (B clinic radioactive, B kitchen flammable and survivor, A kitchen high_voltage and survivor).
- Open: the coverage-selected frames (`course_cover_{A,B}`) were not in the returned archives; the decision on sparse boxes in the reporter.

## 2026-11-27 | P9 | Course experiment 2: coverage-selected frames; course server busy rule verified
- By: Anton (query run on the RI_network workstation, `--keys` coverage lists, all three cameras); Claude (agent: placement by replay, scoring)
- Changed: `docs/perception/logs/2026-11-26_COURSE_SPARSE/cover_{A,B}/` (answers, located records).
- Why: score the owner's line-of-sight coverage method on course answers.
- Tests: answers: B 26/29, A 9/10 (3 read timeouts at the tool's 20 s). Located: B 17 of 18 boxes with a position, A 3 of 6. Scene cells right / wrong / missing: B 2/0/2 with `box_min_frames` 1 (clinic, kitchen; 1/0/3 with 2), A 1/0/3 (kitchen; 0/0/4 with 2); no false cell. Against uniform front-camera sampling on course answers with a similar budget (every 8 s: B 32, A 12 queries): B 3/0/1 on every offset, A 1-2. On Gemini answers the same coverage frames gave B 3/0/1. Coverage selection is not taken forward for the run.
- Verified (course server error messages, 2026-11-26/27): two refusals, both HTTP 429: `group_cooldown` ("Group cooldown has not elapsed", a request starting about 2 s or less after the group's previous one; interval inferred, UNVERIFIED) and `group_busy` ("This group already has a request in progress"). Every refusal in the four experiment-2 runs (8 of 8, about 210 requests) came directly after one of the tool's own 20 s read timeouts: the server keeps working on an abandoned request (its own limit is 30 s, HTTP 504 `openai_timeout`). The group ID counts across machines (Anton, 2026-11-27): only the robot may query during a run. So the client timeout must exceed 30 s, or a timeout blocks the next queries.
- Open: owner decision on the reporter changes (timeout, pacing, sparse front-camera boxes).

## 2026-11-27 | P9 | Course server gate and sparse front-camera scene boxes (implemented)
- By: Claude (agent), on Anton's instruction ("yes, implement")
- Changed: `core/vlm_backends.py`: `GroupGate` (one request in progress, starts `request_gap_s` apart, higher priority first, `close()`), `is_cooldown`, `Job.prompt`; `BackendWorker` sends every attempt through the gate and resends a 429 up to `cooldown_retries` without a breaker failure. `scene_query_node.py`: one gate for every live request, box requests priority 1 over cell queries, `box_format` (`xyxy_px` prompt sized to the image as sent, answers converted with `core/vlm_bench.analyse_box_reply`). `reporter_node.py`: no box request from a frame tilted more than `scene_box_max_tilt_deg` (`core/frames.tilt_deg`, `tilt_frame` -> `base_frame`). `core/cloud.py`: `CloudBuffer` pins; `lidar_fusion_node.py` pins each box request's scans for `scene_box_max_delay_s` (40), other scans `scene_box_pin_lag_s` (5), TF cache 45 s. `perception.yaml`: `timeout_s` 35, `retries` 0, `box_timeout_s` 35, `request_gap_s` 2.5, `cooldown_retries` 3, scene boxes on (`scene_source` boxes, both request topics), `scene_box_cameras` [front], `scene_box_rate_hz` 0.5, 1024 x 768, `box_min_frames` 1, `box_confirm_frames` 2, `w_box` 1.0, `scene_box_max_tilt_deg` 5. `mission_replay.py` and `test_bag_mission.py`: optional `perception_path` (`LITE3_PERCEPTION`). Spec 6.4, 10.9, 12.4.
- Why: course experiment 2 and the server limits (entries above). `w_box` 1.0 (agent's choice, for the owner to confirm): at about one front frame every 6 s a cell often gets one box frame, and at 0.5 an item or survivor needed two. Rejected: keeping 40 s of every scan in lidar_fusion (about 100 MB); pins keep about 5 scans per request.
- Tests: `colcon test --packages-select lite3_perception lite3_dashboard`: 947 tests, 0 failures, 10 skipped (`5b30fbf`). New: gate spacing, one at a time with priority, close; worker 429 resend and give-up; node 429 resend, box before cell with `max_concurrent` 1, pixel boxes in frame pixels; reporter skips tilted frames (3 runs); pinned scans, pin expiry, reset; `tilt_deg`. R5 mission replay, walk B, course answers of experiment 2 as a box reply file (`docs/perception/logs/2026-11-27_R5_COURSE_B/`), `box_replay_tolerance_s` 1.0: FAIL on 2/4 scene cells (workshop, kitchen) and M01, M02 never submitted (clinic); M03, M04, M05 right, no wrong submission at any time, no false scene; 67 box answers used, 41 older requests replaced in the queue as designed. The replay answers each request with the recorded answer of a frame up to 1 s away (the recording's 2 s grid against the reporter's), so boxes are placed with the wrong frame's view; offline on exact frames the same answers found the clinic. Cell queries all fail in this replay (no cell answers in the file), so the cell breaker opened and closed repeatedly.
- Open: HUMAN live R5 replay on the RI_network workstation (reporter's own frames, real server); owner confirmation of `w_box` 1.0.

## 2026-11-27 | P9 | w_box back to 0.5; next: scene query on survivor and QR cells
- By: Claude (agent), on Anton's decision
- Changed: `perception.yaml` `w_box` 0.5 (was set to 1.0 earlier today); spec 10.9.
- Why: course answers, front camera every 6 s, every start offset: most true items get 2-4 box frames (walk B kitchen flammable 3/3/3, survivor 4/2/2, clinic radioactive 3/0/3, workshop survivor 0/0/1; walk A kitchen high_voltage 2/3/3, survivor 3/3/4), so 0.5 reaches `item_min_score` anyway, while at 1.0 a single stray box would reach the submit threshold. One-frame items still count at `finishing_min_score` (0.5).
- Decided (Anton): a cell holding a survivor or QR always holds a scene (scenes can also be without them). Next feature, after the live check and the merge: a persistent survivor or QR detection placed in a cell without a scene triggers a box query for that cell, from the frame of any camera with the best view of it (inside the field of view, 0.7-3 m, body level, not through a wall), the other camera preferred on a tie; ahead of the clock-driven front frames, at most 2 per cell; such cells count as scene cells in the assignment. Plan to follow.
- Tests: reporter tests (below in the commit).
- Open: HUMAN live R5 replay on the workstation; merge on the owner's word.

## 2026-11-27 | P9 | Live R5 replay of walk B on the course server (HUMAN)
- By: Anton (run on the RI_network workstation, `lite3`, branch `perception/course-vlm-only` at `d09ce23` or `461cafe`, domain 63 localhost, `LITE3_VLM_MODE=live`, walk B's own `competition.yaml`); Claude (agent, analysis)
- Changed: `docs/perception/logs/2026-11-27_R5_LIVE_B/` (recorded replies, log excerpt).
- Why: the live check before merging (owner's order: live check, merge, then the survivor/QR-triggered query).
- Tests: R5 FAIL on two items: 3/4 scene cells resolved (80% target means 4/4 on walk B) and M01 never submitted. Right: workshop (0, 1), clinic (0, 2), kitchen (3, 2), no wrong scene or false cell; M02 (clinic radioactive), M03, M04 (QR text, linked to (0, 1)), M05 right; no wrong submission. Traffic: 80 box answers (median 1.9 s, max 13.3 s), 21 cell answers, no 429, no timeout; 80 box requests replaced by newer ones in the one-slot queue (by design). Market (4, 2): no front-camera frame of walk B sees it (also experiment 2), and it holds no survivor or QR, so no walk B task needs it. M01: walk B's `competition.yaml` predates booklet v6.4 and asks for `medical_kit`, so the box prompt offered `medical_kit` and the model never used it; with the v6.4 vocabulary (experiment 2) the same server labelled the clinic's equipment `medical_equipment` in 5 frames, all placed in (0, 2) (score 2.5 at `w_box` 0.5). Gate criteria unchanged (AGENTS.md 4.4); R5 is not passed.
- Open: owner's decision on merging with R5 failing on these two items; walk B task file vocabulary (`medical_kit` -> `medical_equipment`) for future runs, if the owner wants it changed.

## 2026-11-27 | P9 | Merge perception/course-vlm-only (owner override: R5 not passed)
- By: Claude (agent), on Anton's instruction ("merge")
- Changed: `main` fast-forwarded to `cb7eeda`; branch `perception/course-vlm-only` deleted here and on origin.
- Why: the competition run is today; without the merge the robot runs Gemini-free `main` with no scene boxes (cell queries only: walk B 1/4, walk A 0/4 scene cells). Owner override (AGENTS.md 4.3 step 5): merged with the live R5 replay failing on 3/4 scene cells (market never in a front-camera frame, no task needs it) and M01 (walk B's pre-v6.4 `medical_kit` task vocabulary), entry above.
- Tests: full AUTO suite on the first rebase (`44bb356`): 947 tests, 0 failures, 10 skipped. `main` then moved again with launch_seq-only commits (`213a771`); merged without re-running on the owner's instruction (2026-11-27: incoming commits that touch only another section's own files need no re-run). The re-run started on `cb7eeda` was not waited for.
- Open: survivor/QR-triggered scene queries (plan next); the owner's walk bags recorded on the old Gemini code.

## 2026-11-27 | P9b | Scene queries targeted at survivor and QR cells (cut scope, 1 hour)
- By: Claude (agent), on Anton's instruction (plan `PLAN_P9b_PERCEPTION.md`, cut to 1 hour by the owner)
- Changed: new `core/target_queries.py` (`View`, `view_offset`, `choose_view`, `TargetBook`); `SceneBoxRequest.priority`; reporter: a persistent valid survivor or `qr_code` placed in a cell with no known scene sends the buffered frame (any camera, `frame_buffer_s`) that best looks at the cell (FOV fraction 0.8, 0.7-3 m, camera outside the cell, body level; another camera than the detecting one wins within 0.1), at most 2 per cell 4 s apart, retried on the next sighting (0.5 s) if no frame qualifies; scene_query: targeted queue at gate priority 2 with its own backend; `scene_box_pin_lag_s` 8; parameters in `perception.yaml`. Dropped from the plan: QR-decode anchors, waiting for new frames, the map wall check, the assignment tie-break.
- Why: owner's rule (2026-11-27): a cell holding a survivor or QR code always holds a scene; best view of the cell (owner's choice).
- Tests: T1-T2 `test_target_queries.py` 4 pass; T3 reporter (front-camera survivor beside the robot: one priority-1 request from the right camera) pass; T4 scene_query (targeted, clock box, cell in that order, one at a time) pass; T6 full suite 953 tests: 2 failures in the first run, pep257 (fixed) and `test_detector_node` (run while two bag replays loaded the CPU; passes alone, twice). T7 walk A mission replay with Gemini answers for all cameras (`box2d`, tolerance 1.0), targets on and off (`docs/perception/logs/2026-11-27_P9B_REPLAY_A/`): identical results; one targeted query (kitchen (0, -1), survivor seen by front, left frame chosen); both FAIL with the same baseline errors (a false workshop at (1, 0) and M05 on the kitchen, from Gemini answers with `box_min_frames` 1; course answers gave no false cell in experiment 2). Walk A's pose is valid only to 92.3 s and its cleaning-room survivor is at 206-221 s, so no walk A replay, live or recorded, can show the gain; walk B's survivor cells were already found. The gain is untested.
- Open: a mission_nav-driven recording with lidar and truth (survivor in a cell the front camera does not face) to test it; owner decision on merging.

## 2026-11-27 | P9b | Merge perception/targeted-boxes (owner's decision; gain untested)
- By: Claude (agent), on Anton's instruction ("merge")
- Changed: `main` fast-forwarded to `3a71f0a`; branch deleted here and on origin.
- Why: low risk before the run (acts only on cells with a persistent survivor or QR and no known scene, at most 2 queries each); its benefit is untested on real data (entry above).
- Tests: `main` had not moved since the branch (`04d60b0`), so the branch's own results stand: T1-T4 pass, full suite 953 with the pep257 fix and the detector test passing alone, walk A replay identical with targets on and off.
- Open: a mission_nav-driven recording with lidar on the robot and truth, to test the gain.

## 2026-11-27 | P9b | Dashboard buttons: reset after a run, whole run in high step
- By: Claude (agent), on Anton's instruction (request from mission_nav, agreed by Luke, Anton and WS on 27 Nov)
- Changed: `lite3_dashboard/config/dashboard.yaml`: mission_nav's patch `docs/mission_nav/plans/PATCH_DASHBOARD_BUTTONS.patch` applied (`reset_after_run`: `bringup.sh reset --after-run`; `hi_step_on`/`hi_step_off`: `rr hi-step on|off`, `requires: [link_ok]`). The two high-step buttons moved from tier `stack` to tier `mode` (Run and robot mode group, after the reporter buttons): a gait choice for the run, not a bring-up step. `ui/main_window.py`: `RESET_COMMAND` became `RESET_COMMANDS = ('reset', 'reset_after_run')`, so the after-run reset also clears map, trail, tasks, scenes, QR and survivors at `== perception nodes start` (the script prints the same line on both paths).
- Why: on 27 Nov the plain reset was refused twice between runs ("GO has been given in this stack") and the stacks were taken down and up instead (about 80 s each); the high-step choice was asked for on the dashboard by Luke.
- Tests: `test_reset_clears_the_last_run_at_the_marker` parametrised over both reset ids; `colcon test --packages-select lite3_dashboard`: 93 tests, 0 failures, 0 skipped.
- Open: the high-step buttons need mission_nav's `run_robot.sh hi-step` (on `main` since `d676406`) deployed on the robot; laptop dashboard to be rebuilt.

## 2026-11-27 | P9b | Merge perception/dashboard-buttons
- By: Claude (agent), on Anton's instruction ("merge")
- Changed: `main` fast-forwarded to `c1010d5`; branch deleted (never pushed).
- Why: mission_nav's dashboard buttons request (entry above).
- Tests: `main` had not moved since the branch (`b059a81`), so the branch's results stand: lite3_dashboard 93 tests, 0 failures.
- Open: Luke to rebuild the laptop's dashboard; robot needs `main` for `rr hi-step`.

## 2026-11-27 | P9 | Idle in LAUNCH_ALIGN; final submissions on FINISHING only; front camera 1280 x 720
- By: Claude (agent), on Anton's instruction (approved fixes, minimum tests)
- Changed: detector, image_relay, qr_reader and lidar_fusion drop camera frames, clouds and detections in STATE_LAUNCH_ALIGN (lidar_fusion now subscribes to `/mission/state`, `mission_state_topic` in `perception.yaml`; "" = never idle). The reporter sends no scene queries in LAUNCH_ALIGN and makes its final submissions on FINISHING only (the LAUNCH_ALIGN trigger is removed; after a run finished by hand, the operator finish service `/perception/finish` sends them). `cameras.yaml` front `hfov_deg` 69.6 -> 85.7. Spec section 5 front row. `test_reporter_node.py`: `test_launch_align_submits_remaining` becomes `test_launch_align_does_not_submit` (owner's correction).
- Why: launch_seq handover 2026-11-27 (WS): with perception up on the robot, `/imu/data` fell to 11 Hz (182 Hz with it down) at load 13 on 10 cores, which starves launch_seq's heading and mission_nav's odometry. Nothing perception produces after the run scores. Mission_nav enters LAUNCH_ALIGN only on the operator service (`launch_align_on_arrival: false`), never by itself.
- Verified: front `camera_info` in every bag here: 640 x 480, fx 460.1 (69.6 deg) in `lite3_20261111_113754`, `walk_cells_provisional_20261117`, `walk_cells_A_2026-11-20`, `p2_overlay_2026-11-20`; 1280 x 720, fx 690.1 (85.7 deg) in `walk_cells_{A,B,HAZARDS}_2026-11-23`, `p2_overlay_2026-11-26`, `cams_121204`, `ws_cam_lidar_20261126_*`. The change came between 20 and 23 Nov, outside this repository (the Orbbec driver is the robot's); projection always used `camera_info`, only the open-view check and targeted-query view choice used the stale 69.6.
- Tests: `test_reporter_node.py -k "launch_align or finish"` and `test_lidar_fusion_node.py`: 7 passed; ament_flake8 and ament_pep257 clean on the changed files. Idle of detector, image_relay and qr_reader: no AUTO test (owner: minimum tests).
- Open: HUMAN check on the robot (IMU rate in LAUNCH_ALIGN with perception up); proposal for `docs/SPEC.md` 3 (front camera row) and 7.3 ("Perception keeps running throughout and treats STATE_LAUNCH_ALIGN as STATE_FINISHING") to all owners.

## 2026-11-27 | P9 | Merge perception/launch-align-idle
- By: Claude (agent), on Anton's instruction ("merge")
- Changed: `main` fast-forwarded to `7da13b3`; branch deleted (never pushed).
- Why: owner agreed the changes (entry above).
- Tests: `main` had not moved since the branch (`21799e1`), so the branch's results stand (7 passed, lint clean); not re-run.
- Open: HUMAN check of the IMU rate in LAUNCH_ALIGN on the robot; `docs/SPEC.md` 3 and 7.3 proposals to all owners.

## 2026-11-27 | P9 | Dashboard: lab alias steps cannot hang; pub line before lite3_manual
- By: Claude (agent), on Anton's instruction ("yes, implement it")
- Changed: `lite3_dashboard/core/commands.py`: alias steps run as `timeout -k 3 15 bash -ic <alias> < /dev/null`, then remove a leftover `ros2 topic pub /simple_cmd ... --once`; new step kind `mode_alias` (same, failure only a warning: a pub line before it sent the code). `HostEnv.alias_timeout_s` / `alias_kill_after_s` from `hosts.nuc` in `dashboard.yaml`. `dashboard.yaml`: Manual takeover gets the pub line with the manual code (553716738, `run_robot.sh` `MANUAL_CODE`) between `rr manual` and the alias, as `rr manual-mode`; both pub lines under `timeout 15`; auto and manual use `mode_alias`; timeouts: auto and manual takeover 55 s, lite3_manual / eai / xai 30 s.
- Why: launch_seq handover 2026-11-27 and proposal `2026-11-26_rr_mode_hang`: the aliases are `ros2 topic pub --once`, which waits for a subscriber with no limit. The dashboard has no terminal on the robot (no job-control hang), but its timeout killed only the laptop's ssh, which could leave the publisher on the robot to send a stale mode code later; and Manual takeover had no pub line, so a stalled alias meant no manual mode. `rr manual-mode` in a terminal stays mission_nav's (`run_robot.sh`).
- Tests: `test_commands.py`, `test_preconditions.py`: 48 passed (new: a hanging alias ends at the limit, `alias` fails and `mode_alias` warns; an alias still expands from `~/.bashrc` with stdin `/dev/null`); ament_flake8, ament_pep257 clean. Owner: minimum tests only.
- Open: HUMAN: Manual takeover and Auto mode from the dashboard on the robot (App shows the mode; `pgrep -af "topic pub /simple_cmd"` empty afterwards). UNVERIFIED: that the pub line alone switches the mode.

## 2026-11-27 | P9 | Merge perception/dashboard-alias-hang
- By: Claude (agent), on Anton's instruction ("merge")
- Changed: `main` fast-forwarded to `23a9421`; branch deleted (never pushed).
- Why: dashboard alias steps cannot hang (entry above).
- Tests: `main` had not moved since the branch (`ded4bcf`), so the branch's results stand (48 passed, lint clean); not re-run.
- Open: HUMAN check of Manual takeover and Auto mode from the dashboard on the robot.

## 2026-11-27 | P9 | Branch perception/gemini-restore: Gemini scene understanding as before 2026-11-26 (standby)
- By: Claude (agent), on Anton's instruction
- Changed: on branch `perception/gemini-restore` (from `main` at `dc7fe2f`), every perception change between `aa68c2b` (the last Gemini-era `main`) and `3a71f0a` reversed: the cloud backend and its parameters, `vlm.cloud` in `competition.yaml`, the key in `bringup.sh`, scene boxes from Gemini (`box_backends` [cloud], 8 workers, 1 Hz x 3 cameras, `box_min_frames` 4, `box_confirm_frames` 15), cell queries to both backends; removed: the group gate, pixel box format, tilt check, pinned scans, targeted survivor/QR queries, the course bench and experiment tools. Kept: the three later perception commits (`c1010d5`, `7da13b3`, `23a9421`; one conflict in `lidar_fusion_node.py` resolved keeping the LAUNCH_ALIGN idle handling), this history, plans and logs. Spec restored the same way.
- Why: owner: ready in case Gemini is allowed again during the competition; merged only then, otherwise `main` (course server only) runs.
- Tests: the branch's perception tree equals `aa68c2b`'s plus exactly the three later commits (diff check). Touched tests and lint only (owner's standing instruction): `test_vlm_backends`, `test_scene_query_node`, `test_competition`, `test_scene_boxes`, `test_cloud`, `test_frames`, `test_reporter_node`, `test_bringup_script`, flake8, pep257: 153 passed; `test_stub_endpoints` 1 passed.
- Open: before merging, the Gemini key file (`~/.config/lite3/cloud_vlm.env`, `CLOUD_VLM_API_KEY`) must be on the robot; the shared `docs/SPEC.md` now says no cloud VLM may be used (agreed 2026-11-26), so a merge needs that changed too; the restored code queries the course server without the group gate (8 s timeout, one retry), so a slow course answer can get the retry refused with HTTP 429 `group_busy` (2026-11-27 finding).

## 2026-11-27 | P9 | Gemini allowed again: merge perception/gemini-restore
- By: Claude (agent), on Anton's instruction ("merge the gemini branch once the replay passes"); shared spec committed by Anton (`8f6e2e8`, all owners agreed)
- Changed: `main` fast-forwarded to `8f6e2e8` (`5e20c87` restore, `8f6e2e8` shared `docs/SPEC.md`: cloud VLM allowed again); branch deleted here and on origin. Scene understanding is again as before 2026-11-26: cell queries to the course server and Gemini, scene boxes from Gemini at 1 Hz on all three cameras.
- Why: all three owners agreed (2026-11-27) that Gemini may be used again.
- Tests: R5 mission replay of walk B on the branch with the recorded Gemini answers of 2026-11-24 (`docs/perception/logs/2026-11-27_R5_GEMINI_RESTORE_B/`): PASS; 4/4 scene cells (market from FINISHING), every task's last submission right, one wrong provisional M05 at 24.8 s replaced; the 2026-11-24 run of the same answers failed on 3/4 and a query 0.1 s into ON_STAIRS. Real Gemini calls from the dev machine (key valid, `gemini-3.1-flash-lite` served): cell query 1.4 s, clinic, medical_equipment, radioactive, conf 0.9, US$0.0006; box query 1.3 s, hand_tools (workshop), medical_equipment and radioactive (clinic) boxed where they are, US$0.0006. Prompts reviewed against the v6.4 missions: no change needed (two optional wording notes, not applied). `main` had not moved, so nothing re-run.
- Open: on the robot, the key file `~/.config/lite3/cloud_vlm.env` and `bringup.sh check` showing "cloud VLM key loaded"; the course-server limits (no group gate in this code: a slow course answer's retry can meet HTTP 429 `group_busy`).

## 2026-11-27 | P9 | Competition: 4th place overall
- By: Anton (reported 2026-11-29)
- Changed: none
- Why: the competition on 27 Nov, after the Gemini restore was merged (entry above). The robot ran `main` at `2ff5b06` (the Gemini restore plus its history entry; Anton, 2026-11-29) and placed 4th overall.
- Tests: none
- Open: none; the project ends here.

## 2026-11-29 | wrap-up | Final documentation, demo video and dashboard capture
- By: Claude (agent), on Anton's instruction
- Changed:
  - `docs/perception/final/` (new): README, architecture, detection and localisation, scenes and tasks, dashboard, setup and operation, testing, media; three dashboard stills in `media/`.
  - `tools/demo_replay.sh` (new): the R5 mission replay of a walk with every perception output recorded to a bag and the dashboard captured; live VLM, or `REPLIES=` for recorded answers.
  - `tools/demo_video.py`, `tools/demo_walkB.yaml` (new): renders the demo video from the walk bag, the outputs bag and a segment list (cards, playback, freeze frames with a fusion explainer, COCO vs fine-tuned comparison).
  - `lite3_dashboard/tools/capture_replay.py` (new): the real dashboard offscreen during a replay; real-time H.264 and stills; map held on the arena.
  - `lite3_perception/mission_replay.py`: extra launch arguments from `LITE3_LAUNCH_ARGS` (here `publish_debug_image:=true` for the dashboard's camera view).
- Why: end-of-project deliverables. Video captions say "VLM", not the provider (Anton). The video is drawn frame by frame at bag time from recorded data, not screen-recorded, so overlays are aligned by stamp and the result does not depend on machine speed.
- Tests:
  - Live replay of walk B (VLM live, 740 replies, dry run; `~/perception_logs/2026-11-29_wrapup/`): `test_bag_mission.py` PASS; 4/4 scene cells; wrong provisional M05 at 20.5 s, M03 at 76.0 s and M05 at 77.8 s, all replaced; every task's last submission right.
  - Dashboard replay on the recorded replies (`~/perception_logs/2026-11-29_wrapup_dash/`): R5 FAIL only on the known stairs-window race (query of (4, 0) at 215.1 s, injected ON_STAIRS at 215.0 s); scenes and final answers right.
  - `ament_flake8`, `ament_pep257` on the three new or changed Python files: clean. No unit tests added (tools only; owner: minimal tests).
- Open: none.

## 2026-11-29 | wrap-up | perception/wrapup merged to main
- By: Claude (agent), on Anton's instruction ("merge")
- Changed: `main` fast-forwarded from `2ff5b06` to `9b65ab1` (tools, final documentation, demo frame, competition commit and zxing-cpp record); branch deleted (never pushed).
- Why: wrap-up deliverables complete.
- Tests: `main` had not moved since the branch, so nothing re-run (lint clean on the changed Python files; R5 live replay PASS, entries above).
- Open: none.

## 2026-12-01 | wrap-up | Prototyping record; demo video recut by topic
- By: Claude (agent), on Anton's instruction
- Changed: `docs/perception/final/EXPERIMENTS.md` (new: approaches tried, what failed and what made the final cut), linked from the folder README. `tools/demo_video.py`: per-segment views (`layers`, `classes`, `map_classes`, `feed`, `events`, `notes`, `footer`, `caption_events`), a legend of the shown layers only, attention targets outside the map view left out of the map and the event list. `tools/demo_walkB.yaml`: each section shows only its own boxes, map layers and feed; hints and tasks split into two sections; new final section "Everything together" (whole walk at x6, approved by Anton). `final/MEDIA.md`, `final/media/demo_vlm.jpg`.
- Why: Anton found the map too busy in every section.
- Tests: render of all 33 segments, 4084 frames (4 min 32 s), frames checked per section; `ament_flake8`, `ament_pep257` on `demo_video.py`: clean.
- Open: none.

## 2026-12-01 | wrap-up | perception/wrapup-2 merged to main
- By: Claude (agent), on Anton's instruction ("merge")
- Changed: `main` fast-forwarded from `e75cc2e` to `a68bef3` (EXPERIMENTS.md, demo video recut); branch deleted (never pushed).
- Why: deliverables complete.
- Tests: `main` had not moved since the branch, so nothing re-run (lint clean on `demo_video.py`).
- Open: none.

## 2026-12-04 | wrap-up | Stack-level architecture diagram
- By: Claude (agent), on Anton's instruction
- Changed: `docs/perception/final/media/architecture_overview.png` (new): the three stacks (1. Perception, 2. Mission & Navigation, 3. Launch Alignment) with their packages, the contract topics between them, sensors, off-robot services and the operator laptop; black background, for the final report's table of contents. Referenced from a new "Architecture" section in `README.md` (shared; committed separately by Anton with `ALLOW_SHARED=1`).
- Why: Anton asked for one overview image for the report and the repo README.
- Tests: none (image only; rendered and checked by eye).
- Open: none.

## 2026-12-04 | wrap-up | perception/architecture-diagram merged to main
- By: Claude (agent), on Anton's instruction ("merge it")
- Changed: `main` fast-forwarded from `dd31487` to `a67845e` (architecture diagram, its history entry, and Anton's shared README commit); branch deleted (never pushed).
- Why: diagram done and linked from the README.
- Tests: `main` had not moved since the branch, so nothing re-run (docs and image only).
- Open: none.
