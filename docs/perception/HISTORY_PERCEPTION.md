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
