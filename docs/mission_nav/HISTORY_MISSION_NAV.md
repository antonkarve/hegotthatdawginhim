# Mission_nav Section History

Entries follow `AGENTS.md` section 7 and are appended at the bottom.

## 2026-11-14 | P0 | SPEC change proposals 1-9 agreed
- By: Luke (recorded via Claude Code)
- Changed: `docs/mission_nav/proposals/Proposed changes to docs SPEC.md from mission_nav.md` (added)
- Why: mission_nav proposed nine changes to `docs/SPEC.md` (2026-11-12): `MissionState` PAUSED and MANUAL (item 1); lidar model and field of view, ToF sensor, motion command path and stair gait (items 2-4, section 3); `tof_link` frame (item 5, section 6); room finding, stairs hints and confirmation of `AttentionRequest`, `MissionState` and the section 7.3 rows (items 6-8); Drone Launch Area open question (item 9, section 10). Anton (perception owner) agreed to all nine items unchanged on 2026-11-14. Applying them to the shared files follows in a separate shared-only commit made by a person with `ALLOW_SHARED=1`.
- Tests: none (documentation only)
- Open: apply items 1-9 to shared files; clean build and `ros2 interface show lite3_interfaces/msg/MissionState` after the `MissionState.msg` change (needs the WSL ROS environment); facts in items 2-4 remain UNVERIFIED

## 2026-11-14 | P0 | Design notes from owner planning
- By: Luke (recorded via Claude Code)
- Changed: `docs/mission_nav/DESIGN_NOTES_MISSION_NAV.md` (added)
- Why: carries the owner's planning-session decisions into the repository as input for `SPEC_MISSION_NAV.md`: D1 2D map from a lidar height slice; D2 `twist_mux` plus a single locomotion manager commanding the robot (control rules C1-C5; Nav2 BT plugins rejected); D3 scripted stairs crossing with a Nav2 keepout zone; D4 VL53L7CX ToF via ESP32 over USB serial; D5 rooms found from the mission_nav map; D6 mission state reporting; D7 SLAM and odometry still undecided. Also lists open items O1-O6, hardware checks and items waiting on others. `docs/SPEC.md` wins on any conflict. The file can be deleted once its content is in the section spec.
- Tests: none (documentation only)
- Open: O1-O6 to be answered while drafting the section spec; the notes refer to the proposals file as `SPEC_CHANGE_PROPOSALS_2026-11-12.md`, but it is committed as `proposals/Proposed changes to docs SPEC.md from mission_nav.md`

## 2026-11-14 | P0 | Section spec drafted; design notes and proposals folded in
- By: Luke (drafted via Claude Code)
- Changed: `docs/mission_nav/SPEC_MISSION_NAV.md` (first full draft, sections 1-10); removed `docs/mission_nav/DESIGN_NOTES_MISSION_NAV.md` and `docs/mission_nav/proposals/`
- Why: the section spec now carries every decision, assumption, open item, hardware check and reference from the design notes (D1-D7) and the agreed SPEC change proposals 1-9, checked item by item before removal. Both sources remain in git history: proposals at commit `1feca04`, design notes at commit `c11de45`. Owner answers to the open items: O1 software stop is the `twist_mux` pause lock with the vendor remote as hardware backup (takeover method UNVERIFIED; teleop through ROS and MANUAL detection TODO); O2 terrain crossed by Nav2 at reduced speed, gait TODO; O3 curtains get a slow straight push after a fresh hint plus own lidar/ToF check; O4 exploration method left pending (custom frontier node or existing package plus room node); O5 packages `lite3_mission`, `lite3_locomotion`, `lite3_tof`, `lite3_mission_nav_interfaces`, `firmware/esp32_tof/`; O6 phases P0-P7 with dates. Agent additions for owner review: internal topic names, draft `CrossStairs`/`PushCurtain`/`SetGait` types, ToF as `sensor_msgs/Image`, numeric defaults and gate criteria (starting values).
- Owner override (AGENTS.md 4.3.5): the ToF hardware and firmware part of P4 may start in parallel with P1-P3.
- Tests: none (documentation only)
- Open: SPEC proposals 1-9 not yet applied to shared files (text at commit `1feca04`); O4; height-slice reference frame (spec 5.4); attention-request outcome feedback to perception (TODO(both)); shared-file proposals for SPEC section 4 packages line and AGENTS.md section 9 mission_nav conventions

## 2026-11-14 | P0 | SPEC proposals 1-9 applied to shared files
- By: Luke (edits prepared via Claude Code; shared commit made by Luke with `ALLOW_SHARED=1`)
- Changed: `docs/SPEC.md` sections 3, 6, 7.2, 7.3, 10 and 11; `src/lite3_interfaces/msg/MissionState.msg` (`STATE_PAUSED=7`, `STATE_MANUAL=8`), in shared-only commit `5bcacf6`
- Why: apply the nine proposals Anton agreed unchanged on 2026-11-14. Contract changelog row added for items 1, 6, 7, 8; initial contract now agreed by both owners. Item 5 URDF edit skipped: no URDF/xacro exists in `src/lite3_bringup/` yet, so `tof_link` is only in the SPEC 6 frames table. Markdown escapes from the exported proposal text were removed.
- Tests (on `5bcacf6`, WSL Ubuntu 22.04, ROS 2 Humble, clean build after removing `build/`, `install/`, `log/`): `colcon build --symlink-install --packages-up-to lite3_interfaces` finished; `colcon test --packages-select lite3_interfaces` ran 0 tests, 0 failures (the package defines no tests); `ros2 interface show lite3_interfaces/msg/MissionState` lists `STATE_PAUSED=7` and `STATE_MANUAL=8` with 0-6 unchanged
- Open: add `tof_link` to the URDF once it exists (shared change); facts in items 2-4 remain UNVERIFIED; perception must clean-build after this merges
