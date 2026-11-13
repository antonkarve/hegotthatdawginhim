# Mission_nav Section History

Entries follow `AGENTS.md` section 7 and are appended at the bottom.

## 2026-11-14 | P0 | SPEC change proposals 1-9 agreed
- By: Luke (recorded via Claude Code)
- Changed: `docs/mission_nav/proposals/Proposed changes to docs SPEC.md from mission_nav.md` (added)
- Why: mission_nav proposed nine changes to `docs/SPEC.md` (2026-11-12): `MissionState` PAUSED and MANUAL (item 1); lidar model and field of view, ToF sensor, motion command path and stair gait (items 2-4, section 3); `tof_link` frame (item 5, section 6); room finding, stairs hints and confirmation of `AttentionRequest`, `MissionState` and the section 7.3 rows (items 6-8); Drone Launch Area open question (item 9, section 10). Anton (perception owner) agreed to all nine items unchanged on 2026-11-14. Applying them to the shared files follows in a separate shared-only commit made by a person with `ALLOW_SHARED=1`.
- Tests: none (documentation only)
- Open: apply items 1-9 to shared files; clean build and `ros2 interface show lite3_interfaces/msg/MissionState` after the `MissionState.msg` change (needs the WSL ROS environment); facts in items 2-4 remain UNVERIFIED
