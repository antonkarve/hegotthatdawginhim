# Perception Section History

Entries follow `AGENTS.md` section 7 and are appended at the bottom.

## 2026-11-11 | P0 | Initial repository structure
- By: Anton (bootstrap via Claude Code)
- Changed: `CLAUDE.md`, `.gitignore`, `src/perception/CLAUDE.md`, `src/mission_nav/CLAUDE.md`, `docs/perception/HISTORY_PERCEPTION.md`, `docs/perception/plans/`, `docs/mission_nav/SPEC_MISSION_NAV.md` (placeholder), `docs/mission_nav/HISTORY_MISSION_NAV.md`, `docs/mission_nav/plans/`, `src/lite3_interfaces/` (`Report`, `Hint`, `AttentionRequest`, `MissionState` per `docs/SPEC.md` section 7.2), `src/lite3_bringup/` (`config/mission.yaml` per section 7.4, empty `launch/` and `urdf/`)
- Why: one-time bootstrap of the shared structure and both section skeletons, done outside the normal phase workflow. Perception packages are left to phase P0.
- Tests: `colcon build --symlink-install` succeeded; `ros2 interface show` for each `lite3_interfaces` message matches `docs/SPEC.md` section 7.2
- Open: package licence is `TODO` in `lite3_interfaces` and `lite3_bringup`; `models/.gitkeep` is allowed by `.gitignore` but not yet created (created with `lite3_perception` in P0)
