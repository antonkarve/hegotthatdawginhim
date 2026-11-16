# Shared change proposal: booklet v5.1 contract (2026-11-16)

From: perception (Anton). Needs: agreement of both owners (`docs/SPEC.md` section 7, `AGENTS.md` section 3).

This folder holds proposed versions of shared files. Nothing here is live until both owners agree and the change is applied in a shared-only commit.

## Why

Booklet v5.1 and the coordinators' answers changed the challenge:

- The arena is a grid of cells about 1.02 m apart, and each scene fills exactly one cell. There are no multi-cell rooms.
- Results go to a scoring server over HTTP, one task (M01-M05) at a time, with `pos` = cell centre in an organiser `arena` frame.
- Mission tasks may be encoded before the run, so the robot never needs the raw task text.

The old contract describes rooms, positions in `map` and a shared `mission.yaml` with task text. This proposal moves it to cells in `arena` and per-task status.

Luke's proposals 1-9, merged on 2026-11-14, are kept unchanged: Mid-360, ToF, motion interface, `tof_link`, PAUSED/MANUAL, stairs hints and the Drone Launch Area question. Room coverage is the one exception: it becomes cell coverage (see below).

## Files

| Proposed file | Replaces | Change |
|---|---|---|
| `docs/SPEC.md` | `docs/SPEC.md` | Full rewrite for v5.1; changelog entry 2026-11-16 |
| `src/lite3_interfaces/msg/Report.msg` | same | Per-finding report becomes per-task status (`task_id`, cell, `status` constants) |
| `src/lite3_interfaces/msg/Hint.msg` | same | `frame_id` `arena`; adds near and far cells (curtains sit between two cells) |
| `src/lite3_interfaces/msg/AttentionRequest.msg` | same | Target is a cell (`cell_x`, `cell_y`) instead of a `map` point; `room_type` removed |
| `src/lite3_bringup/config/arena.yaml` | new | `cell_pitch_m: 1.02` |
| (deleted) | `src/lite3_bringup/config/mission.yaml` | Task data moves to perception's `competition.yaml`; mission_nav reads none of it |
| `shared.patch` | | All of the above as one patch against `origin/main` at `99b3cb2` |

`MissionState.msg`, `CMakeLists.txt` and `package.xml` do not change. Every message block in the proposed `SPEC.md` matches its `.msg` file exactly.

## Contract changes for mission_nav to confirm

1. **`Hint`**: near and far cells, `arena` frame. For stairs and terrain, near = far = the cell itself.
2. **`AttentionRequest`**: the target is a cell, and `room_type` is removed.
3. **Cell coverage** replaces room coverage (7.3): exploration passes within about 0.25 m of every reachable cell centre. Mission_nav still finds cells from its own map and the grid, and perception sends no boundaries. This affects mission_nav D5 (room splitting), `room_turn_rad` and the P3 gate "enters and turns in every room". Whether a turn on the spot is still needed at each centre is mission_nav's call.
4. **`/perception/alerts`** (`std_msgs/String`) is a new topic. It goes to the laptop only, so it doesn't affect mission_nav.
5. **Drone Launch Area, option (b)**: it now says a shared config file such as `arena.yaml`, since `mission.yaml` is removed.

## Effect on existing code

- **mission_nav** `lite3_mission/nodes/mission_control_node.py`, `_on_report`, reads `msg.id`, which no longer exists. It would raise `AttributeError` on the first report received. Suggested change: `msg.task_id`.
- **mission_nav** `SPEC_MISSION_NAV.md` (D5, sections 2.6 and 14, P3 gate): mentions of `mission.yaml` and rooms.
- **perception** `reporter_node.py`, `perception.launch.py`, `perception.yaml` and `test_interfaces.py`: these use the old `Report` kinds and `mission.yaml`. Perception updates them in its own branch after the shared commit.

## Checks done

- `git apply --check shared.patch` on `origin/main` (`99b3cb2`): applies cleanly.
- In a scratch worktree with the patch applied: `colcon build --packages-select lite3_interfaces lite3_bringup` succeeded, and `ros2 interface show lite3_interfaces/msg/Hint` shows the new fields.
- Not yet run: the mission_nav test suite against the new messages.

## Applying (after both owners agree)

Run by an owner, on a branch from the latest `main`:

```bash
git fetch origin && git checkout -b shared/booklet-v51 origin/main
git show perception/p0-skeleton:docs/perception/proposals/2026-11-16_booklet_v51/shared.patch > /tmp/shared.patch
git apply --index /tmp/shared.patch    # stages the new arena.yaml and the deletion too
ALLOW_SHARED=1 git commit -m "shared: apply booklet v5.1 contract (cells, per-task reports)"
rm -rf build install log && colcon build
colcon test && colcon test-result --verbose
```

Before merging, update the changelog row in `docs/SPEC.md` from "Luke (pending)" to "Luke". Then rebase both sections' branches onto the result and clean-build them.
