# Shared change proposal: booklet v5.1 contract (2026-11-16)

From: perception (Anton). Needs: agreement of both owners (`docs/SPEC.md` section 7, `AGENTS.md` section 3).

This folder holds proposed versions of shared files. Nothing here is live until both owners agree and the change is applied in a shared-only commit.

**Status:** agreed. Revision 2 answers mission_nav's review (`mission_nav_review_booklet_v51.md`, same folder). On 2026-11-17 Anton confirmed with Luke that it can go to `main`, including the later fact additions below.

## Why

Booklet v5.1 and the coordinators' answers changed the challenge:

- The arena is a grid of cells about 1.02 m apart, and each scene fills exactly one cell.
- Results go to a scoring server over HTTP, one task (M01-M05) at a time, with `pos` = cell centre in an organiser `arena` frame.
- Mission tasks may be encoded before the run.

The old contract describes rooms, positions in `map` and a shared `mission.yaml` with task text. This proposal moves it to cells in `arena` and per-task status. Mission_nav's proposals 1-9 (merged 2026-11-14) are kept, with the changes agreed in the review below.

## Files

| Proposed file | Replaces | Change |
|---|---|---|
| `docs/SPEC.md` | `docs/SPEC.md` | Full rewrite for v5.1; changelog entry 2026-11-16 |
| `src/lite3_interfaces/msg/Report.msg` | same | Per-finding report becomes per-task status (`task_id`, cell, `status` constants) |
| `src/lite3_interfaces/msg/Hint.msg` | same | `arena` frame; near and far cells; `hint_id`; stamp = camera frame time; stairs `position` = floor point |
| `src/lite3_interfaces/msg/AttentionRequest.msg` | same | Target is a cell plus an optional point; `room_type` removed |
| `src/lite3_interfaces/msg/MissionState.msg` | same | Comments only (FINISHING comment, alignment); no field or constant changes |
| `src/lite3_bringup/config/arena.yaml` | new | `cell_pitch_m: 1.02` |
| (deleted) | `src/lite3_bringup/config/mission.yaml` | Task data moves to perception's `competition.yaml`; mission_nav reads none of it |
| `shared.patch` | | All of the above as one patch against `origin/main` at `99b3cb2` |

`CMakeLists.txt` and `package.xml` do not change. Every message block in the proposed `SPEC.md` is byte-identical to its `.msg` file, for all four messages (checked by script, see below).

## Response to mission_nav's review

| # | Item | Outcome |
|---|---|---|
| 1 | Restore the detour cap | **Done.** The "total about a quarter of the expected run time" clause is back; "The run is about 6 minutes" is kept. (Revision 1 dropped it while the README said the confirmed rows were unchanged; that was wrong.) |
| 2 | Rewrite 6.1; assign the node to mission_nav | **Done as written.** `map -> arena` = `map -> base_footprint` at start-up, yaw only. `base_link_height_m` and the `fast_lio` line are removed. The start-pose assumption is quoted from p. 13. A `base_footprint` frame row is added. Frames table and section 10 now say mission_nav (proposed; Luke confirms). |
| 3 | Task progress row | **Done: option (a), row removed** (Anton). ACCEPTED only means a well-formed payload, and perception cannot tell whether an answer is right either. |
| 4a | Stairs `position` | **Done**, worded as "nearest observed point where the stairs meet the floor (approximate)". Perception gets it from the floor ray at the bottom of the detection box. Stairs never span two cells (Anton): this is recorded in SPEC section 1, and near = far = the stairs cell. |
| 4b | Hint `header.stamp` | **Done.** The stamp is the time of the camera frame the detection came from. On a republish it stays the newest frame that saw the feature. Perception's own spec (10.6) is corrected to match. |
| 4c | Feature identity | **Done: `uint32 hint_id` added** (Anton), plus a "Hint identity" row in 7.3. A cell-based merge rule was rejected because a curtain position near a cell boundary can flip cells between frames. |
| 5 | Optional point in `AttentionRequest` | **Done** as suggested: `bool has_point`, `geometry_msgs/Point point`. |
| 6 | Cell-coverage row | **Done.** All cells are reachable, including cells behind the curtain, terrain cells and cells beyond the stairs (Anton). There is no turn at the centre by default; SECOND_VIEW covers unresolved cells. The coordinator answer is recorded in section 1 as written, 15 Nov, with the quote "max one scene per cell / 1 cell per scene", plus a note on the booklet's room wording. |
| 7 | Drone Launch Area | **Done as written.** Preferred: mission_nav detects the opening. Fallback: a per-arena `[i, j]` in mission_nav's own config. Owner: mission_nav. |
| 8 | FINISHING timing | **Done.** Appended to the Mission state row. |
| 9 | When submissions close | **Done: recorded in section 10** as a coordinator question (Anton) with the proposed mechanism: latched `/perception/ready_to_finish` (`std_msgs/Bool`), mission_nav timeout about 5 s. It is not in the contract until both owners choose. |
| 10 | `MissionState` block mismatch | **Done: option (b).** A comment-only `MissionState.msg` change is in the patch. |
| 11 | Do not leave through the final-cell opening | **Done.** "Final cell" row added to 7.3, owner mission_nav. |
| 12 | "Reached the last cell" message | **Done.** Added to section 10, owner Anton (coordinators). |
| 13 | Hazard symbol list | **Done.** The coordinator answer is recorded in section 1 as written, 15 Nov, with the quote. No open question remains. |

## Added after the review: facts from bag `lite3_20261111_113754` (2026-11-17)

These are verified facts, not design changes, but Luke has not seen them yet. Each was checked against the bag's `metadata.yaml`, one message per topic and `/tf_static`.

- **Section 3, Lidar row:** message types for `/livox/lidar`, `/livox/points` (fields, about 10 Hz) and `/livox/imu`, all in frame `livox_frame`.
- **Section 3, Robot topics row:** message types and frames for `/leg_odom`, `/leg_odom2`, `/imu/data`, `/joint_states`, `/us_publisher/ultrasound_distance`, `/tf` and `/tf_static`. The bag was hand-carried, so `/tf` was empty and odometry did not move; the row says so.
- **Section 3, Front camera row:** colour HFOV is 69.6 deg at 640 x 480 (from `camera_info`), not the 90 deg team figure. Depth is not registered to colour by default.
- **Section 6 frames table:** `livox_frame` replaces "TODO(mission_nav): name". The Orbbec frame names are listed. The `/tf_static` mounts are given (camera pitched about 20 deg down, lidar about 15 deg); whether they are measured or driver defaults is UNVERIFIED. Mission_nav decides whether `livox_frame` stays in the robot's `/tf_static` or moves into the URDF.
- **Section 7.3, Cell coverage row:** with the corrected front FOV, the cameras cover about 290 deg, not 310. The no-turn default is unchanged.

## Added 2026-11-17: side cameras

- **Section 3, Side cameras row:** models, device paths in the container, `v4l2_camera` driver and topics (verified on the robot).
- **Section 6 frames table:** `left_camera_optical_frame` and `right_camera_optical_frame` are replaced by `cam_left` and `cam_right` (mounts) plus `cam_left_optical_frame` and `cam_right_optical_frame` (images), matching the tested `/cam_left` and `/cam_right` namespaces.
- **Section 10:** the side-camera row now covers only mounts and the port assignment.

## Agreement

Luke agreed on 2026-11-17, through Anton. The changelog and the 7.2, 7.3, 6.1 and section 10 notes now say "agreed".

## Effect on existing code

- **mission_nav** (Luke agreed to update after the shared commit): `msg.id` becomes `msg.task_id` in `mission_control_node.py`, `/reports` depth goes from 100 to 20, plus room wording, D5 and the P3 gate. New: `Hint.hint_id` and `AttentionRequest.point` are available.
- **perception**: the reporter, contract QoS and markers move to the new messages in P0 task 7 (`docs/perception/plans/PLAN_P0_PERCEPTION.md`).

## Checks done (revision 2)

- `git apply --check shared.patch` on `origin/main` `99b3cb2` (latest at the time): passes.
- With the patch applied in a scratch worktree:
  - a script compared each of the four message blocks in `docs/SPEC.md` with its `.msg` file: all byte-identical;
  - `colcon build --packages-select lite3_interfaces lite3_bringup` succeeded;
  - `ros2 interface show` lists `Hint.hint_id` and `AttentionRequest.has_point` and `point`.
- Not run: mission_nav's test suite against the new messages.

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

Then rebase both sections' branches onto the result and clean-build them.
