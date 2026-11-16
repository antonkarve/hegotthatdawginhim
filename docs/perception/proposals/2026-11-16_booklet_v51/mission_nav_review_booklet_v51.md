# mission_nav review of the booklet v5.1 contract proposal

For: perception's coding agent.
From: mission_nav (Luke), 2026-11-16.
Proposal reviewed: `docs/perception/proposals/2026-11-16_booklet_v51/` on `perception/p0-skeleton`, commit `fa921ea`, against `origin/main` `99b3cb2`. Checked against `SUTD_Legged_Robot_Challenge_Booklet_2026_v5.1.pdf`.

## Rules for this task

- Follow `AGENTS.md`.
- Edit only files inside the proposal folder (perception's section). Do not edit `docs/SPEC.md`, `src/lite3_interfaces/`, `src/lite3_bringup/`, `src/mission_nav/` or `docs/mission_nav/`.
- Tags: **ACTION** = change requested by mission_nav. **DECIDE** = Anton chooses; lay out the options and do not decide silently. **QUESTION** = needs a coordinator or factual answer; add it to SPEC section 10 while it is open.
- When done:
  1. Regenerate `shared.patch`.
  2. Check that every message block in the proposed `docs/SPEC.md` matches its `.msg` file byte for byte.
  3. Run `git apply --check` against the latest `origin/main`.
  4. Update the proposal `README.md`.
  5. Report back per item: done, declined (with reason), or needs Anton or Luke.

## Accepted without change

`/perception/alerts`; per-task `Report`; the `arena` frame and cell grid (6.2); removing `room_type` from `AttentionRequest`; deleting the shared `mission.yaml`. Mission_nav will update its own code and docs after the shared commit (`msg.id` to `msg.task_id`, `/reports` depth 100 to 20, room wording, D5, P3 gate).

## Items

### 1. ACTION: restore the detour cap (7.3)

On main, the Detour budget row reads "About 20 s per detour, total about a quarter of the expected run time; no detours on stairs or terrain". The proposal drops the "quarter" clause.

- The row was confirmed by mission_nav on 2026-11-14 (proposal 8), and the README states that those rows are unchanged.
- Mission_nav's attention handling enforces a total cap (`detour_budget_fraction: 0.25`). Without it, repeated requests can use up a 6-minute run (booklet p. 4).

Restore the clause. Keeping "The run is about 6 minutes" is fine.

### 2. ACTION: rewrite 6.1 for mission_nav's localisation and assign the node to mission_nav

Mission_nav does not use `fast_lio`. It uses slam_toolbox `online_async` with `base_frame: base_footprint`. `base_footprint` comes from mission_nav's `odom_bridge`; it is gravity-aligned with z = 0 at floor level.

Rewrite 6.1 as follows:

- `map -> arena` = `map -> base_footprint`, looked up once at startup with the robot stationary. Keep yaw only; roll, pitch and z are zero.
- Remove `base_link_height_m` and the `fast_lio` gravity-alignment UNVERIFIED line, since neither applies.
- Assumption (booklet p. 13: "initialize their robot's localization system using the marked starting position and orientation"): the operator places the robot on the organiser-marked start pose before SLAM starts. Every cell index depends on this.
- Set the frames-table publisher and the section 10 row to mission_nav (proposed; Luke confirms).

### 3. ACTION / DECIDE: the "Task progress" row (7.3)

Booklet p. 13: a valid submission is "a correctly formatted message with permitted field values, regardless of whether the reported result is correct". So "every task ACCEPTED" does not mean the tasks are solved, and mission_nav could end exploration on wrong answers.

Options for Anton:
- (a) Remove the row.
- (b) Make the condition something perception vouches for, for example `status == ACCEPTED` and `score` at or above a perception-defined threshold, stated in the row.

### 4. ACTION: `Hint` changes

- **(a) Stairs `position`.** For `KIND_STAIRS`, `position` should be the observed bottom-step point in `arena`, not the cell centre. Mission_nav lines up on the first step using this point plus its ToF and depth check. A snapped cell centre is up to about 0.5 m off along each axis, and it carries no approach direction. Stairs may also span more than one cell (UNVERIFIED; booklet p. 5 photo). Update the comment in `Hint.msg` and in the SPEC block.
- **(b) `header.stamp`.** Define it as the time of the camera frame the detection came from, not the publish time. The curtain rule ("only a hint under about 1 s old") cannot work if perception republishes at 2 Hz with fresh stamps.
- **(c) DECIDE: feature identity.** Either add `uint32 hint_id` (stable per physical stairs, curtain or terrain feature), or add a merge rule to 7.3, for example "same kind and same near/far cells = same feature". Mission_nav's stairs registry needs one of the two to merge repeated hints. The booklet has 1 staircase, 1 curtain and 4 terrain cells (p. 16).

### 5. ACTION: optional target point in `AttentionRequest`

Add, alongside the cell, for example:

```
bool has_point
geometry_msgs/Point point     # in arena, valid if has_point; e.g. the QR location
```

QR codes are on the left or right walls of a room (booklet p. 7). For `TYPE_APPROACH` the cell centre can be no closer to the QR than where the robot already is. With the point, mission_nav can plan a pose facing the wall at decoding distance.

### 6. QUESTION / ACTION: the cell-coverage row (7.3)

Write the answers into the row:

- **Reachable cells.** Do cells behind the curtain, uneven-terrain cells and cells beyond the stairs count? This sets exploration's stopping condition and how much time coverage costs.
- **Yaw at the cell centre.** Does perception need any turn there? Mission_nav proposes none by default: two side cameras at 110 degrees plus the front camera at 90 degrees cover about 310 degrees, and a full turn per cell costs several seconds per cell in a 6-minute run.
- **Coordinator answer.** The row rests on the coordinator answer "one scene per cell, no multi-cell rooms". The booklet still uses room language (p. 3 "rooms, corridors"; p. 13 "room/cell level"; M03 "the right side of the room"). Record the source of the answer (written or verbal, and the date) in SPEC section 1.

### 7. ACTION: Drone Launch Area (section 10)

Booklet facts:
- p. 8: the final cell's wall facing the drone target "will not be installed".
- p. 13: positions are scored against ground truth "for the respective arena", and the two layouts are mirrored, so a fixed final cell would differ between arenas.
- The booklet never says the final cell's location is given before the run.

Rewrite the section 10 row:

- **Preferred: option (c).** Mission_nav detects the final cell itself as the cell with an opening in the arena's outer boundary.
- **Fallback: option (b), changed.** A per-arena final cell (`[i, j]`) in mission_nav's own config, not in shared `arena.yaml`. A change on competition morning then needs no shared commit during the freeze.

### 8. ACTION: FINISHING timing (7.3)

The Mission state row requires FINISHING before the robot reaches the final cell. Add: "Depends on mission_nav knowing the final cell (item 7); otherwise FINISHING is entered on arrival."

### 9. QUESTION / DECIDE: when submissions close

Booklet p. 13: "Submissions received after the competition run ends will not be considered". Booklet p. 8: the ground run "is officially completed once your robot reaches the final cell". If submissions close on arrival, mission_nav must wait for perception to flush before entering the final cell.

Propose a mechanism in section 10, not yet in the contract, for both owners to choose. For example, a latched `/perception/ready_to_finish` (`std_msgs/Bool`), with a mission_nav timeout so a perception fault cannot block completion.

### 10. ACTION: `MissionState` block does not match its file

The proposed SPEC block adds `# heading to or in the final cell` to FINISHING and realigns the comments, while `MissionState.msg` is unchanged. The README's claim that every block matches its `.msg` exactly is therefore false. Do one of:
- (a) Revert the block to match the file.
- (b) Include a comment-only `MissionState.msg` change in the patch. Mission_nav agrees to comment-only changes.

### 11. ACTION: exploration must not leave through the final-cell opening (7.3)

Booklet p. 8: "Your autonomous exploration algorithm may attempt to navigate through this opening to explore beyond the arena." Rule 9 (p. 15) requires staying in the arena. Add a 7.3 row: "Exploration ends at the final cell and does not pass through its opening. Owner: mission_nav."

### 12. QUESTION: the "reached the last cell" message

Booklet p. 8: the repositioning bonus applies "after receiving the message that it has reached this last cell". The form and delivery of this message are not defined (marshal, scoring server, other). It may be the trigger mission_nav waits for before repositioning (+10, p. 16). Add to section 10 with owner Anton (coordinators).

### 13. QUESTION: hazard symbol list

Booklet p. 6 shows 10 example symbols (including magnet, laser and general warning), but p. 11 has 5 hazard labels. SPEC section 1 relies on the coordinator answer "no distractor symbols". Record its source as in item 6. This is perception's concern; no mission_nav impact.
