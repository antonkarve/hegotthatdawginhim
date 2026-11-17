# Shared change proposal: cells that are missing or have a blocked centre (2026-11-17)

From: perception (Anton). Needs: agreement of both owners. The "Cell coverage" row is part of the interface contract (`docs/SPEC.md` section 7.3, `AGENTS.md` section 3).

This folder holds a proposed version of a shared file. Nothing here is live until both owners agree and Anton applies it in a shared-only commit (`ALLOW_SHARED=1`).

**Status:** agreed. Anton approved the wording and the closest-approach trigger on 2026-11-17 and keeps his attribution for the two arena facts. Luke agreed on 2026-11-17. The perception-spec consequences below are applied on this branch. Anton applies `shared.patch` in a shared-only commit.

## Why

The 7.3 "Cell coverage" row says "All cells are reachable" and asks exploration to pass within about 0.25 m of the centre of every cell. Neither holds in general (Anton, 2026-11-17):

- **Blocked centres.** Props in a scene cell, such as furniture, may leave no room for the robot at the cell centre. These are the cells that matter most for M01-M03 and M05.
- **Missing cells.** The competition layout need not fill a rectangle of the grid. Grid positions left out of the layout are not cells and cannot be entered, so the robot must not expect to reach them.

## Changes to `docs/SPEC.md`

| Section | Change |
|---|---|
| 1, Arena | Two notes: the layout may leave out grid positions; props may block a cell centre |
| 6.2, Cells | The grid is a coordinate system: a cell index does not mean the cell exists or that its centre is free |
| 7.3, Cell coverage | See below |
| 11, Changelog | Row for 2026-11-17, agreed by Anton and Luke |

What changes in the "Cell coverage" row:

| Before | After |
|---|---|
| Exploration passes within about 0.25 m of the centre of every cell | Exploration visits every cell the robot can enter. It gets within about 0.25 m of the centre where the centre is free; otherwise it goes to the free point nearest the centre inside the cell |
| All cells are reachable, including cells behind the curtain, uneven-terrain cells and cells beyond the stairs | Those cells are still to be visited. Mission_nav decides from its map which cells exist and can be entered, and never requires reaching a grid position outside the layout or a blocked centre |
| Perception queries each cell from near its centre | Perception queries each cell at the robot's closest approach to its centre on a pass through the cell |

Unchanged:

- no turn on the spot by default;
- SECOND_VIEW for a cell perception cannot resolve;
- mission_nav finds cells itself;
- perception sends no cell boundaries.

`shared.patch` holds the whole change as a patch against `origin/main` at `d70c814`. `git apply --check` passes. No message, QoS or config changes.

## For mission_nav (Luke)

- Exploration goals for a cell whose centre is occupied in the costmap move to the nearest free point inside that cell.
- Grid positions outside the mapped layout are not exploration targets.
- APPROACH and SECOND_VIEW targets are cells. If a target cell's centre is blocked, the same rule applies, and mission_nav may decline the request as before.
- The mission_nav spec has no text that assumes reachable centres, so only behaviour changes.

## Consequences for the perception spec (perception-internal; applied)

These are not part of the shared change, but the new 7.3 wording depends on the first item. Anton approved them on 2026-11-17, and they are applied in `SPEC_PERCEPTION.md` on this branch. A P6 AUTO gate test for the trigger was added.

1. **Query trigger (10.1).** Today a cell is queried only when `base_link` comes within 0.25 m of its centre. A cell whose centre is blocked would never be queried, and those are exactly the scene cells. Proposed: keep the 0.25 m trigger, and add a closest-approach trigger:
   - While `base_link` is inside the cell, at least `query_min_inside_m` (0.15) from each of its boundaries, the reporter tracks the smallest distance to the centre on the current pass.
   - When the pass ends, the cell is queried with the frames from the moment of closest approach. A pass ends when the robot leaves that inner region, or when the distance grows by `query_retreat_m` (0.1) past the minimum.
   - The frame ring buffers keep `frame_buffer_s` (5) so those frames are still available.
   - The other conditions stay: query count, mission state, and later passes only while unresolved.
2. **Open-view check (10.2).** Cast from the camera's position at frame time, not from the cell centre. Off-centre, the cell centre no longer says where the camera was.
3. **Prompt (10.3).** "Images from inside one cell", not "from near its centre".
4. **Wording.**
   - 6.3: QR codes are read "from inside the cell", not "from the cell centre".
   - Bags table: `walk_cells` passes "as close to each cell centre as the props allow".
   - The P3 HUMAN QR test keeps "robot at the cell centre": the setup chooses a free cell, so the test is not weakened.
