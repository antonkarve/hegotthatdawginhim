# Sparse scene boxes (2026-11-26)

Can the scene-box method (spec 10.9) work at the course server's query rate? Recorded Gemini box answers of walks A and B (`~/perception_logs/scene_boxes_{A,B}`, 1 Hz x 3 cameras, placed by lidar on 2026-11-24) are subsampled to course-server budgets and scored again with `tools/scene_boxes.py score` (depth bias -1, unique greedy). Walk A's recording covers 92 s, walk B's 253 s. The production rule (`box_min_frames` 4) on all frames: A 2/0/2, B 4/0/0 (right / wrong / missing of 4 scene cells).

## Uniform sampling (`gemini_uniform_sweep.txt`, now `tools/sparse_boxes.py`)

One query every delta s; every start offset; right scene cells min / median / max.

| Pattern, min frames 2 | A (92 s) | B (253 s) | B offsets with a false cell |
|---|---|---|---|
| front every 6 s (A 15, B 41 queries) | 1 / 1 / 2 | 3 / 3 / 3 | 0/6 |
| front every 8 s (A 11, B 31) | 1 / 1 / 2 | 1 / 3 / 3 | 0/8 |
| front every 12 s (A 7, B 21) | 0 / 0.5 / 2 | 0 / 2.5 / 3 | 0/12 |
| cameras in turn every 6 s | 1 / 1 / 1 | 0 / 0.5 / 2 | 4/6 |
| sides every 6 s | 1 / 1 / 1 | 1 / 1.5 / 3 | 3/6 |
| all three every 18 s | 1 / 1 / 1 | 3 / 3 / 3 | 0/6 |

No wrong scene on any scene cell with min frames 2. Min frames 1 adds right cells in places but gives false cells on many offsets; min frames 4 loses almost everything.

## Selective sampling (`select_sim.py`, methods 1 and 2 of 2026-11-26)

Robot heading from the bag's `/tf`, camera heading = robot + nominal mount (front 0, left +90, right -90 deg); walls from the final `/map`. One query at most every 8 s.

| Rule | A | B |
|---|---|---|
| walls3: three-walled cells, frame outside the cell, 0.7-3.2 m, aimed within 25 deg, through the open side within 35 deg, no wall between, 2 frames per cell | 6 queries, 1/0/3 | 2 queries, 1/0/3 |
| walls2: also two walls at a corner | 6 queries, 1/0/3 | 4 queries, 1/0/3 |
| axis: camera along a grid row or column within 10 deg | 11 queries, 0/0/4 | 26 queries, 1/0/3 |

Few frames qualify (the walks were not driven to face scene openings), and walk B's map shows three walls only for the workshop.
