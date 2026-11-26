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

## Line-of-sight coverage (`coverage_sim.py`, `coverage2.py`; owner's method 2 as refined 2026-11-26)

A frame is sent when its camera points along a grid axis (within 15 deg), the robot is within 0.3 m of that row's or column's centre line, and the cells down that line (to the first wall in the final map, at most 4) include one not yet seen from that direction; then those cells count as seen. All three cameras; nominal mount yaws.

| Variant | A | B |
|---|---|---|
| each line once, gap 4 s | 7 queries, 1/0/3 | 26 queries, min frames 1: 3/0/1, no false cell; min frames 2: 1/0/3 |
| each line once, gap 8 s | 7 queries, 1/0/3 | 21 queries, min frames 1: 2/0/2 with a false kitchen at (3, 1) |
| each line twice (second view from another spot), gap 4 s | 12 queries, 1/0/3 | 38 queries, 2/0/2 |
| each line twice, gap 6 s | 10 queries, 1/0/3 | 29 queries, min frames 2: 3/0/1, no false cell |
| each line twice, gap 8 s | 9 queries, 1/0/3 | 24 queries, 1/0/3 |

Against uniform front every 6 s (B 41 queries, 3/0/1 on every offset): the same best result from fewer queries, but less stable across settings. These walks were driven by hand; under mission_nav's grid driving far more frames would be axis-aligned on a centre line. The side-camera boxes were placed with the mount values before the 2026-11-26 refit.
