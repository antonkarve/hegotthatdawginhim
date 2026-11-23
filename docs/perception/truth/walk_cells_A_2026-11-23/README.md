# Ground truth for walk_cells_A_2026-11-23

Same columns and conventions as `../walk_cells_A_2026-11-20/README.md`. Filled in during the 2026-11-23 session (`docs/perception/plans/RECORDING_DAY_2026-11-23.md`), then converted with `tools/truth_from_csv.py`.

## Grid used in the CSVs (differs from the template)

The arena used on 23 Nov did not match the layout plan, so the CSVs use Anton's own grid: cell (0, 0) is the bottom-left cell of his map, and **the robot starts in his cell (0, 1)**. Axes agree with `arena` (+x the start heading, +y to its left), so arena = CSV - (0, 1) cell, i.e. y_m - 1.02. `tasks.csv` uses the same grid. Convert with:

```bash
python3 src/perception/lite3_perception/tools/truth_from_csv.py docs/perception/truth/walk_cells_A_2026-11-23 \
  --bag bags/walk_cells_A_2026-11-23 --layout A --base-height 0.34 --pose-valid 0 92.3 --cell-offset 0 1
```

Poses are valid to 92.3 s only (SLAM step at 92.4 s, `HISTORY_PERCEPTION.md` 2026-11-24). The map's start cell (0, 1) to end cell (5, 2) span is noted here because those two rows had no item kind.
