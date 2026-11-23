# Ground truth for walk_cells_B_2026-11-23

Same columns and conventions as `../walk_cells_A_2026-11-20/README.md`. Filled in during the 2026-11-23 session (`docs/perception/plans/RECORDING_DAY_2026-11-23.md`), then converted with `tools/truth_from_csv.py`.

## Notes on this walk's CSVs

- Grid: the robot starts in cell (0, 0), so no offset is needed (`truth_from_csv.py` without `--cell-offset`). Poses are valid for the whole walk.
- Removed rows `start_pos` (0, 0) and `end_pos` (5, 2) from items (no item kind).
- `tasks.csv` and `competition.yaml`: this layout's own mission (Anton asked for one task per M01-M05 theme, 2026-11-24); see `competition.yaml` for the targets.
