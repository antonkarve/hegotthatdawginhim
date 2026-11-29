# 2026-11-29 wrap-up replays

Not a gate test: the replays behind the demo video and the dashboard capture (`../../final/MEDIA.md`).

- Date: 2026-11-29. Run by Claude (agent) on the dev machine, on Anton's instruction.
- Commit: branch `perception/wrapup` from `main` `2ff5b06`, with the wrap-up tools.
- Bag: `walk_cells_B_2026-11-23`, with `../../truth/walk_cells_B_2026-11-23/` (truth, tasks, mounts).
- Command: `src/perception/lite3_perception/tools/demo_replay.sh <out>`; domain 42, localhost only, dry-run scoring.

| File | Run | Result |
|---|---|---|
| `dev/r5_live.txt` | Live VLM (740 replies) | `test_bag_mission.py` PASS: 4/4 scene cells, every task's last submission right, three wrong provisional survivor submissions replaced |
| `dev/r5_dashboard_replay.txt` | Recorded replies of the live run; dashboard captured | FAIL only on the stairs-window race (query of (4, 0) at 215.1 s, ON_STAIRS injected at 215.0 s); scenes and final answers right |

Outputs bags, VLM replies, videos and stills stay in `~/perception_logs/2026-11-29_wrapup/` and `~/perception_logs/2026-11-29_wrapup_dash/` on the dev machine (not committed).
