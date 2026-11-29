# Perception test logs

Raw output from HUMAN gate tests and recordings, kept as evidence. The history (`../HISTORY_PERCEPTION.md`) records results and decisions; this folder holds the files behind them.

## Layout

```
logs/
  <YYYY-MM-DD>_P<n>_<test>/      one folder per test run, e.g. 2026-11-17_P1_H1
    README.md                    what was run, by whom, commit, result, file list
    nuc/                         files written on the NUC
    workstation/                 files written on the workstation
    laptop/                      files written on your own computer (screenshots, notes)
    dev/                         files written on the dev machine (offline analyses)
    terminals/                   transcripts of terminal sessions
```

## Rules

1. **One folder per test run**, named `<YYYY-MM-DD>_P<n>_<test>`, where `<test>` is the gate test ID (`H1`, `G3`, ...), or a short name for an analysis that is not a gate test (`bag_detection`). The date comes first, so the folders sort in time order. A re-run gets a new folder; a second run on the same day adds `_2`.
2. **One subfolder per machine** that wrote the files: `nuc/`, `workstation/`, `laptop/`, `dev/`, plus `terminals/` for transcripts. Only the subfolders a run needs exist.
3. **File names stay as the procedure wrote them**, so they match the commands in the phase plan. Files are not edited.
4. **Each file is stored once**, under the machine that produced it, even if it was copied between machines.
5. **Each run has a `README.md`**, linked from the history's gate entry. It gives the test and pass criterion, the date, who ran it, the commit tested on each machine, the bag used (by name; bags are not committed), the result, and what each file is.
6. **Not committed:** bags, `.pid` files, `.DS_Store`, anything large. The bags stay on the workstation.

Procedures written from P1 H2 onwards create one log folder per run on each machine (`LOG=~/perception_logs/<run>`). Bringing a run into the repo is then one copy per machine, into `logs/<run>/<machine>/`.

## Runs

| Run | Test | Result | Summary |
|---|---|---|---|
| [2026-11-17_P1_H1](2026-11-17_P1_H1/README.md) | P1 H1: side cameras on the robot | Pass | Sides confirmed (port 1 left); frame IDs; rates and CPU; `yuv422_yuy2` chosen (22% CPU against 115% for `rgb8`); MJPG unsupported |
| [2026-11-17_P1_G3](2026-11-17_P1_G3/README.md) | P1 G3: bag replay rates | Pass | Front 96%, left 98%, right 98% of target on the NUC; bag `walk_cells_provisional_20261117` |
| [2026-11-17_P1_bag_detection](2026-11-17_P1_bag_detection/README.md) | P1 analysis (not a gate test): detector offline on the G3 bag | n/a | Pipeline works on all three cameras; left near-misses (scores 0.2-0.3); right misses the prints beside the QR codes even at 0.10; real people and legs give false survivors. Supports P8 |
| [2026-11-18_P1_H2](2026-11-18_P1_H2/README.md) | P1 H2 day 1: `lite3_launcher` checks (Part A) | Part A pass; Part B void | All stack checks pass; `/tf` published in `lite3_manual`; no velocity commands. Part B void: right camera failed to open (`Permission denied`) |
| [2026-11-19_P1_H2](2026-11-19_P1_H2/README.md) | P1 H2: detector load with SLAM and Nav2 (`lite3_launcher` proxy) | Pass | `t2`: front 9.8 Hz sitting and 10.0 Hz walking, sides 3.0 Hz, perception PSS 530 MB; stack rates unchanged, stack CPU 62-65% to 103-112%; INT8 halves inference (17 ms) |
| [2026-11-19_P1_H3](2026-11-19_P1_H3/README.md) | P1 H3: debug images with printed survivors | Pass | All three cameras judged usable by Anton. Prints at 0.5-1 m found, mostly at 0.8-0.9; one miss (print at a steep angle), crouching pose flickers; real people boxed as survivors. Annotations and later-data segments in `dev/collage_annotations.csv` |
| [2026-11-29_WRAPUP](2026-11-29_WRAPUP/README.md) | Wrap-up replays of walk B for the demo video and the dashboard capture (not a gate test) | R5 pass (live VLM) | Live VLM: 4/4 scenes, every final answer right. Replay on recorded answers with the dashboard: stairs-window race only |
