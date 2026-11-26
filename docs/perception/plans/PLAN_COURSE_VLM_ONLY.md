# Plan: course VLM only (rule update, 2026-11-26)

Branch `perception/course-vlm-only`. Out-of-phase work on the owner's instruction (Anton, 2026-11-26).

## Goal and scope

A rule update allows no cloud VLM other than the course scene-understanding server for scene detection. So:

1. Remove every use of Gemini for scene understanding on the robot. Done in `499d35a`: `scene_query` is course-only and refuses any other backend; `vlm.cloud` leaves `competition.yaml`; the cloud parameters leave `perception.yaml`; `bringup.sh` loads no key; the scene eval tools are course-only. Scene boxes, which came from Gemini, are off (`scene_source: cells`, both `scene_box_requests_topic: ""`), so scenes come from the P6 cell queries again.
2. A test of how fast the course server answers scene images from earlier bags, and whether it returns bounding boxes: `tools/course_vlm_bench.py` (`5ab82da`, spec 12.5).
3. Then tune scene understanding for the course server from the results ("Decisions it feeds" below, after the benchmark).

## Tests

| Type | Test | Pass when | Result |
|---|---|---|---|
| AUTO | `colcon test --packages-select lite3_perception lite3_dashboard` | 0 failures | 925 tests, 0 failures, 10 skipped, on `5ab82da` |
| AUTO | `test_scene_query_node.py`: a `cloud` backend or box backend stops the node | Passes | Pass |
| AUTO | `test_course_vlm_bench.py`: the tool against the mock course server (both tests, both box formats, sizes, concurrency, no-server stop, dry run, size limit) | Passes | Pass |
| AUTO | `test_vlm_bench.py`: box prompt formats, reply form checks, coordinate range, latency summary | Passes | Pass |
| AUTO | Dry run on walks A and B (`--dry --frames 6`) | 12 moments, 48 request images | Pass (dev machine, 2026-11-26) |
| AUTO | Export of walks B and A (`--frames 8 --export`) | 16 moments with all 9 scene-cell stops, 48 images | Pass (dev machine, 2026-11-26) |
| HUMAN | Benchmark on RI_network (procedure below) | Results recorded; see "Decisions it feeds" | Pending |

## HUMAN: course server benchmark

No bags are needed on the RI_network machine: the frames come from one archive, `course_bench_samples_2026-11-26.tar.gz` (13 MB), which is `bags/course_bench_samples_2026-11-26.tar.gz` on the dev machine. It holds 16 moments: every stop in a scene cell (9: walk B workshop, clinic x3, kitchen x3; walk A kitchen, cleaning_room) plus 7 others. Each moment has its left, front and right frames as JPEGs, and `manifest.json` lists them with the truth scene. Any machine on RI_network that reaches `http://192.168.10.141:8000` can run the benchmark. It sends no motion command.

**Steps.**

1. Copy the archive to the RI_network machine's workspace root, `~/hegotthatdawginhim/` (USB stick, or `scp` from the dev machine):

   ```bash
   scp ~/hegotthatdawginhim/bags/course_bench_samples_2026-11-26.tar.gz <user>@<workstation>:~/hegotthatdawginhim/
   ```

2. Get the branch and build:

   ```bash
   cd ~/hegotthatdawginhim
   git fetch origin && git checkout perception/course-vlm-only && git pull
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --packages-up-to lite3_perception && source install/setup.bash
   ```

3. Unpack the archive into `bags/` and check it. The archive holds the folder `course_bench_samples_2026-11-26/`, so this gives `~/hegotthatdawginhim/bags/course_bench_samples_2026-11-26/`:

   ```bash
   cd ~/hegotthatdawginhim
   mkdir -p bags
   tar xzf course_bench_samples_2026-11-26.tar.gz -C bags
   ls bags/course_bench_samples_2026-11-26/*.jpg | wc -l              # expect 48
   ls bags/course_bench_samples_2026-11-26/manifest.json              # must exist
   ```

4. Check the server:

   ```bash
   curl -s -m 5 http://192.168.10.141:8000/health     # expect {"status": "ok", ...}; note the model name
   ```

5. Main run, 16 cell + 96 box queries, about 7 min at 3.5 s each:

   ```bash
   python3 src/perception/lite3_perception/tools/course_vlm_bench.py \
       --samples bags/course_bench_samples_2026-11-26 --out ~/perception_logs/course_bench/main
   ```

6. Image size against latency, cell queries only, 64 queries, about 4 min:

   ```bash
   python3 src/perception/lite3_perception/tools/course_vlm_bench.py \
       --samples bags/course_bench_samples_2026-11-26 --tests cell \
       --sizes 1024x768 640x480 --repeat 2 --out ~/perception_logs/course_bench/sizes
   ```

7. Only if the organisers allow parallel queries per group: step 6 with `--concurrency 3 --out ~/perception_logs/course_bench/conc`.

8. Open `~/perception_logs/course_bench/main/overlays/` and check about 10 overlays per format: do the boxes sit on the props, signs and printed people?

**Record.** Both `summary.txt` files (paste them back). Per format: the share of replies with at least one in-range box, the coordinate range used, your by-eye verdict on placement (good / rough / wrong). The `/health` model name. Copy the two output folders to `docs/perception/logs/2026-11-26_COURSE_BENCH/` (without `frames/`) or send them.

**Pass criterion.** The run completes and every number above is recorded. This is a measurement, not a threshold. The decisions below follow from it.

**How the archive was made** (dev machine, with the bags; to remake it):

```bash
python3 src/perception/lite3_perception/tools/course_vlm_bench.py \
    --bag bags/walk_cells_B_2026-11-23 --truth docs/perception/truth/walk_cells_B_2026-11-23/truth.yaml \
    --bag bags/walk_cells_A_2026-11-23 --truth docs/perception/truth/walk_cells_A_2026-11-23/truth.yaml \
    --frames 8 --export bags/course_bench_samples_2026-11-26
tar czf bags/course_bench_samples_2026-11-26.tar.gz -C bags course_bench_samples_2026-11-26
```

## Decisions it feeds (after the benchmark)

- **Scene boxes back on?** Only if one format gives in-range boxes on most replies, they sit on the props by eye, and the latency allows a useful rate: one query at a time per group, shared with the cell queries. At 3.5 s that is about 17 queries a minute in total, against Gemini's 180 a minute at 1 Hz x 3 cameras. That would mean `xyxy_px` in production if it beats `box2d`, one camera (front) or a mosaic per box request, and a much lower `scene_box_rate_hz`, with `box_min_frames` and `box_confirm_frames` re-tuned.
- **Cell queries:** image size (`MAX_W`, `MAX_H` in `scene_query`, the mosaic tile size) from step 2; `timeout_s` (8 now) from the p95 latency; `scene_min_requests` (2) against how many queries a run allows.
- **Prompt:** the course server has no structured output, so replies are free text. The valid-reply rate shows whether the prompt needs tightening.

## Risks and open questions

- **P4 gate change: approved** (Anton, 2026-11-26). The P4 AUTO gate "Node against two mock HTTP servers" lost "a slow backend does not delay the other", the cloud cooldown and the missing-key tests; two new tests check that any non-course backend is refused. Spec 15 P4 row updated.
- **Offline labelling tools: allowed** (Anton, 2026-11-26). Offline labelling for development may use Gemini; only live VLM use is not allowed. `tools/gemini_label.py`, `tools/relabel_terrain.py` and `tools/gemini_client.py` stay.
- **Fewer scenes without boxes.** Cell queries resolved 1 of 4 scene cells on walk B and 0 of 4 on walk A in the 2026-11-24 replays (spec 10.9 "Why these values"). Until boxes come back, cells the robot never enters get no scene.
- **Concurrency rule.** The handout's "one query at a time per group" may be a rule, not just server behaviour. The concurrency probe is off by default for that reason.
- **Shared `docs/SPEC.md`:** proposal (`docs/perception/proposals/2026-11-26_course_vlm_only/README.md`) agreed by all owners 2026-11-26 and applied; committed by Anton with `ALLOW_SHARED=1`.
