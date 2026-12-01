# Demo video and dashboard capture

Both are made from the same source: the held-out practice-arena walk `walk_cells_B_2026-11-23` (253 s, all three cameras, lidar, SLAM pose and map), replayed through every perception node on 29 Nov 2026 with the live cloud VLM and dry-run scoring. That replay passed the P6 R5 mission gate: all four scene cells right, and every task's final answer right.

The video files are large and stay out of git, in `~/perception_logs/2026-11-29_wrapup/` on the dev machine:

| File | What |
|---|---|
| `video/perception_demo_walkB.mp4` | The demo video, 4 min 32 s, 1920 x 1080, 15 fps, H.264, captions only (52 MB); one topic per section, then everything together |
| `video/perception_demo_walkB_v1.mp4` | The first cut (3 min 35 s), with every layer in every section |
| `../2026-11-29_wrapup_dash/dashboard/dashboard_walkB.mp4` | The dashboard during the replay, real time, 1920 x 1410 |
| `../2026-11-29_wrapup_dash/dashboard/still_*.png`, `final_*.png` | Dashboard stills every 15 s of bag time, and each main tab at the end |
| `outputs/` | Everything perception published during the live replay (a bag) |
| `replies.jsonl` | Every VLM reply of the live replay, reusable as a replay cache |

## 1. Demo video

### Layout

![Frame from the VLM chapter](media/demo_vlm.jpg)

- **Top bar:** chapter, caption, bag time, playback speed, mission state.
- **Camera row:** left, front and right. Detector boxes are solid, coloured by class, with their score. VLM boxes are dashed, cyan for items and red for hazard signs, labelled with the item and the scene it suggests. The lidar points inside each box are drawn in depth colours (red near, blue far), and each placed box is labelled with its range and cell (`0.98 m -> cell (0,1)`).
- **Arena map (bottom left):** the SLAM occupancy grid in the arena frame, the cell grid, resolved scenes as coloured cells, the robot and its trail, a horizontal slice of the current lidar scan, each camera's field of view as a wedge, a ray from the camera to every box placed in the last 0.8 s, recent placements as dots, hints by kind, attention requests as rings on their target cells, and task IDs on their cells.
- **Feed (bottom right):** the reporter's cell map (scene and items per resolved cell), the latest cell query's mosaic with the VLM's answer, and an event log (VLM answers, QR decodes, hints, attention requests, task submissions, mission states).
- **Task bar:** M01-M05 with the current answer and status.

The map is how lidar fusion becomes visible: a box in a camera, the ray from that camera to where the lidar put it, and the cell it lands in, all at once.

**One topic per section.** Each section shows only what it is about: its own boxes in the cameras, its own layers on the map (with a legend of just those), and its own panels and events in the feed; sections without feed content show a few bullet notes instead. The task bar appears only in the tasks section and the final one. The last section then shows everything together. These views are set per segment in `tools/demo_walkB.yaml` (`layers`, `classes`, `map_classes`, `feed`, `events`, `notes`, `footer`).

### Chapters (4 min 32 s)

| # | Chapter | Bag time | Cameras | Map |
|---|---|---|---|---|
| | Title, pipeline diagram | | | |
| | The robot and its sensors | 60-70 s | images only | robot, trail, camera views, lidar slice |
| 1 | Fine-tuned detector | 131-137 s and 203-209 s side by side with the COCO baseline; then one clip per class | that clip's class only, no lidar | robot and trail |
| 2 | QR codes | 55-60 s (half speed), 88-93 s | QR boxes and decoded text | QR placements and their rays |
| 3 | Lidar fusion | 70-74 s, freeze at 74.5 s, 76-90 s | detector boxes with lidar points (all points in the first clip) | lidar slice, camera views, rays and dots of detector placements; one survivor located step by step, 4 cm from its measured position |
| 4 | VLM scene understanding | 80-104 s (x1.5), 138-150 s, 166-172 s | VLM boxes only | VLM placements, scene cells filling in; feed: cell map, cell query, VLM answers |
| 5 | Navigation hints | 160-226 s (x3), 240-247 s | curtain, stairs, terrain, tape | hints and attention requests; feed: hints, requests, mission states |
| 6 | Tasks M01-M05 | 74-85 s, 138-145 s, 247-253 s | survivors and QR codes | survivor and QR placements, scene cells, task IDs; task bar |
| 7 | Everything together | the whole walk at x6 | everything | everything; the caption names each event as it happens |
| | Results | | | the five final answers against the arena; 4th place |

### Making it

```bash
# 1. Replay with every output recorded; also captures the dashboard (about 5 min, live VLM).
src/perception/lite3_perception/tools/demo_replay.sh ~/perception_logs/<run>
#    REPLIES=<replies.jsonl> replays recorded VLM answers instead (no cloud calls).

# 2. Render from the walk bag, the outputs bag and the segment list.
python3 src/perception/lite3_perception/tools/demo_video.py \
    --bag bags/walk_cells_B_2026-11-23 --outputs ~/perception_logs/<run>/outputs \
    --truth docs/perception/truth/walk_cells_B_2026-11-23 \
    --edl src/perception/lite3_perception/tools/demo_walkB.yaml --out demo.mp4
#    --previews DIR writes one PNG per segment; --only N renders one segment.
```

Frames are drawn at bag time from the recorded data, not screen-recorded, so the result does not depend on the machine's speed and every overlay is aligned with its image by header stamp. VLM boxes are drawn on the frame they were asked about, although the reply arrived 1-3 s later. The chapters, times and captions are in `tools/demo_walkB.yaml`, so the video is re-cut by editing YAML.

## 2. Dashboard capture

![Dashboard at the end of the replay](media/dashboard_tasks.jpg)

`src/perception/lite3_dashboard/tools/capture_replay.py` runs the real dashboard window offscreen (no display), follows the replay's clock, switches tabs and camera views on a schedule (tasks, hints and attention, scenes, QR, survivors, alerts, health), holds the map on the arena, and writes an H.264 video in real time plus stills. `demo_replay.sh` starts it with the replay.

What differs from a run on the robot:

- The command target is the local machine, not the robot, so the ssh-driven status fields (NUC link, NUC CPU, robot commit, stacks) show the dev machine's values or "off". The buttons are shown but not pressed.
- The course VLM server is no longer reachable, so its circuit breaker opens and closes in the Alerts tab.
- The dashboard capture was made on a second replay that served the VLM answers recorded during the live replay (no new cloud calls). About 15% of per-frame VLM requests then find no recorded answer, which also shows as cloud circuit-breaker alerts. That replay failed R5 only on the known stairs-window race (a cell query sent 0.1 s after the injected ON_STAIRS state; `TESTING.md` section 5); scenes and final answers were right.

## 3. Ideas for a longer cut

- Footage from the competition day (phone video) next to the replay chapters.
- The side-camera supervisor recovering an unplugged camera (from a robot recording).
- Compute placement: the NUC's CPU with the detector onboard and on the workstation.
- Walk A, the tuning walk, to show the people-outside checks rejecting spectators (`/perception/debug/rejected`).
