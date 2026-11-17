# P1 bag detection: detector on recorded camera images (analysis, not a gate test)

- **What:** `tools/detect_bag.py` runs the detector's own pipeline offline on `walk_cells_provisional_20261117`: `core/` decoding, letterbox, OpenVINO, post-processing and class map, with the stock `yolo11n_coco_416_openvino` model.
  - Sampled 1 frame/s per camera: 158 frames each.
  - The left images were rotated 180 deg by hand (provisional mount, upside down).
  - Frames are labelled with the segments in `../2026-11-17_P1_G3/bag_segments.yaml`.
- **Why:** a preview of H3 on real side-camera images, a check of which printed survivors the stock model misses, and input for P8.
- **Date and run by:** 2026-11-17, Claude Code on the dev machine, branch `perception/p1-detector`.
- **Runs:** score threshold 0.35, the detector's setting (`*_score035*`), and 0.10, to see near-misses (`*_score010*`).
- **Speed:** 474 frames in 29 s on the dev machine, including bag reading and JPEG decoding.

## Findings

Ground truth is by eye, from the contact sheets; nothing was labelled.

| Camera | Printed survivors | Other detections |
|---|---|---|
| front | Far-wall print (0-37 s) found in most frames, at low scores (0.38-0.71). Small prints at the image edge after 105 s mostly missed. Close print (40 s) found | Carry segment: people outside the arena and the legs of the person carrying the robot |
| left (rotated) | Close, clear print at 121-158 s: correct box in every frame checked, but the score swings between frames, 0.2-0.3 or 0.65-0.74. At 0.35 found in 16 of 54 frames of the last segment; at 0.10 in 40 of 54 | Legs and feet of people next to the robot (carry, set-down) |
| right | Print at 0-35 s found in every frame (0.4-0.6). **The two large prints on the low wall beside the QR codes (121-158 s) are missed, even at 0.10** (one box at 0.18) | Real people standing behind the arena, with scores up to 0.9 |

Conclusions:

1. **The pipeline works** on real images from all three cameras.
2. **Threshold tuning alone is not enough.**
   - The left camera's misses are near-misses: a lower threshold, together with persistence (3 detections within 2 s), would recover them.
   - The right camera's prints beside the QR codes are not seen at all by the stock model.
   - Survivor prints next to QR codes, on side walls, are exactly what M04 and M05 depend on. This supports the fine-tuned model of P8.
3. **False survivors** come from:
   - real people outside the arena, which the P2 height check is meant to reject;
   - legs and feet of people close to the robot. Their boxes are cut off at the top of the image, so the height check may not reject them. To test in P2.
4. Frames from this bag are good P8 training candidates: prints at several distances, both side cameras, people in the background as hard negatives. The left images must be rotated first.

## Files

`dev/` (written on the dev machine):

| File | Content |
|---|---|
| `summary_score035.txt`, `summary_score010.txt` | Frames, and frames with each class, per camera and bag segment |
| `detections_score035.csv`, `detections_score010.csv` | One row per detection: bag time, camera, segment, class, score, box (source pixels); frames without detections have empty class |
| `sheet_score035_front.jpg`, `_left.jpg`, `_right.jpg` | Annotated frames every 4 s, without the fall (41-57.7 s) |
| `sheet_score010_last_segment.jpg` | Left and right frames from the last segment at threshold 0.10 |

Reproduce (about 30 s):

```bash
python3 src/perception/lite3_perception/tools/detect_bag.py bags/walk_cells_provisional_20261117 --out /tmp/detect_bag \
  --rotate-180 /cam_left/image_raw/compressed \
  --segments docs/perception/logs/2026-11-17_P1_G3/bag_segments.yaml [--score 0.10 --only-hits]
```
