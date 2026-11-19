# P1 H3: debug images with printed survivors

- **Test:** P1 H3, debug images in `rqt_image_view` with printed survivors (procedure: `../../plans/PLAN_P1_PERCEPTION.md`, "H3").
- **Pass when:** Anton judges the detections usable on each camera; misses and false detections recorded.
- **Date and run by:** 2026-11-19, about 02:55-03:06 NUC time (UTC). Anton ran it on the NUC, with the laptop on the NUC's hotspot.
- **Commit (NUC):** `23d8e53`, inferred: it was the branch head that morning and was not recorded. Later commits change only docs.
- **Setup:** `side_cameras.launch.py` and `perception.launch.py publish_debug_image:=true`, shipped defaults (FP32, 2 threads). No navigation stack. The bag `p1_h3_debug_2026-11-19` (148.5 s) was recorded on the laptop. It holds the three debug image topics and `/perception/detections/*` only, with no raw camera images.
- **Result:** **pass.** Anton judged all three cameras usable.

## Results

Detector during the run (`nuc/perception_launch.log`): front 9.7-10.0 Hz, sides 2.8-3.0 Hz, inference 28-34 ms per frame. The bag received 9.9 Hz front and 3.0 Hz per side. The left camera image is upright (remounted after 17 Nov).

Most of the bag is a walk outside the course, recording obstacles for later. Anton marked the parts that count for H3 in `dev/collage_annotations.csv` (`use` = `h3`). The survivor prints, all within about 1 m:

| Camera | Time (s) | Print | Distance | Result | From the bag |
|---|---|---|---|---|---|
| front | 0.1-6.1 | standing man | 0.5 m | hit | boxed in 62 of 63 frames, 0.61-0.90 |
| left | 0.1-7.0 | crouching man with QR code | 0.5-1 m | partial | boxed in 17 of 22 frames, up to 0.84 |
| left | 24.4 | woman | 0.5 m | hit | 0.92 |
| left | 28.7-31.0 | standing man | 0.5 m | hit | boxed in 8 of 8 frames, 0.81-0.88 |
| right | 0-4.3 | woman | 0.5 m | hit | boxed in 14 of 14 frames, 0.87-0.89 |
| right | 8.0-8.7 | standing man | 0.5 m | hit | 0.79-0.88 |
| right | 13-24 | crouching man with QR code | 0.5 m | partial | boxed in 26 of 34 frames, 0.36-0.82 |
| right | 28.3-30.7 | woman, seen at an angle | 0.5-1 m | **miss** | never boxed in 8 frames |
| right | 28.3-30.7 | crouching man with QR code, at the image edge | 0.5-1 m | partial | boxed in 2 of 8 frames, 0.37-0.44 |

Findings:

- **Prints facing the camera are found reliably** at 0.5 m, with scores mostly 0.8-0.9.
- **The crouching pose scores lower and flickers between frames** (0.36-0.84). The 17 Nov bag showed the same.
- **The miss is a print seen at a steep angle,** and the weakest partial is one cut off at the image edge.
- **Distances only reached about 1 m.** The procedure asked for 0.5, 1, 2 and 3 m, so detection at 2-3 m was not judged here. The 17 Nov offline run found a far-wall print only at low scores (0.38-0.71).
- **False survivors on real people.** Inside the course, Anton marked them at right 13-15 s and 28.3-30.7 s, and at left 0.1-2.4 s, 7.0 s and 119.7 s (`false_positive` rows). Outside the course, real people were boxed far more often, mostly at 0.4-0.9: people at desks, and legs next to the robot. Those were not logged as data (Anton): this bag has no lidar or TF for P2 and no clean images for P8. Real people being boxed is expected at P1; P2's position and height checks are meant to remove them.
- **No boxes on props** (curtains, stairs, terrain, workbench) were seen in the collages.

## Data for later

The `later` rows of `dev/collage_annotations.csv` mark curtains, stairs, uneven terrain, QR codes and the workshop scene, by camera and time from the bag start. A one-tile range (start = end) covers about ±1 s around it. These frames are **debug images only**: JPEG quality 80, side cameras downscaled to 640 px, with boxes drawn where the detector fired. They are good for seeing what the obstacles look like and for planning P8 photos, but not for training or for P2 tests. From now on, bags also record the camera images (spec section 15, Bags).

## Files

| Path | Content |
|---|---|
| `nuc/perception_launch.log` | Perception launch log, with the detector's stats lines |
| `nuc/side_cameras.log` | Side-camera drivers |
| `laptop/front.png`, `left.png`, `right.png` | `rqt_image_view` screenshots |
| `dev/collage_front.jpg`, `collage_left.jpg`, `collage_right.jpg` | One debug frame every 2 s per camera, each labelled with time from bag start, box count and top score. Made on the dev machine from the bag with a one-off script (`rosbag2_py` and OpenCV), not kept |
| `dev/collage_annotations.csv` | Anton's annotations: camera, time range, up to three labels, `use` (`h3`, `later`), `distance_m`, `result`, `note`. The `from bag:` notes are box counts read from the bag |

The bag `p1_h3_debug_2026-11-19` is not committed. It was recorded on Anton's laptop and copied into the dev machine's workspace `bags/` folder (gitignored).

This README and the CSV take the place of the procedure's `notes.md`.
