# Detection and localisation

How a box in a camera image becomes "a survivor on the north wall of cell (0, 1)".

## 1. Cameras

| Camera | Driver | Resolution | Detector rate | QR scan rate |
|---|---|---|---|---|
| front (Orbbec colour) | `orbbec_camera`, as installed | 1280 x 720 | 10 Hz | 1 Hz |
| left, right (USB, global shutter) | `v4l2_camera`, run by our supervisor | 1280 x 720 | 3 Hz | 3 Hz |

The side cameras were the team's addition, so perception owned everything about them:

- **Device access.** ROS runs in a container without `/dev/videoN`; course staff pass the cameras in as `/dev/camera1` (left, USB port 1) and `/dev/camera2` (right, port 3). Both cameras report the same serial number, so sides are told apart by physical port only. `usb_cam` was rejected because it only accepts `/dev/videoN` paths; `v4l2_camera` opens the given path.
- **Encoding.** `yuv422_yuy2` output instead of the driver's default `rgb8`: the conversion cost 115% of one core for both drivers against 22%. Our nodes convert only the frames they process.
- **Exposure** is set as node parameters (manual, 10 ms, fixed gain), because the driver resets the camera controls at start-up.
- **Supervision.** Gait vibration made the side-camera connection unreliable in practice. The driver does not exit when its device disappears; it just stops publishing. A supervisor node therefore runs both drivers as child processes, watches each side's `camera_info` (published with every image), and restarts a silent driver with backoff (2, 5, 10, 30 s), without touching the other side. Every change is logged and raised as an alert.
- **Degradation.** When a side camera is lost, the front camera's detector and QR rates go up so the total frame budget stays the same, and the reporter asks navigation for the side views that camera would have given.

## 2. Calibration

### Intrinsics

Checkerboard bags were recorded per side camera (board moved over the whole image, corners included). Our tool (`tools/calibrate_intrinsics.py`, logic in `core/intrinsics.py`) picks still, sharp, well-spread views, fits three models (`plumb_bob`, `rational_polynomial` and the fisheye `equidistant`), holds out every fifth view, and keeps the simplest model unless a richer one is at least 10% better on the held-out views. `plumb_bob` won; the left camera's calibration serves both side cameras (same hardware). The front camera uses the Orbbec's factory intrinsics. Our own camera models in `core/projection.py` replace `image_geometry`, which would tie `core/` to ROS and has no fisheye model.

### Camera-lidar mounts

The side cameras' positions were measured with a tape relative to the lidar. Their rotations were fitted from data, because a few degrees of error moves a box's lidar points off the object:

1. **Overlay bag:** the robot stands still at four poses, each side camera facing objects with sharp edges at different depths, 1-3 m away (`../plans/RECORD_OVERLAY_BAG.md`).
2. **Fit:** `tools/overlay.py --fit` projects the lidar into the image and searches the mount rotation that best aligns lidar depth edges with image edges, over several frames at once. Translation is kept from the tape (barely constrained at 1-3 m).
3. **Check by eye:** lidar points drawn on the images, coloured by depth, must sit on the edges of props and walls.
4. **Final choice by sweep:** after the mounts were rebuilt on 26 Nov, the fit was refined by generating collages of pitch and yaw values around the fit for each pose; the owner picked the values where points and edges agreed best.

The mounts moved during the 23 Nov walks (new brackets were made afterwards), so each recorded walk has its own fitted `extrinsics.yaml` next to its `truth.yaml`, and the replays use it.

## 3. The detector

### Classes

| Class | Used for |
|---|---|
| `survivor` | Printed pictures of people; survivor votes |
| `qr_code` | Crops for codes too small to decode in the whole frame; APPROACH requests |
| `curtain` | Curtain hints |
| `stairs` | Stairs hints (front camera only) |
| `uneven_terrain` | Terrain hints |

Scenes, objects and hazard signs are not detector classes. They come from the VLM, which needs no training data for miniature props.

### From COCO to our own model

1. **Baseline (P1).** COCO-pretrained YOLO11n at 416 px, `person` mapped to `survivor`. It ran at 10 Hz front and 3 Hz per side on the NUC with SLAM and Nav2 running, using 530 MB. But it boxes the person inside a printed sheet rather than the sheet, gives no other class, and fires on real people.
2. **Dataset (P8).** 1,821 training frames from every bag except walk B (two arena walks, a hazard-sign walk, earlier lab sessions, overlay poses and snapshots), and 310 frames of walk B held out for evaluation only. Frames were sampled by image stamp from the bags with `tools/dataset_frames.py`.
3. **Labelling with a VLM, checked by hand.** Gemini drew the boxes (3.1 Flash-Lite for training, about US$0.0004 per image; the stronger 3.5 Flash for the evaluation set). A 50-image pilot found its errors first (hazard triangles boxed as QR codes, a stage outside the arena as terrain), fixed by a tighter prompt. Every walk B image with a survivor or QR box was reviewed (`tools/label_review.py`), and training labels were spot-checked. Stairs labels were later redone to one convention (the steps only, no rails, nothing under 2% of the image), which raised stairs AP50 on walk B from 0.35 to 0.77 with the same model.
4. **Training.** YOLO11n from COCO weights, 416 px, batch 32, rotation augmentation 10 deg, on the dev machine's GTX 980 (1.7 h, early stop at epoch 76).
5. **Export and parity.** Exported to OpenVINO FP32 and INT8. `tools/check_parity.py` checks our runtime pipeline against Ultralytics on the same frames.

Held-out walk B results, our OpenVINO pipeline, score threshold 0.35:

| Model | Survivor AP50 | Survivor recall / precision | QR AP50 | Curtain AP50 | Terrain AP50 |
|---|---|---|---|---|---|
| COCO baseline | 0.001 | 0.00 / 0.00 | n/a | n/a | n/a |
| Fine-tuned FP32 (deployed) | 0.744 | 0.64 / 0.79 | 0.995 | 0.738 | 0.715 |
| Fine-tuned INT8 (fallback) | 0.738 | 0.69 / 0.80 | 0.995 | 0.745 | 0.713 |

### Runtime

- **OpenVINO Python runtime directly**, with our own letterbox, post-processing and per-class NMS in `core/detection.py`. Ultralytics is not installed on the robot: it pulls in PyTorch, NumPy 2 and `opencv-python`, which would replace the system NumPy and OpenCV for every ROS Python process.
- Models are committed only as exported OpenVINO directories, with sha256 checksums in `tools/models.yaml` checked after a pull, so the robot gets a model with `git pull` (it has no internet).
- `class_map: auto` picks the class mapping that fits the loaded model, so swapping models is one launch argument.
- Inference: 23 ms per 416 px frame on the dev machine for both models; on the NUC, FP32 35 ms and INT8 17 ms per frame.

## 4. Lidar fusion

For every box (detector, VLM or QR decode):

```mermaid
flowchart LR
  A[box + image stamp] --> B[scans around the stamp<br/>0.3 s, in the odom frame]
  B --> C[into the camera frame<br/>TF at the image stamp]
  C --> D[project with the<br/>camera model]
  D --> E[points inside the box<br/>shrunk 10%]
  E --> F[Euclidean clusters<br/>nearest with >= 5 points]
  F --> G[centroid into arena<br/>position, range, camera position]
  G --> H[per-class checks]
  H --> I[cell]
```

- **Waiting, not blocking.** A box waits up to 0.3 s for the TF at its image stamp and for a scan stamped after it, then is published with or without a position. With a remote detector, scans are kept 2 s instead of 1 s so late boxes still find theirs.
- **Accumulated scans.** The lidar's pattern is sparse in one 0.1 s scan, so 0.3 s of scans are accumulated in the odometry frame, which keeps them consistent while the robot moves.

### Survivor checks

The arena walls are 0.55 m tall, just above the side cameras (about 0.43 m). People outside the arena (spectators, marshals, teammates) are visible above and between the walls, and a person detector fires on them. Lidar position alone does not filter them out, because a person behind a wall is placed *on* the wall, the nearest cluster in the box. Each survivor box is therefore checked:

| Check | Rejects |
|---|---|
| Box top, projected to the target's range, more than 0.6 m above the floor | A standing person |
| Box top within 8 px of the image top | Legs of someone standing close (the box is cut off) |
| Fewer than 35% of the box's lidar points near the target's range | A person seen through a gap between panels |
| Box bottom, at the target's range, above 0.45 m | A head seen above a wall |

On walk B's people-outside poses, no real person produced a valid survivor track. Rejected boxes are published on a debug topic with the reason, so tuning was done by looking at what was rejected.

### Blind zone

The lidar is pitched 15 deg down at about 0.47 m height; it sees the floor only from about 1.2 m ahead and barely below horizontal to the sides. A print low on a wall close to a side camera gets no points. For survivors and QR decodes with no cluster, the box's floor ray bounds the distance, and a ray along the box's bearing across the occupancy grid finds the wall it hangs on.

## 5. From positions to cells

Cells are 1.02 m apart; prints hang on walls, which are cell boundaries, so a wall point sits about 0.51 m from two cell centres and plain rounding is a coin toss. **Margin bias:** on each axis, a point within 0.15 m of a boundary is moved 0.3 m towards the camera before snapping. A print always faces into the cell the camera is in, so this picks the right side of the wall.

| Feature | Placement rule |
|---|---|
| Survivor, QR code | Lidar position, margin bias, snap |
| Uneven terrain | Rubble is low and often in the blind zone, so lidar is unreliable: the box's bottom-centre pixel is cast as a ray to the floor plane and snapped |
| Stairs | Lidar position moved 0.25 m away from the camera, then snapped (the nearest cluster is the first step's edge, on the boundary with the robot's cell); front camera only, since the hint is for changing gait one cell before |
| Curtain | Lidar position snapped to the nearest cell boundary; the cell on the camera's side is `near`, the other `far` |
| Final-cell tape | A colour-and-shape finder (red mask, elongation checks, about 4-5 ms per frame), placed from the floor ray; the hint carries the measured midpoint |

## 6. Hints to navigation

A feature is hinted once it has 4 sightings within 2 s from persistent tracks (3 detections within 2 s). These two numbers were tuned with an offline hint simulator on walks A and B: 3 sightings gave 15 and 7 hint IDs that matched no feature; 4 gave 7 and 4, with every true feature still hinted and the first hint at most 1 s later. Curtain and terrain hints also need a minimum detector score (0.6 and 0.55). Each physical feature keeps a stable `hint_id`, and the hint's stamp is the camera frame's time, so navigation can judge how old an observation is.

## 7. QR codes

The decoder is **zxing-cpp** (pinned at 3.1.1). The Ubuntu 22.04 OpenCV is built without the QUIRC decoder, so its QR detector finds codes but never decodes them; pip OpenCV wheels would shadow the system `cv2` for every ROS process.

1. **Full-frame scan (main path).** Every camera, gated on image stamps (sides 3 Hz, front 1 Hz), decoded whole in greyscale. This does not depend on the detector, so codes are read even if the detector link drops. It costs about 3 ms per side frame.
2. **Crop path (small codes).** For each `qr_code` box, the box is cropped from the matching full-resolution frame and decoded, then upscaled 2x and decoded again if needed.

Lessons from the bags:

- A 10 cm code with a 27-character message never decoded from the bags' JPEG side frames at 0.5-1 m (modules blurred to about 3 px), while one-letter codes did. Live side frames are raw, not JPEG, so live reading is easier than replay; bag tests are the harder case.
- The practice arenas had stray codes ("J", "I", "27199"). They are decoded and counted but never submitted (`qr_ignore_texts`).
- Each decode is also published as a box (`qr:<text>`) and placed by lidar fusion. That places the code in a cell, which decides which survivor is M03 (the one beside the code) and which is M05.
