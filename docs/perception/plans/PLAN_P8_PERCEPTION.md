# Plan P8 | Fine-tuned detector | perception

Status: written 2026-11-24 by Claude. Anton asked for the remaining development to be done unattended (2026-11-24) and approved Gemini labelling and the cloud budget; this plan is open for his review, and work started on the data tasks under that instruction (logged in the history).

## Goal and scope (spec 7, 15 P8)

> Fine-tune our own model on the five classes. [...] Auto-label on the workstation with an open-vocabulary detector (YOLO-World or Grounding DINO), check every label by hand, then train YOLO11n (or YOLO11s if the CPU budget allows).

> Training data comes from `walk_cells_A` and other sessions; frames from `walk_cells_B` are labelled for evaluation only, never trained on.

Why now: on walk A (23 Nov) the COCO model scores the printed survivor p1 at 0.10-0.27 on the right camera, under the 0.35 threshold (H2 miss), and it has no `qr_code`, `curtain`, `stairs` or `uneven_terrain` class, so the hints (10.6) have no detector input.

Changes from the spec: labels come from Gemini (Anton, 2026-11-24) instead of YOLO-World or Grounding DINO; YOLO-World is kept as a cross-check where cheap. Training runs on the dev machine's GTX 980 (CUDA 12.6 PyTorch in `~/venvs/lite3-train`), not the workstation.

## Tasks

1. **Frames** (`tools/dataset_frames.py`): sample each camera of the training bags at 1 Hz (walk B at 0.5 Hz, evaluation only), drop near-duplicates from still periods, rotate the 17 Nov left camera (mounted upside down), write JPEGs and an index CSV (bag, camera, bag time, split). Training bags: `walk_cells_A_2026-11-23`, `walk_cells_HAZARDS_2026-11-23`, `walk_cells_A_2026-11-20`, `walk_cells_provisional_20261117`, `lite3_20261111_113754`, `p2_overlay_2026-11-20`, `depth_rgb_snapshots`. Evaluation: `walk_cells_B_2026-11-23`. Data outside git (`bags/p8_dataset/`, ignored with `/bags/`).
2. **Gemini labels** (`tools/gemini_label.py`): one request per image with the five class definitions; structured output of `box_2d` (0-1000, y-x order as Gemini documents it, UNVERIFIED for this model until the pilot) and class; written as YOLO label files. Same ledger and budget stop as `vlm_eval.py`. Pilot of 50 images first: cost per image and box quality, reported before the full run.
3. **Review** (`tools/label_review.py`): contact sheets with the boxes drawn; every image reviewed (spec: "check every label by hand"); fixes as a small CSV of drops and re-queries. Doubtful images are cross-checked with YOLO-World.
4. **Train** (venv): YOLO11n at imgsz 416 from COCO weights, then YOLO11s for comparison; augmentation includes the side cameras' motion blur and roll. Validation split from the training bags by time block, not random frames.
5. **Export and parity**: `tools/export_detector.py` (FP32, INT8 calibrated on our frames), `tools/check_parity.py`, `models.yaml` entries with checksums, a class map in `classes.yaml`.
6. **Evaluate** (`tools/eval_detector.py`): mAP and recall per class on the walk B labels at the deployed threshold, against the COCO model's `person` -> `survivor` baseline; INT8 against FP32.
7. **Bag tests with the new model**: P1 rates, P2 G3/H2/H3, P8 hints, on A (development) and on B (gate).

## Files

New: `tools/dataset_frames.py`, `tools/gemini_label.py`, `tools/label_review.py`, `tools/eval_detector.py`, `core/labels.py` (box conversions, ROS-free) with `test/test_labels.py`. Changed: `config/classes.yaml`, `config/perception.yaml` (`model_path`), `tools/models.yaml`, `models/<new>_openvino/`.

## Gate tests (spec 15, P8)

| Type | Test | Pass when |
|---|---|---|
| AUTO | Evaluation script on the held-out set (labelled frames of `walk_cells_B`) | mAP per class reported; `survivor` >= pretrained baseline |
| AUTO | P1 AUTO gate with the new model | All pass |
| AUTO | Hints: `test_bag_hints.py` on `walk_cells_B` feature segments | One hint per feature with the right kind and cell, stable `hint_id` |
| AUTO | INT8 on the held-out set | `survivor` and `qr_code` recall within 5 points of FP32 (target) |
| AUTO | Inference time per frame on the dev machine | Within 10% of the P1 model |
| REVIEW | Debug images from `walk_cells_B` | Owner judges detections usable; misses recorded |
| AUTO (added) | `pytest` for `core/labels.py` | All pass |

## Facts to verify

- Gemini `box_2d` order and scale for gemini-3.1-flash-lite (pilot).
- PyTorch CUDA on the GTX 980 trains without kernel errors (first epoch).
- The walk B labels are reviewed with the same care as training labels, since they decide the gate.

## Risks and open questions

- Gemini boxes may be loose or miss small QR codes; the review is the safeguard, and QR crops may need re-queries at higher resolution.
- Few curtain and stairs frames: the classes may stay weak; recorded per class.
- The 23 Nov side cameras moved during the walks, which does not matter for 2D labels.
- `test_bag_hints.py` does not exist yet; it is added with the hints work.

## Progress and decisions (2026-11-24, unattended session)

- Tasks 1-3 done. Dataset `bags/p8_dataset`: 1547 train / 274 val (last 15% of each training bag by time) / 310 test (walk B). Labels: gemini-3.1-flash-lite for training (pilot showed hazard triangles boxed as QR and a stage as terrain; the prompt now excludes them), gemini-3.5-flash for walk B; total labelling cost about US$1.7.
- Review: every walk B image with a survivor or QR box, and every unboxed B image in the print and QR stops; training survivor boxes spot-checked (17 Nov bag). Terrain, stairs and curtain labels spot-checked only: their metrics are indicative.
- Box convention: the labels box the whole printed sheet; the COCO model boxes the person in it (IoU about 0.37 on the same print). The baseline comparison is therefore made at IoU 0.25 as well as 0.5 (`eval_detector.py --iou`).
- YOLO11s not trained: about 3 h more on the GTX 980, and the NUC CPU budget favours YOLO11n.
- `class_map: auto` (detector picks the classes.yaml map that fits the model) so `detector_model:=` can swap COCO, INT8 and P8 models; `LITE3_DETECTOR_MODEL` does the same for bag replays.
- COCO baseline on the walk B test set (score 0.35): survivor AP50 0.001, recall 0.000; at IoU 0.25 AP 0.024, recall 0.069, precision 0.049.
