"""
Ball detector: one-class YOLO11n on OpenVINO, centre refined by Hough.

Plan P1-Y. The model is launch_seq's own (models/ball_*_openvino/), separate
from perception's. It is compiled by load() and released by unload(), so it
takes memory and CPU only while the node is in STATE_LAUNCH_ALIGN.

YOLO finds the ball; its box edges move by a few pixels from frame to frame,
so the sphere detector (core/sphere.py) is run only inside the box, with
radii matched to the box, for the precise centre. The box centre is used if
it finds nothing there.

No ROS types. Needs the openvino Python package (requirements.txt).
"""

from dataclasses import dataclass, replace
import math
import os
from typing import Optional, Tuple

import cv2
import numpy as np
import yaml

from . import sphere
from .balloon import Detection


@dataclass(frozen=True)
class BallYoloParams:
    """Values from config/launch_seq.yaml (yolo.*)."""

    model_dir: str                # folder with the .xml, .bin, metadata.yaml
    class_name: str               # the class to report, 'ball'
    min_score: float              # YOLO score below this is ignored
    nms_iou: float
    threads: int                  # OpenVINO inference threads
    refine: bool                  # run the sphere detector inside the box
    refine_margin: float          # box enlarged by this fraction to crop
    track_gate_px: float
    track_bonus: float

    def validate(self) -> None:
        """Raise ValueError for values that cannot work."""
        if not 0.0 < self.min_score < 1.0:
            raise ValueError('min_score must be in (0, 1)')
        if not 0.0 < self.nms_iou <= 1.0:
            raise ValueError('nms_iou must be in (0, 1]')
        if self.threads < 1:
            raise ValueError('threads must be at least 1')
        if self.refine_margin < 0.0:
            raise ValueError('refine_margin must not be negative')


def letterbox(bgr: np.ndarray, size: int
              ) -> Tuple[np.ndarray, float, int, int]:
    """
    Scale to fit size x size, pad with grey, as Ultralytics does.

    Return the NCHW float32 RGB tensor in 0-1, the scale and the x, y pad.
    """
    h, w = bgr.shape[:2]
    s = min(size / w, size / h)
    nw, nh = round(w * s), round(h * s)
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas = np.full((size, size, 3), 114, np.uint8)
    canvas[py:py + nh, px:px + nw] = cv2.resize(
        bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    x = canvas[..., ::-1].transpose(2, 0, 1)[None].astype(np.float32)
    return x / 255.0, s, px, py


def decode(raw: np.ndarray, class_index: int, min_score: float,
           nms_iou: float, scale: float, px: int, py: int
           ) -> np.ndarray:
    """
    Boxes of one class from a YOLO11 output, in image pixels, after NMS.

    raw is (1, 4 + classes, anchors) with boxes as centre x, y, width,
    height in model pixels. Return rows (cx, cy, w, h, score), best first.
    """
    out = raw[0]
    scores = out[4 + class_index]
    keep = scores >= min_score
    if not keep.any():
        return np.zeros((0, 5), np.float32)
    b = out[:4, keep].T.astype(np.float64)
    sc = scores[keep].astype(np.float64)
    cx = (b[:, 0] - px) / scale
    cy = (b[:, 1] - py) / scale
    w = b[:, 2] / scale
    h = b[:, 3] / scale
    rects = np.stack([cx - w / 2, cy - h / 2, w, h], 1).tolist()
    idx = cv2.dnn.NMSBoxes(rects, sc.tolist(), min_score, nms_iou)
    idx = np.array(idx, dtype=int).reshape(-1)
    rows = np.stack([cx, cy, w, h, sc], 1)[idx]
    return rows[np.argsort(-rows[:, 4])].astype(np.float32)


class BallYolo:
    """The ball model; load() before detect(), unload() to free it."""

    def __init__(self, p: BallYoloParams,
                 sphere_params: sphere.SphereParams) -> None:
        """Check the model folder and read its metadata; nothing compiled."""
        p.validate()
        self.p = p
        self.sp = sphere_params
        xmls = [f for f in os.listdir(p.model_dir) if f.endswith('.xml')]
        if len(xmls) != 1:
            raise ValueError(f'need one .xml in {p.model_dir}, found {xmls}')
        self.xml = os.path.join(p.model_dir, xmls[0])
        with open(os.path.join(p.model_dir, 'metadata.yaml'),
                  encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        names = {int(k): v for k, v in meta['names'].items()}
        found = [k for k, v in names.items() if v == p.class_name]
        if not found:
            raise ValueError(f'class {p.class_name!r} not in {names}')
        self.class_index = found[0]
        self.imgsz = int(meta['imgsz'][0])
        self._compiled = None

    @property
    def loaded(self) -> bool:
        """Report whether the model is compiled (between load and unload)."""
        return self._compiled is not None

    def load(self) -> None:
        """Compile the model on the CPU (about 0.4 s for YOLO11n at 416)."""
        if self._compiled is not None:
            return
        import openvino as ov
        self._compiled = ov.Core().compile_model(
            self.xml, 'CPU', {'INFERENCE_NUM_THREADS': self.p.threads})

    def unload(self) -> None:
        """Release the compiled model and its memory."""
        self._compiled = None

    def boxes(self, bgr: np.ndarray) -> np.ndarray:
        """Return every ball box as rows of cx, cy, w, h, score, best first."""
        if self._compiled is None:
            raise RuntimeError('BallYolo.load() not called')
        x, s, px, py = letterbox(bgr, self.imgsz)
        raw = self._compiled(x)[self._compiled.output(0)]
        return decode(raw, self.class_index, self.p.min_score,
                      self.p.nms_iou, s, px, py)

    def _refine(self, bgr: np.ndarray, box: np.ndarray
                ) -> Optional[Tuple[float, float, float]]:
        """Sphere centre and radius inside a box, or None."""
        cx, cy, w, h = (float(v) for v in box[:4])
        size = max(w, h)
        half = 0.5 * size * (1.0 + self.p.refine_margin)
        H, W = bgr.shape[:2]
        x0, y0 = max(0, int(cx - half)), max(0, int(cy - half))
        x1, y1 = min(W, int(cx + half) + 1), min(H, int(cy + half) + 1)
        if x1 - x0 < 12 or y1 - y0 < 12:
            return None
        sp = replace(self.sp, detect_width_px=0,
                     min_radius_px=max(4.0, 0.35 * size),
                     max_radius_px=max(5.0, 0.65 * size),
                     track_bonus=1.0)
        found = sphere.candidates(bgr[y0:y1, x0:x1], sp)
        for c in found:
            fx, fy = c.det.cx + x0, c.det.cy + y0
            if math.hypot(fx - cx, fy - cy) <= 0.25 * size:
                return fx, fy, c.det.radius
        return None

    def detect(self, bgr: np.ndarray,
               previous: Optional[Tuple[float, float]] = None
               ) -> Optional[Detection]:
        """Best ball in a BGR image, or None."""
        rows = self.boxes(bgr)
        if not len(rows):
            return None
        rank = rows[:, 4].astype(np.float64).copy()
        if previous is not None:
            near = np.hypot(rows[:, 0] - previous[0],
                            rows[:, 1] - previous[1]) <= self.p.track_gate_px
            rank[near] *= self.p.track_bonus
        box = rows[int(np.argmax(rank))]
        cx, cy = float(box[0]), float(box[1])
        r = 0.25 * float(box[2] + box[3])
        refined = self._refine(bgr, box) if self.p.refine else None
        if refined is not None:
            cx, cy, r = refined
        score = float(box[4])
        ramp = (score - self.p.min_score) / (1.0 - self.p.min_score)
        conf = 0.5 + 0.5 * min(1.0, max(0.0, ramp))
        # circularity: 1 if Hough confirmed the centre, else 0.
        return Detection(cx=cx, cy=cy, radius=r, area=math.pi * r * r,
                         circularity=1.0 if refined else 0.0,
                         solidity=score, confidence=conf)
