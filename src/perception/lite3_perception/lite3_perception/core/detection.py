"""
Detector pre- and post-processing, class mapping and frame scheduling.

Spec sections 6.1 and 7. Works on numpy arrays only; the model runtime is in
core/openvino_model.py and the ROS wrapper in nodes/detector_node.py.
Letterbox and box scaling follow Ultralytics (static input, centred padding),
so results match its predictions on the same exported model.
"""

from dataclasses import dataclass
import threading
from typing import Any, Dict, List, Mapping, Optional, Tuple

import cv2
import numpy as np
import yaml

PAD_VALUE = 114
_STAMP_EPS = 1e-6


class DetectionConfigError(ValueError):
    """Raised for an invalid class map or model description."""


# ---------------------------------------------------------------- classes


class ClassMap:
    """Model class index -> our class name (spec 7, config/classes.yaml)."""

    def __init__(self, mapping: Mapping[int, str], num_model_classes: int):
        """Build from a model-index mapping; unmapped classes are dropped."""
        self._mapping = dict(mapping)
        self.num_model_classes = num_model_classes
        self.mapped = np.zeros(num_model_classes, dtype=bool)
        for idx in self._mapping:
            self.mapped[idx] = True

    @classmethod
    def build(cls, classes_config: Mapping[str, Any], map_key: str,
              model_names: Mapping[int, str]) -> 'ClassMap':
        """
        Combine a classes.yaml map with the model's class names.

        Errors: unknown map key, a target outside our_classes, or a model
        class name the model does not have (catches typos in the map).
        map_key 'auto' takes the first map in classes.yaml whose model class
        names the model has, so a launch can swap models (6.8) without a
        matching class_map.
        """
        our = classes_config.get('our_classes')
        maps = classes_config.get('class_maps')
        if not isinstance(our, list) or not isinstance(maps, Mapping):
            raise DetectionConfigError(
                'classes.yaml needs our_classes (list) and class_maps')
        if map_key == 'auto':
            names = set(model_names.values())
            fits = [k for k, m in maps.items() if m and set(m) <= names]
            if not fits:
                raise DetectionConfigError(
                    'class_map auto: no map in classes.yaml fits the model')
            map_key = fits[0]
        if map_key not in maps:
            raise DetectionConfigError(
                f"class map '{map_key}' not in classes.yaml "
                f'(have: {", ".join(sorted(maps))})')
        by_name = {name: int(idx) for idx, name in model_names.items()}
        mapping = {}
        for model_name, ours in (maps[map_key] or {}).items():
            if ours not in our:
                raise DetectionConfigError(
                    f"'{model_name}' maps to '{ours}', not in our_classes")
            if model_name not in by_name:
                raise DetectionConfigError(
                    f"model has no class '{model_name}'")
            mapping[by_name[model_name]] = ours
        if not mapping:
            raise DetectionConfigError(f"class map '{map_key}' is empty")
        num = max(int(i) for i in model_names) + 1
        return cls(mapping, num)

    def lookup(self, model_index: int) -> Optional[str]:
        """Our class for a model class index, or None if unmapped."""
        return self._mapping.get(int(model_index))


def load_yaml(path: str) -> Dict[str, Any]:
    """Read a YAML file."""
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


# ---------------------------------------------------------------- geometry


@dataclass(frozen=True)
class Letterbox:
    """How a source image was fitted into the square model input."""

    scale: float
    pad_x: int
    pad_y: int
    src_width: int
    src_height: int


@dataclass(frozen=True)
class Detection:
    """One detection in source-image pixels."""

    class_name: str
    score: float
    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def center(self) -> Tuple[float, float]:
        """Box centre (x, y)."""
        return ((self.x1 + self.x2) / 2.0, (self.y1 + self.y2) / 2.0)

    @property
    def size(self) -> Tuple[float, float]:
        """Box width and height."""
        return (self.x2 - self.x1, self.y2 - self.y1)


def scale_to_camera(detections: List[Detection], image_w: int, image_h: int,
                    info_w: int, info_h: int) -> List[Detection]:
    """
    Scale boxes from a received image to the camera_info resolution (6.1).

    A relay frame (6.7) may be downscaled; boxes are always published in
    camera_info pixels so lidar_fusion and qr_reader see no difference.
    Unknown (0) or equal sizes leave the boxes unchanged.
    """
    if not (image_w and image_h and info_w and info_h) or \
            (image_w == info_w and image_h == info_h):
        return list(detections)
    sx, sy = info_w / image_w, info_h / image_h
    return [Detection(d.class_name, d.score, d.x1 * sx, d.y1 * sy,
                      d.x2 * sx, d.y2 * sy) for d in detections]


def letterbox(img: np.ndarray, size: int) -> Tuple[np.ndarray, Letterbox]:
    """Resize keeping aspect ratio and pad to size x size (centred)."""
    h, w = img.shape[:2]
    scale = min(size / h, size / w)
    new_w, new_h = int(round(w * scale)), int(round(h * scale))
    dw, dh = (size - new_w) / 2.0, (size - new_h) / 2.0
    if (w, h) != (new_w, new_h):
        img = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    out = cv2.copyMakeBorder(img, top, bottom, left, right,
                             cv2.BORDER_CONSTANT,
                             value=(PAD_VALUE, PAD_VALUE, PAD_VALUE))
    return out, Letterbox(scale, left, top, w, h)


def preprocess(img_bgr: np.ndarray, size: int
               ) -> Tuple[np.ndarray, Letterbox]:
    """BGR image -> (1, 3, size, size) float32 RGB tensor in 0..1."""
    boxed, lb = letterbox(img_bgr, size)
    rgb = cv2.cvtColor(boxed, cv2.COLOR_BGR2RGB)
    tensor = rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return np.ascontiguousarray(tensor), lb


def nms(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float
        ) -> List[int]:
    """Greedy non-maximum suppression on x1 y1 x2 y2 boxes; kept indices."""
    order = np.argsort(-scores, kind='stable')
    areas = (np.clip(boxes[:, 2] - boxes[:, 0], 0, None)
             * np.clip(boxes[:, 3] - boxes[:, 1], 0, None))
    keep = []
    while order.size:
        i = int(order[0])
        keep.append(i)
        rest = order[1:]
        xx1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        yy1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        xx2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        yy2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
        union = areas[i] + areas[rest] - inter
        iou = np.where(union > 0, inter / np.maximum(union, 1e-12), 0.0)
        order = rest[iou <= iou_threshold]
    return keep


def postprocess(output: np.ndarray, lb: Letterbox, class_map: ClassMap,
                score_threshold: float, nms_iou: float,
                max_detections: int) -> List[Detection]:
    """
    Turn raw YOLO output (1, 4 + nc, N) into detections in source pixels.

    Each anchor takes its best class. Anchors whose best class is unmapped
    or below the threshold are dropped. NMS runs per our class, so model
    classes mapped to the same class of ours suppress each other.
    """
    if output.ndim != 3 or output.shape[0] != 1:
        raise DetectionConfigError(f'unexpected output shape {output.shape}')
    nc = output.shape[1] - 4
    if nc != class_map.num_model_classes:
        raise DetectionConfigError(
            f'model output has {nc} classes, class map expects '
            f'{class_map.num_model_classes}')
    pred = output[0].T                                   # (N, 4 + nc)
    cls_scores = pred[:, 4:]
    best = cls_scores.argmax(axis=1)
    conf = cls_scores[np.arange(len(best)), best]
    keep = (conf > score_threshold) & class_map.mapped[best]
    if not keep.any():
        return []
    xywh, conf, best = pred[keep, :4], conf[keep], best[keep]
    boxes = np.empty_like(xywh)
    boxes[:, 0] = xywh[:, 0] - xywh[:, 2] / 2
    boxes[:, 1] = xywh[:, 1] - xywh[:, 3] / 2
    boxes[:, 2] = xywh[:, 0] + xywh[:, 2] / 2
    boxes[:, 3] = xywh[:, 1] + xywh[:, 3] / 2
    # Undo the letterbox, then clip to the source image.
    boxes[:, [0, 2]] = (boxes[:, [0, 2]] - lb.pad_x) / lb.scale
    boxes[:, [1, 3]] = (boxes[:, [1, 3]] - lb.pad_y) / lb.scale
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, lb.src_width)
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, lb.src_height)

    ours = np.array([class_map.lookup(i) for i in best])
    detections = []
    for name in np.unique(ours):
        idx = np.flatnonzero(ours == name)
        for k in nms(boxes[idx], conf[idx], nms_iou):
            i = idx[k]
            x1, y1, x2, y2 = (float(v) for v in boxes[i])
            if x2 > x1 and y2 > y1:
                detections.append(
                    Detection(str(name), float(conf[i]), x1, y1, x2, y2))
    detections.sort(key=lambda d: -d.score)
    return detections[:max_detections]


def draw_detections(img_bgr: np.ndarray, detections: List[Detection]
                    ) -> np.ndarray:
    """Copy of the image with boxes and labels drawn."""
    out = img_bgr.copy()
    thickness = max(1, round(out.shape[1] / 400))
    for d in detections:
        p1 = (int(d.x1), int(d.y1))
        p2 = (int(d.x2), int(d.y2))
        cv2.rectangle(out, p1, p2, (0, 255, 0), thickness)
        label = f'{d.class_name} {d.score:.2f}'
        cv2.putText(out, label, (p1[0], max(p1[1] - 4, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4 * thickness, (0, 255, 0),
                    thickness)
    return out


# ---------------------------------------------------------------- frames


class RateGate:
    """
    Decide from image stamps whether a camera's frame is due (spec 6.1).

    The schedule is phase-locked: each accepted frame advances the due time
    by one period, so the long-run rate equals the target whenever the
    source is faster. If the gate falls more than a period behind (a gap
    in the stream), it restarts from the current frame. A stamp that goes
    backwards (bag loop, clock reset) also restarts it.
    """

    def __init__(self, rate_hz: float) -> None:
        """Create a gate; rate_hz <= 0 accepts nothing."""
        self._period = 0.0
        self._next_due: Optional[float] = None
        self._last_stamp: Optional[float] = None
        self._last_accepted: Optional[float] = None
        self.set_rate(rate_hz)

    @property
    def rate_hz(self) -> float:
        """Return the current target rate in Hz."""
        return 1.0 / self._period if self._period > 0 else 0.0

    def set_rate(self, rate_hz: float) -> None:
        """
        Change the target rate.

        The next frame is due one new period after the last accepted one.
        """
        self._period = 1.0 / rate_hz if rate_hz > 0 else 0.0
        if self._last_accepted is not None and self._period > 0:
            self._next_due = self._last_accepted + self._period

    def offer(self, stamp: float) -> bool:
        """Return True if the frame with this stamp should be processed."""
        if self._period <= 0:
            return False
        if self._last_stamp is not None and stamp < self._last_stamp:
            self._next_due = None
        self._last_stamp = stamp
        if self._next_due is None:
            self._next_due = stamp
        if stamp + _STAMP_EPS < self._next_due:
            return False
        self._last_accepted = stamp
        self._next_due += self._period
        if stamp - self._next_due > self._period:
            self._next_due = stamp + self._period
        return True


class DebugImageGate:
    """
    Decide whether to build a debug image for a processed frame (spec 6.1).

    Nothing is built while no one subscribes, so an enabled debug image costs
    nothing until a viewer (the laptop dashboard) connects. With a viewer the
    images are limited to rate_hz in stamp time; rate_hz <= 0 sends one per
    processed frame. A frame skipped for lack of subscribers does not advance
    the schedule, so the first frame after a viewer connects is sent.
    """

    def __init__(self, rate_hz: float) -> None:
        """Create a gate for one camera."""
        self._gate = RateGate(rate_hz) if rate_hz > 0 else None

    def want(self, stamp: float, subscribers: int) -> bool:
        """Return True if a debug image should be built for this frame."""
        if subscribers <= 0:
            return False
        return True if self._gate is None else self._gate.offer(stamp)


class LatestSlots:
    """
    One pending frame per camera, newest wins; thread-safe.

    The producer (image callbacks) puts frames; the consumer (inference
    worker) takes the slot with the oldest stamp, so no camera starves.
    """

    def __init__(self) -> None:
        """Create empty slots."""
        self._slots: Dict[str, Tuple[float, Any]] = {}
        self._cond = threading.Condition()
        self._closed = False
        self.replaced: Dict[str, int] = {}

    def put(self, camera: str, stamp: float, item: Any) -> None:
        """Store a frame, replacing any pending one for the camera."""
        with self._cond:
            if camera in self._slots:
                self.replaced[camera] = self.replaced.get(camera, 0) + 1
            self._slots[camera] = (stamp, item)
            self._cond.notify()

    def take(self, timeout: Optional[float] = None
             ) -> Optional[Tuple[str, Any]]:
        """
        Remove and return (camera, item) with the oldest stamp.

        Returns None after the timeout, or at once when closed.
        """
        with self._cond:
            if not self._slots and not self._closed:
                self._cond.wait(timeout)
            if not self._slots or self._closed:
                return None
            camera = min(self._slots, key=lambda c: self._slots[c][0])
            _, item = self._slots.pop(camera)
            return camera, item

    def clear(self) -> None:
        """Drop every pending frame."""
        with self._cond:
            self._slots.clear()

    def wake(self) -> None:
        """Make a waiting take() return now (None if nothing is pending)."""
        with self._cond:
            self._cond.notify_all()

    def close(self) -> None:
        """Wake the consumer and make take() return None from now on."""
        with self._cond:
            self._closed = True
            self._cond.notify_all()
