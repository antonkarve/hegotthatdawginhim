"""
Checkerboard intrinsic calibration (P2 task 6, plan Q3).

ROS-free. Finds board corners, keeps still and well-spread views, fits the
plumb_bob, rational_polynomial and equidistant models, compares them on
held-out views, and writes a camera_info YAML (camera_calibration_parsers
format) that v4l2_camera loads through camera_info_url.
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

MODELS = ('plumb_bob', 'rational_polynomial', 'equidistant')
_SB_FLAGS = (cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE
             | cv2.CALIB_CB_ACCURACY)
_CRITERIA = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-9)


@dataclass(frozen=True)
class View:
    """Board corners found in one frame."""

    stamp: float
    corners: np.ndarray          # N x 2, pixels
    sharpness: float


@dataclass(frozen=True)
class Calibration:
    """One fitted model."""

    model: str
    k: np.ndarray
    d: np.ndarray
    train_rms: float
    test_rms: float
    views: int


def board_points(cols: int, rows: int, square_m: float) -> np.ndarray:
    """Return inner-corner positions on the board plane (z = 0), N x 3, metres."""
    grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    pts = np.zeros((cols * rows, 3), np.float32)
    pts[:, :2] = grid * square_m
    return pts


def find_corners(gray: np.ndarray, cols: int,
                 rows: int) -> Optional[np.ndarray]:
    """Return inner corners (N x 2) of a cols x rows board, or None."""
    found, corners = cv2.findChessboardCornersSB(gray, (cols, rows),
                                                 flags=_SB_FLAGS)
    if not found:
        return None
    return corners.reshape(-1, 2).astype(np.float64)


def sharpness(gray: np.ndarray) -> float:
    """Return the variance of the Laplacian: higher is sharper."""
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def is_still(a: np.ndarray, b: np.ndarray, max_motion_px: float) -> bool:
    """Return True if the board moved less than max_motion_px between views."""
    return float(np.mean(np.linalg.norm(a - b, axis=1))) < max_motion_px


def select_views(views: Sequence[View], width: int, height: int,
                 max_views: int, grid: Tuple[int, int] = (4, 3),
                 scale_bins: int = 3) -> List[View]:
    """
    Pick well-spread views: the sharpest per (position, size, tilt) bucket.

    A bucket is the board centre's cell in a grid over the image, its size
    in pixels and its foreshortening, so near, far, edge, corner and tilted
    views all get in before repeats of the same pose.
    """
    buckets: Dict[Tuple[int, int, int, int], View] = {}
    for v in views:
        lo, hi = v.corners.min(axis=0), v.corners.max(axis=0)
        cx, cy = (lo + hi) / 2
        cell = (min(int(cx / width * grid[0]), grid[0] - 1),
                min(int(cy / height * grid[1]), grid[1] - 1))
        size = (hi - lo).max() / max(width, height)
        scale = min(int(size * scale_bins * 1.5), scale_bins - 1)
        aspect = (hi - lo)[0] / max((hi - lo)[1], 1e-6)
        tilt = 0 if 0.6 < aspect < 1.1 else 1
        key = (cell[0], cell[1], scale, tilt)
        if key not in buckets or v.sharpness > buckets[key].sharpness:
            buckets[key] = v
    chosen = sorted(buckets.values(), key=lambda v: -v.sharpness)
    return chosen[:max_views]


def thin_views(views: Sequence[View], min_dt_s: float) -> List[View]:
    """
    Keep views at least min_dt_s apart, in stamp order.

    For recordings whose poses repeat across the image, where select_views
    keeps too few: consecutive frames of one still pose add no information.
    """
    kept: List[View] = []
    for v in sorted(views, key=lambda v: v.stamp):
        if not kept or v.stamp - kept[-1].stamp >= min_dt_s:
            kept.append(v)
    return kept


def _rms(errors: Sequence[np.ndarray]) -> float:
    allerr = np.concatenate([e.reshape(-1, 2) for e in errors])
    return float(np.sqrt(np.mean(np.sum(allerr ** 2, axis=1))))


def _fit(model: str, obj: List[np.ndarray], img: List[np.ndarray],
         size: Tuple[int, int], fixed_d: Optional[np.ndarray] = None):
    if fixed_d is not None:
        # Only K is fitted, starting from a free fit of the same views.
        k, _ = _fit('plumb_bob', obj, img, size)
        flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K1
                 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
                 | cv2.CALIB_FIX_TANGENT_DIST)
        d0 = np.asarray(fixed_d, dtype=np.float64).reshape(1, 5).copy()
        _, k, _, _, _ = cv2.calibrateCamera(
            [o.astype(np.float32) for o in obj],
            [i.astype(np.float32) for i in img], size, k, d0, flags=flags,
            criteria=_CRITERIA)
        return k, d0.ravel()
    if model == 'equidistant':
        # cv2.fisheye.calibrate from an identity K sometimes diverges, so it
        # starts from the pinhole fit of the same views.
        k, _ = _fit('plumb_bob', obj, img, size)
        d = np.zeros((4, 1))
        flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
                 | cv2.fisheye.CALIB_FIX_SKEW
                 | cv2.fisheye.CALIB_USE_INTRINSIC_GUESS)
        _, k, d, _, _ = cv2.fisheye.calibrate(
            [o.reshape(-1, 1, 3) for o in obj],
            [i.reshape(-1, 1, 2) for i in img], size, k, d, flags=flags,
            criteria=_CRITERIA)
        return k, d.ravel()
    flags = cv2.CALIB_RATIONAL_MODEL if model == 'rational_polynomial' else 0
    _, k, d, _, _ = cv2.calibrateCamera(
        [o.astype(np.float32) for o in obj],
        [i.astype(np.float32) for i in img], size, None, None, flags=flags,
        criteria=_CRITERIA)
    d = d.ravel()
    return k, (d[:8] if model == 'rational_polynomial' else d[:5])


def _errors(model: str, k: np.ndarray, d: np.ndarray, obj: List[np.ndarray],
            img: List[np.ndarray]) -> List[np.ndarray]:
    errs = []
    for o, i in zip(obj, img):
        if model == 'equidistant':
            ok, rvec, tvec = cv2.solvePnP(
                o, cv2.fisheye.undistortPoints(i.reshape(-1, 1, 2), k, d),
                np.eye(3), None)
            proj, _ = cv2.fisheye.projectPoints(o.reshape(-1, 1, 3), rvec,
                                                tvec, k, d)
        else:
            ok, rvec, tvec = cv2.solvePnP(o, i, k, d)
            proj, _ = cv2.projectPoints(o, rvec, tvec, k, d)
        errs.append(proj.reshape(-1, 2) - i)
    return errs


def calibrate(model: str, board: np.ndarray, views: Sequence[View],
              width: int, height: int, test_every: int = 5,
              fixed_d: Optional[Sequence[float]] = None) -> Calibration:
    """
    Fit one model, holding out every test_every-th view for the test RMS.

    The test RMS is what models are compared on: a model with more
    coefficients always fits its own views better. With fixed_d (plumb_bob
    only, five coefficients), the distortion is kept and only K is fitted:
    for a unit of the same lens whose views do not reach the image corners.
    """
    if model not in MODELS:
        raise ValueError(f'unknown model {model!r}')
    if fixed_d is not None and (model != 'plumb_bob' or len(fixed_d) != 5):
        raise ValueError('fixed_d needs plumb_bob and five coefficients')
    train = [v for i, v in enumerate(views) if i % test_every]
    test = [v for i, v in enumerate(views) if not i % test_every]
    obj = [board] * len(train)
    k, d = _fit(model, obj, [v.corners for v in train], (width, height),
                None if fixed_d is None else np.asarray(fixed_d, float))
    train_rms = _rms(_errors(model, k, d, obj, [v.corners for v in train]))
    test_rms = (_rms(_errors(model, k, d, [board] * len(test),
                             [v.corners for v in test]))
                if test else float('nan'))
    return Calibration(model, k, np.asarray(d, dtype=np.float64), train_rms,
                       test_rms, len(views))


def choose(results: Sequence[Calibration],
           min_gain: float = 0.1) -> Calibration:
    """
    Pick the simplest model unless a richer one is clearly better.

    Order of preference: plumb_bob, then equidistant, then
    rational_polynomial; a later one wins only if its test RMS is at least
    min_gain (10%) lower than the current pick's.
    """
    order = {'plumb_bob': 0, 'equidistant': 1, 'rational_polynomial': 2}
    ranked = sorted(results, key=lambda r: order[r.model])
    pick = ranked[0]
    for r in ranked[1:]:
        if np.isfinite(r.test_rms) and r.test_rms < pick.test_rms * (
                1 - min_gain):
            pick = r
    return pick


def camera_info_yaml(cal: Calibration, width: int, height: int,
                     camera_name: str) -> dict:
    """Return the camera_info mapping in the camera_calibration_parsers YAML format."""
    k = cal.k
    p = np.zeros((3, 4))
    p[:, :3] = k
    return {
        'image_width': int(width),
        'image_height': int(height),
        'camera_name': camera_name,
        'camera_matrix': {'rows': 3, 'cols': 3,
                          'data': [float(v) for v in k.ravel()]},
        'distortion_model': cal.model,
        'distortion_coefficients': {'rows': 1, 'cols': int(cal.d.size),
                                    'data': [float(v) for v in cal.d]},
        'rectification_matrix': {'rows': 3, 'cols': 3,
                                 'data': [float(v) for v in np.eye(3).ravel()]},
        'projection_matrix': {'rows': 3, 'cols': 4,
                              'data': [float(v) for v in p.ravel()]},
    }
