"""
Camera models, rigid transforms, pixel rays and floor rays.

Spec sections 8.3, 8.4 and 9. ROS-free: cameras come from plain camera_info
fields, transforms are 4 x 4 numpy arrays. Points in a camera's optical frame
follow the ROS optical convention (z forward, x right, y down).
"""

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

DISTORTION_MODELS = ('plumb_bob', 'rational_polynomial', 'equidistant')
# Points closer than this along the optical axis are treated as behind.
MIN_DEPTH_M = 0.05
_EPS = 1e-9
_UNDISTORT_CRITERIA = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100,
                       1e-10)


class CameraModelError(ValueError):
    """Raised for a camera_info that cannot be used."""


@dataclass(frozen=True)
class CameraModel:
    """Intrinsics and distortion of one camera (sensor_msgs/CameraInfo)."""

    width: int
    height: int
    k: np.ndarray
    d: np.ndarray
    distortion_model: str

    @classmethod
    def from_camera_info(cls, width: int, height: int, k: Sequence[float],
                         d: Sequence[float],
                         distortion_model: str) -> 'CameraModel':
        """Build from camera_info fields; an all-zero K is uncalibrated."""
        k_arr = np.asarray(k, dtype=np.float64).reshape(3, 3)
        if k_arr[0, 0] <= 0 or k_arr[1, 1] <= 0:
            raise CameraModelError('uncalibrated camera_info (fx or fy <= 0)')
        if width <= 0 or height <= 0:
            raise CameraModelError(f'bad image size {width} x {height}')
        model = distortion_model or 'plumb_bob'
        if model not in DISTORTION_MODELS:
            raise CameraModelError(f'unsupported distortion model {model!r}')
        d_arr = np.asarray(d, dtype=np.float64).ravel()
        if model == 'equidistant':
            if d_arr.size == 0:
                d_arr = np.zeros(4)
            if d_arr.size != 4:
                raise CameraModelError(
                    f'equidistant needs 4 coefficients, got {d_arr.size}')
        elif d_arr.size not in (0, 4, 5, 8, 12, 14):
            raise CameraModelError(
                f'{model} with {d_arr.size} coefficients is not supported')
        return cls(int(width), int(height), k_arr, d_arr, model)

    def project(self, points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        Project optical-frame points (N x 3) to pixels.

        Returns (uv N x 2, in_front N bool). Pixels of points behind the
        camera are undefined; use the mask.
        """
        pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        in_front = pts[:, 2] > MIN_DEPTH_M
        uv = np.full((pts.shape[0], 2), np.nan)
        if not np.any(in_front):
            return uv, in_front
        front = pts[in_front].reshape(-1, 1, 3)
        zero = np.zeros(3)
        if self.distortion_model == 'equidistant':
            out, _ = cv2.fisheye.projectPoints(front, zero, zero, self.k,
                                               self.d)
        else:
            out, _ = cv2.projectPoints(front, zero, zero, self.k, self.d)
        uv[in_front] = out.reshape(-1, 2)
        return uv, in_front

    def pixel_rays(self, uv: np.ndarray) -> np.ndarray:
        """Return unit rays (N x 3) in the optical frame through pixels (N x 2)."""
        pix = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
        if self.distortion_model == 'equidistant':
            return self._fisheye_rays(pix.reshape(-1, 2))
        norm = cv2.undistortPointsIter(pix, self.k, self.d, None, None,
                                       _UNDISTORT_CRITERIA)
        xy = norm.reshape(-1, 2)
        rays = np.column_stack([xy, np.ones(xy.shape[0])])
        return rays / np.linalg.norm(rays, axis=1, keepdims=True)

    def _fisheye_rays(self, uv: np.ndarray) -> np.ndarray:
        # cv2.fisheye.undistortPoints in OpenCV 4.5 stops after 10 fixed
        # iterations and is off by tenths of a pixel at wide angles, so the
        # equidistant model is inverted here by Newton's method on theta.
        fx, fy = self.k[0, 0], self.k[1, 1]
        cx, cy, skew = self.k[0, 2], self.k[1, 2], self.k[0, 1]
        yd = (uv[:, 1] - cy) / fy
        xd = (uv[:, 0] - cx - skew * yd) / fx
        theta_d = np.hypot(xd, yd)
        k1, k2, k3, k4 = self.d
        theta = theta_d.copy()
        for _ in range(20):
            t2 = theta * theta
            f = theta * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))))
            df = 1 + t2 * (3 * k1 + t2 * (5 * k2 + t2 * (7 * k3 + t2 * 9 * k4)))
            theta = theta - (f - theta_d) / df
        scale = np.where(theta_d > _EPS, np.sin(theta) / np.maximum(
            theta_d, _EPS), 1.0)
        return np.column_stack([xd * scale, yd * scale, np.cos(theta)])

    def pixel_ray(self, u: float, v: float) -> np.ndarray:
        """Return the unit ray in the optical frame through one pixel."""
        return self.pixel_rays(np.array([[u, v]]))[0]


# ------------------------------------------------------------ transforms


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix of a unit quaternion (x, y, z, w)."""
    q = np.array([x, y, z, w], dtype=np.float64)
    n = np.linalg.norm(q)
    if n < _EPS:
        raise ValueError('zero quaternion')
    x, y, z, w = q / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_quaternion(rot: np.ndarray) -> Tuple[float, float, float, float]:
    """Return the unit quaternion (x, y, z, w) of a rotation matrix."""
    m = np.asarray(rot, dtype=np.float64)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s,
             (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0, 0.0, 0.0, (m[k, j] - m[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
    q = np.asarray(q) / np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return float(q[0]), float(q[1]), float(q[2]), float(q[3])


def make_transform(translation: Sequence[float],
                   quaternion: Sequence[float]) -> np.ndarray:
    """4 x 4 transform from a translation and a quaternion (x, y, z, w)."""
    t = np.eye(4)
    t[:3, :3] = quaternion_matrix(*quaternion)
    t[:3, 3] = np.asarray(translation, dtype=np.float64)
    return t


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix from fixed-axis roll, pitch, yaw (REP 103, radians)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def invert(t: np.ndarray) -> np.ndarray:
    """Inverse of a rigid 4 x 4 transform."""
    inv = np.eye(4)
    rot = t[:3, :3].T
    inv[:3, :3] = rot
    inv[:3, 3] = -rot @ t[:3, 3]
    return inv


def apply(t: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Apply a 4 x 4 transform to points (N x 3)."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return pts @ t[:3, :3].T + t[:3, 3]


def apply_ray(t: np.ndarray, origin: np.ndarray,
              direction: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Transform a ray (origin, direction) by a 4 x 4 transform."""
    o = t[:3, :3] @ np.asarray(origin, dtype=np.float64) + t[:3, 3]
    d = t[:3, :3] @ np.asarray(direction, dtype=np.float64)
    return o, d / np.linalg.norm(d)


# ------------------------------------------------------------ floor rays


def floor_hit(origin: np.ndarray, direction: np.ndarray,
              floor_z: float = 0.0) -> Optional[np.ndarray]:
    """
    Where a ray meets the plane z = floor_z (spec 8.4).

    Returns None if the ray does not point down towards the floor.
    """
    o = np.asarray(origin, dtype=np.float64)
    d = np.asarray(direction, dtype=np.float64)
    if d[2] > -_EPS or o[2] <= floor_z:
        return None
    s = (floor_z - o[2]) / d[2]
    return o + s * d


def height_at_range(origin: np.ndarray, direction: np.ndarray,
                    range_m: float) -> Optional[float]:
    """
    Height of a ray where its horizontal distance from origin is range_m.

    Spec 9.3, step 3. Returns None for a vertical ray.
    """
    o = np.asarray(origin, dtype=np.float64)
    d = np.asarray(direction, dtype=np.float64)
    horizontal = float(np.hypot(d[0], d[1]))
    if horizontal < _EPS:
        return None
    return float(o[2] + d[2] * range_m / horizontal)


def horizontal_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Distance between two points in the x-y plane."""
    return float(np.hypot(a[0] - b[0], a[1] - b[1]))


def floor_frame(t_parent_base: np.ndarray, base_height_m: float) -> np.ndarray:
    """
    Frame on the floor under a base, keeping only the base's yaw.

    For the stand-in map -> arena (docs/SPEC.md 6.1): origin directly below
    the base at base_height_m, z up, x along the base's heading. Assumes the
    base is level when this is taken.
    """
    heading = t_parent_base[:3, :3] @ np.array([1.0, 0.0, 0.0])
    yaw = float(np.arctan2(heading[1], heading[0]))
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(0.0, 0.0, yaw)
    t[:3, 3] = t_parent_base[:3, 3] - np.array([0.0, 0.0, base_height_m])
    return t
