"""Draw projected lidar points on an image, coloured by depth (spec 9.1)."""

import cv2
import numpy as np


def draw_points(img_bgr: np.ndarray, uv: np.ndarray, depth: np.ndarray,
                max_depth_m: float = 6.0, radius: int = 2) -> np.ndarray:
    """
    Return a copy of img_bgr with points at uv (N x 2) drawn by depth.

    Near points are red, far ones blue (cv2 JET, reversed); points outside
    the image or at NaN pixels are skipped.
    """
    out = img_bgr.copy()
    h, w = out.shape[:2]
    ok = np.isfinite(uv).all(axis=1)
    px = np.round(uv[ok]).astype(int)
    d = depth[ok]
    inside = (px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h)
    px, d = px[inside], d[inside]
    if not len(d):
        return out
    level = np.clip(255 - d / max_depth_m * 255, 0, 255).astype(np.uint8)
    colours = cv2.applyColorMap(level.reshape(-1, 1), cv2.COLORMAP_JET)
    # Far points first, so near ones stay on top.
    for i in np.argsort(-d):
        c = tuple(int(v) for v in colours[i, 0])
        cv2.circle(out, (int(px[i, 0]), int(px[i, 1])), radius, c, -1)
    return out
