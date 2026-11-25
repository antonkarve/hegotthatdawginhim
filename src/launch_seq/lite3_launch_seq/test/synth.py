"""Synthetic test images: a red balloon on a cluttered background."""

from typing import Tuple

import cv2
import numpy as np

W, H = 640, 480
RED_BGR = (30, 30, 210)


def background(seed: int = 0) -> np.ndarray:
    """Grey cluttered scene with non-red rectangles, lines and noise."""
    rng = np.random.default_rng(seed)
    img = np.full((H, W, 3), 128, np.uint8)
    for _ in range(25):
        x, y = int(rng.integers(0, W)), int(rng.integers(0, H))
        w, h = int(rng.integers(10, 120)), int(rng.integers(10, 120))
        # Blues, greens, greys and browns only: hue away from red.
        colour = [int(c) for c in rng.choice(
            [(200, 120, 40), (60, 160, 60), (90, 90, 90), (40, 90, 140),
             (220, 220, 220), (30, 30, 30)])]
        cv2.rectangle(img, (x, y), (x + w, y + h), colour, -1)
    for _ in range(10):
        p1 = (int(rng.integers(0, W)), int(rng.integers(0, H)))
        p2 = (int(rng.integers(0, W)), int(rng.integers(0, H)))
        cv2.line(img, p1, p2, (160, 160, 60), 2)
    return add_noise(img, rng)


def add_noise(img: np.ndarray, rng, sigma: float = 6.0) -> np.ndarray:
    """Add Gaussian pixel noise."""
    noisy = img.astype(np.float32) + rng.normal(0, sigma, img.shape)
    return np.clip(noisy, 0, 255).astype(np.uint8)


def draw_balloon(img: np.ndarray, centre: Tuple[float, float],
                 radius: float, colour=RED_BGR) -> np.ndarray:
    """Draw a slightly tall ellipse with a highlight, like a lit balloon."""
    out = img.copy()
    shift = 4
    c = (int(round(centre[0] * (1 << shift))),
         int(round(centre[1] * (1 << shift))))
    axes = (int(round(radius * (1 << shift))),
            int(round(radius * 1.15 * (1 << shift))))
    cv2.ellipse(out, c, axes, 0, 0, 360, colour, -1, cv2.LINE_AA, shift)
    hl = (int(round(centre[0] - radius * 0.35)),
          int(round(centre[1] - radius * 0.4)))
    cv2.circle(out, hl, max(1, int(radius * 0.12)), (90, 90, 240), -1)
    return out


def scene(centre, radius, seed: int = 0) -> np.ndarray:
    """Background plus one balloon plus noise."""
    rng = np.random.default_rng(seed + 1000)
    return add_noise(draw_balloon(background(seed), centre, radius), rng, 4.0)
