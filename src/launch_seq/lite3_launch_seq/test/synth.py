"""Synthetic test images: the blue target on a cluttered background."""

from typing import Tuple

import cv2
import numpy as np

W, H = 640, 480
RED_BGR = (30, 30, 210)
# The target: a ball glowing blue, HSV about (123, 100, 228).
TARGET_BGR = (228, 139, 150)


def background(seed: int = 0) -> np.ndarray:
    """Grey cluttered scene with non-red rectangles, lines and noise."""
    rng = np.random.default_rng(seed)
    img = np.full((H, W, 3), 128, np.uint8)
    for _ in range(25):
        x, y = int(rng.integers(0, W)), int(rng.integers(0, H))
        w, h = int(rng.integers(10, 120)), int(rng.integers(10, 120))
        # Reds, greens, greys and browns only: hue away from the blue target.
        colour = [int(c) for c in rng.choice(
            [(40, 40, 200), (60, 160, 60), (90, 90, 90), (40, 90, 140),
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
                 radius: float, colour=TARGET_BGR) -> np.ndarray:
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


# Sphere target: a lit globe whose colour changes, on a thin stand.
SPHERE_COLOURS = {
    'white': (235, 235, 235), 'red': (40, 40, 230), 'blue': (230, 90, 40),
    'green': (60, 220, 60), 'purple': (200, 60, 170),
}


def draw_sphere(img: np.ndarray, centre: Tuple[float, float], radius: float,
                colour=SPHERE_COLOURS['white'], lit: bool = True
                ) -> np.ndarray:
    """
    Draw a shaded sphere on a stand.

    lit: glowing from inside, nearly even. Not lit: lit from above, darker
    towards the bottom, as in a hall with ceiling lights.
    """
    out = img.copy()
    h, w = out.shape[:2]
    cx, cy = centre
    leg = (int(round(cx)), int(round(cy + radius)))
    for dx in (-0.8, 0.0, 0.8):
        foot = (int(round(cx + dx * radius)), int(round(cy + 2.6 * radius)))
        cv2.line(out, leg, foot, (35, 35, 35), max(1, int(radius * 0.06)))
    yy, xx = np.mgrid[:h, :w]
    d = np.hypot(xx - cx, yy - cy) / radius
    disc = d <= 1.0
    if lit:
        shade = 0.85 + 0.15 * (1.0 - d * d)
    else:
        shade = 0.95 - 0.35 * np.clip((yy - (cy - radius)) / (2 * radius),
                                      0.0, 1.0)
    col = np.array(colour, np.float32)[None, None, :] * shade[..., None]
    # Anti-aliased rim: blend over one pixel.
    a = np.clip((1.0 - d) * radius + 0.5, 0.0, 1.0)[..., None]
    blend = out.astype(np.float32) * (1 - a) + col * a
    out[disc | (a[..., 0] > 0)] = np.clip(
        blend[disc | (a[..., 0] > 0)], 0, 255).astype(np.uint8)
    return out


def sphere_scene(centre, radius, colour='white', lit=True, seed: int = 0
                 ) -> np.ndarray:
    """Background plus one sphere plus noise."""
    rng = np.random.default_rng(seed + 2000)
    img = draw_sphere(background(seed), centre, radius,
                      SPHERE_COLOURS[colour], lit)
    return add_noise(img, rng, 4.0)
