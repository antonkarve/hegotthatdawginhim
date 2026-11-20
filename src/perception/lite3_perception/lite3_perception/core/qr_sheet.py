"""
QR codes for printed test sheets (tools/make_qr_sheet.py).

The code's printed size is the side of its modules, without the quiet
zone, so a "10 cm" code measures 10 cm from the outer edge of one finder
pattern to the opposite edge. Encoding uses zxing-cpp, the decoder of
spec 6.3, so a sheet that does not decode here would not decode on the
robot either.
"""

from typing import List, Tuple

import numpy as np

QUIET_ZONE_MODULES = 4      # ISO/IEC 18004 minimum
EC_LEVELS = ('L', 'M', 'Q', 'H')


def qr_modules(text: str, ec_level: str = 'M') -> np.ndarray:
    """Return the code's modules as a square bool array (True = black)."""
    if ec_level not in EC_LEVELS:
        raise ValueError(f'ec_level must be one of {EC_LEVELS}')
    if not text:
        raise ValueError('empty QR text')
    import zxingcpp
    code = zxingcpp.create_barcode(
        text, zxingcpp.BarcodeFormat.QRCode, ec_level=ec_level)
    img = np.asarray(code.to_image(scale=1, add_quiet_zones=False))
    if img.ndim != 2 or img.shape[0] != img.shape[1]:
        raise ValueError(f'unexpected QR image shape {img.shape}')
    return img < 128


def module_rects(modules: np.ndarray, size: float,
                 origin: Tuple[float, float] = (0.0, 0.0)
                 ) -> List[Tuple[float, float, float, float]]:
    """
    Return black rectangles (x, y, width, height) for drawing the code.

    Units are those of `size` (the full side of the code). `origin` is the
    top-left corner; y grows downwards, as in the module array. Runs of
    black modules in a row are merged into one rectangle, so the drawing
    has no hairline gaps between modules.
    """
    n = modules.shape[0]
    pitch = size / n
    x0, y0 = origin
    rects = []
    for row in range(n):
        col = 0
        while col < n:
            if not modules[row, col]:
                col += 1
                continue
            start = col
            while col < n and modules[row, col]:
                col += 1
            rects.append((x0 + start * pitch, y0 + row * pitch,
                          (col - start) * pitch, pitch))
    return rects


def raster(modules: np.ndarray, module_px: int,
           quiet_zone: int = QUIET_ZONE_MODULES) -> np.ndarray:
    """Return a grayscale image of the code with its quiet zone."""
    img = np.where(modules, 0, 255).astype(np.uint8)
    img = np.kron(img, np.ones((module_px, module_px), dtype=np.uint8))
    pad = quiet_zone * module_px
    return np.pad(img, pad, constant_values=255)
