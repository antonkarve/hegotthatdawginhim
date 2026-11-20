"""Tests for core/qr_sheet.py (QR test sheets)."""

import numpy as np
import pytest

from lite3_perception.core.qr_sheet import (
    QUIET_ZONE_MODULES, module_rects, qr_modules, raster)

try:
    import zxingcpp
except ImportError:
    zxingcpp = None

# A module-level importorskip skips every test file in this package's run,
# so a marker is used instead.
pytestmark = pytest.mark.skipif(
    zxingcpp is None, reason='zxing-cpp not installed (requirements.txt)')

TEXT = 'Another survivor is in the clinic'


def test_modules_round_trip():
    modules = qr_modules(TEXT)
    assert modules.shape[0] == modules.shape[1] >= 21
    img = raster(modules, module_px=6)
    found = [b.text for b in zxingcpp.read_barcodes(img)]
    assert found == [TEXT]


def test_rects_cover_exactly_the_black_modules():
    modules = qr_modules(TEXT)
    n = modules.shape[0]
    size = 10.0
    rects = module_rects(modules, size, origin=(2.0, 3.0))
    pitch = size / n
    drawn = np.zeros_like(modules)
    for x, y, w, h in rects:
        row = round((y - 3.0) / pitch)
        start = round((x - 2.0) / pitch)
        length = round(w / pitch)
        assert h == pytest.approx(pitch)
        assert not drawn[row, start:start + length].any()
        drawn[row, start:start + length] = True
    assert (drawn == modules).all()
    xs = [x for x, _, _, _ in rects] + [x + w for x, _, w, _ in rects]
    assert min(xs) == pytest.approx(2.0)
    assert max(xs) == pytest.approx(12.0)


def test_raster_has_quiet_zone():
    modules = qr_modules('x')
    img = raster(modules, module_px=3)
    pad = QUIET_ZONE_MODULES * 3
    assert img.shape[0] == modules.shape[0] * 3 + 2 * pad
    assert (img[:pad] == 255).all() and (img[:, :pad] == 255).all()


@pytest.mark.parametrize('text, ec', [('', 'M'), ('ok', 'X')])
def test_bad_input_rejected(text, ec):
    with pytest.raises(ValueError):
        qr_modules(text, ec)
