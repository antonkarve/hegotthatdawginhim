"""Detections rescaled to the reference camera (robot camera 2026-11-27)."""

import pytest

from lite3_launch_seq.align_node import to_reference


def test_no_camera_info_keeps_pixels():
    """Without camera_info the pixels are used as they are."""
    assert to_reference(480.0, 640, None, 460.0) == (160.0, 640)


def test_same_angle_at_1280_fx_690():
    """525 px off at fx 690 is the same angle as 350 px at fx 460."""
    err, width = to_reference(640.0 - 525.0, 1280, 690.0, 460.0)
    assert err == pytest.approx(-350.0)
    assert width == 853
    # tolerance 12 px at fx 460 is 1.5 deg; 18 px at fx 690 is too
    assert abs(to_reference(640.0 + 18.0, 1280, 690.0, 460.0)[0]) == \
        pytest.approx(12.0)
