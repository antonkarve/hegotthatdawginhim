"""P2 G1: locating one frame's detections (core/fusion.py)."""

import math

import numpy as np
import pytest

import dataclasses

from lite3_perception.core.fusion import Detection, FusionParams, locate_frame
from lite3_perception.core.geometry import (
    Box, REJECT_ABOVE_WALL, REJECT_SEEN_THROUGH, REJECT_TOP_CUT_OFF,
    REJECT_TOP_TOO_HIGH)
from lite3_perception.core.projection import (
    apply, CameraModel, invert, rpy_matrix)

K = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
CAMERA = CameraModel.from_camera_info(640, 480, K, [], 'plumb_bob')
HEIGHT = 0.4
WALL_X = 2.0
PARAMS = FusionParams(
    box_shrink=0.1, cluster_tolerance_m=0.1, min_cluster_points=5,
    survivor_max_top_height_m=0.6,
    height_check_classes=frozenset({'survivor'}),
    floor_ray_classes=frozenset({'uneven_terrain'}),
    floor_point_classes=frozenset({'stairs'}))


def camera_to_arena(height=HEIGHT, pitch_deg=0.0):
    """Optical frame -> arena for a camera at (0, 0, height) facing +x."""
    optical_to_body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0],
                                [0.0, -1.0, 0.0]])
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(0.0, math.radians(pitch_deg), 0.0) @ optical_to_body
    t[:3, 3] = [0.0, 0.0, height]
    return t


def plane(x, y_range, z_range, step=0.02):
    """Grid of points on the plane x = const."""
    ys = np.arange(y_range[0], y_range[1] + 1e-9, step)
    zs = np.arange(z_range[0], z_range[1] + 1e-9, step)
    return np.array([(x, y, z) for y in ys for z in zs])


def scene():
    """Return a 0.45 m wall at x = 2 and a person 2 m behind it."""
    return np.vstack([plane(WALL_X, (-1.0, 1.0), (0.0, 0.45)),
                      plane(WALL_X + 2.0, (-0.2, 0.2), (0.75, 1.7))])


def box_around(corners_arena, t):
    """Pixel box around arena points seen by the camera at t."""
    uv, _ = CAMERA.project(apply(invert(t), corners_arena))
    lo, hi = uv.min(axis=0), uv.max(axis=0)
    return Box((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[0] - lo[0],
               hi[1] - lo[1])


def _run(detections, t=None, cloud=None):
    t = camera_to_arena() if t is None else t
    cloud = scene() if cloud is None else cloud
    return locate_frame(detections, CAMERA, t, apply(invert(t), cloud),
                        PARAMS)


def test_survivor_print_and_person_behind_wall():
    t = camera_to_arena()
    print_box = box_around(np.array([[WALL_X, -0.1, 0.05],
                                     [WALL_X, 0.1, 0.35]]), t)
    person_box = box_around(np.array([[WALL_X + 2, -0.2, 0.0],
                                      [WALL_X + 2, 0.2, 1.7]]), t)
    out = _run([Detection('survivor', 0.8, print_box),
                Detection('survivor', 0.9, person_box)], t)
    printed, person = out
    assert printed.has_position and printed.valid
    assert printed.position[0] == pytest.approx(WALL_X, abs=0.02)
    assert printed.range_m == pytest.approx(WALL_X, abs=0.02)
    assert printed.top_height_m == pytest.approx(0.35, abs=0.01)
    assert printed.camera_position == pytest.approx((0.0, 0.0, HEIGHT))
    assert not printed.has_floor_position
    assert person.has_position and not person.valid
    assert person.reject_reason == REJECT_TOP_TOO_HIGH
    assert person.top_height_m == pytest.approx(1.05, abs=0.02)


def test_uneven_terrain_uses_floor_ray():
    t = camera_to_arena(pitch_deg=20.0)
    # A low block 1.0-1.2 m ahead: its box's bottom edge is on the floor.
    box = box_around(np.array([[1.0, -0.15, 0.0], [1.0, 0.15, 0.08]]), t)
    (located,) = _run([Detection('uneven_terrain', 0.7, box)], t,
                      cloud=np.zeros((0, 3)))
    assert located.has_position and located.has_floor_position
    assert located.position == pytest.approx((1.0, 0.0, 0.0), abs=0.01)
    assert located.floor_position == located.position
    assert math.isnan(located.top_height_m)


def test_stairs_get_lidar_position_and_floor_point():
    t = camera_to_arena(pitch_deg=10.0)
    steps = plane(1.5, (-0.3, 0.3), (0.0, 0.3))
    box = box_around(np.array([[1.5, -0.3, 0.0], [1.5, 0.3, 0.3]]), t)
    (located,) = _run([Detection('stairs', 0.6, box)], t, cloud=steps)
    assert located.has_position
    assert located.position[0] == pytest.approx(1.5, abs=0.02)
    assert located.has_floor_position
    assert located.floor_position[0] == pytest.approx(1.5, abs=0.02)
    assert located.floor_position[2] == pytest.approx(0.0, abs=1e-9)


def test_no_points_means_no_position_and_no_rejection():
    t = camera_to_arena()
    box = box_around(np.array([[WALL_X, -0.1, 0.05], [WALL_X, 0.1, 0.35]]), t)
    (located,) = _run([Detection('survivor', 0.8, box)], t,
                      cloud=np.zeros((0, 3)))
    assert not located.has_position
    assert math.isnan(located.range_m) and math.isnan(located.top_height_m)
    assert located.valid


def test_empty_frame():
    assert _run([]) == []


# Blind-zone fallback (spec 9.4): a camera 0.4 m up, pitched down 30 deg,
# with a wall 0.5 m ahead and no lidar points.
BLIND = FusionParams(
    box_shrink=0.1, cluster_tolerance_m=0.1, min_cluster_points=5,
    survivor_max_top_height_m=0.6,
    height_check_classes=frozenset({'survivor'}),
    floor_ray_classes=frozenset({'uneven_terrain'}),
    floor_point_classes=frozenset({'stairs'}),
    blind_zone_classes=frozenset({'survivor'}),
    blind_zone_max_range_m=1.2, blind_zone_range_margin_m=0.15,
    blind_zone_wall_backoff_m=0.1)
NEAR_WALL = 0.5


def wall_at(x_wall):
    """Wall ray-cast for a wall on the plane x = x_wall."""
    def walls(x, y, yaw, max_range_m):
        c = math.cos(yaw)
        if c <= 1e-9:
            return math.inf
        d = (x_wall - x) / c
        return d if 0.0 <= d <= max_range_m else math.inf
    return walls


def _blind(box, walls, cloud=None):
    t = camera_to_arena(pitch_deg=30.0)
    cloud = np.zeros((0, 3)) if cloud is None else cloud
    return locate_frame([Detection('survivor', 0.8, box)], CAMERA, t,
                        apply(invert(t), cloud), BLIND, walls)[0], t


def test_blind_zone_print_is_placed_on_the_wall():
    t = camera_to_arena(pitch_deg=30.0)
    box = box_around(np.array([[NEAR_WALL, -0.1, 0.05],
                               [NEAR_WALL, 0.1, 0.3]]), t)
    located, _ = _blind(box, wall_at(NEAR_WALL))
    assert located.has_position and located.valid and located.blind_zone
    # Backed off 0.1 m from the wall towards the camera.
    assert located.position[0] == pytest.approx(NEAR_WALL - 0.1, abs=0.02)
    assert located.position[1] == pytest.approx(0.0, abs=0.02)
    # Height checked at the wall.
    assert located.top_height_m == pytest.approx(0.3, abs=0.02)


def test_blind_zone_needs_a_wall_within_the_floor_bound():
    t = camera_to_arena(pitch_deg=30.0)
    box = box_around(np.array([[NEAR_WALL, -0.1, 0.05],
                               [NEAR_WALL, 0.1, 0.3]]), t)
    # The wall on the map is past the floor bound: no position.
    far, _ = _blind(box, wall_at(1.5))
    assert not far.has_position and not far.blind_zone
    # No map: no position.
    unknown, _ = _blind(box, lambda *a: None)
    assert not unknown.has_position


def test_blind_zone_not_used_far_away_or_with_lidar():
    t = camera_to_arena(pitch_deg=30.0)
    # Bottom 1.5 m away: beyond blind_zone_max_range_m.
    box = box_around(np.array([[1.5, -0.1, 0.0], [1.5, 0.1, 0.3]]), t)
    located, _ = _blind(box, wall_at(1.5))
    assert not located.has_position
    # Lidar points on the print: the lidar position wins.
    box = box_around(np.array([[NEAR_WALL, -0.1, 0.05],
                               [NEAR_WALL, 0.1, 0.3]]), t)
    wall = plane(NEAR_WALL, (-0.3, 0.3), (0.0, 0.35))
    located, _ = _blind(box, wall_at(NEAR_WALL), cloud=wall)
    assert located.has_position and not located.blind_zone
    assert located.position[0] == pytest.approx(NEAR_WALL, abs=0.02)


def test_blind_zone_person_behind_a_wall_gets_no_position():
    # A level camera; a person 1.5 m behind a 0.35 m wall 0.5 m ahead, feet
    # hidden: the box bottom is the wall top, whose ray meets the floor far
    # beyond the 1.2 m bound.
    t = camera_to_arena()
    box = box_around(np.array([[NEAR_WALL, -0.2, 0.35],
                               [2.0, 0.2, 1.0]]), t)
    located = locate_frame([Detection('survivor', 0.9, box)], CAMERA, t,
                           np.zeros((0, 3)), BLIND, wall_at(NEAR_WALL))[0]
    assert not located.has_position and not located.blind_zone


def test_blind_zone_tall_box_on_the_wall_is_rejected():
    # Box bottom on the floor 0.6 m ahead, top 0.9 m up at the wall: the
    # height check at the wall rejects it.
    t = camera_to_arena(pitch_deg=30.0)
    box = box_around(np.array([[0.6, -0.2, 0.0], [0.6, 0.2, 0.9]]), t)
    located, _ = _blind(box, wall_at(0.6))
    assert located.has_position and located.blind_zone
    assert not located.valid
    assert located.reject_reason == REJECT_TOP_TOO_HIGH


def test_survivor_box_cut_off_by_image_top_is_rejected():
    # Legs of a person standing 0.3 m away: the box runs from the image top,
    # so the measured top (about 0.54 m) is only the visible part.
    t = camera_to_arena()
    legs = plane(0.3, (-0.1, 0.1), (0.2, 0.6))
    cut = Box(320.0, 240.0, 100.0, 480.0)                 # top at y = 0
    below = Box(320.0, 250.0, 100.0, 460.0)               # top at y = 20
    params = dataclasses.replace(PARAMS, survivor_top_edge_px=8.0)
    out = locate_frame([Detection('survivor', 0.6, cut),
                        Detection('survivor', 0.6, below)], CAMERA, t,
                       apply(invert(t), legs), params)
    assert out[0].has_position and not out[0].valid
    assert out[0].reject_reason == REJECT_TOP_CUT_OFF
    assert out[0].top_height_m < 0.6                      # passes the height
    assert out[1].valid
    (off,) = locate_frame([Detection('survivor', 0.6, cut)], CAMERA, t,
                          apply(invert(t), legs), PARAMS)  # 0: check off
    assert off.valid


def test_survivor_seen_through_a_gap_is_rejected():
    # A person 3 m away seen past a thin post 0.6 m away: the post is the
    # nearest cluster, so the height is measured at 0.6 m and passes; most
    # of the box's points are on the person, far behind.
    t = camera_to_arena()
    post = plane(0.6, (-0.02, 0.02), (0.0, 0.6), step=0.01)
    person = plane(3.0, (-0.25, 0.25), (0.0, 1.0))
    box = box_around(np.array([[3.0, -0.25, 0.0], [3.0, 0.25, 1.0]]), t)
    params = dataclasses.replace(PARAMS, survivor_near_min_share=0.35)
    cloud = np.vstack([post, person])
    (seen,) = locate_frame([Detection('survivor', 0.6, box)], CAMERA, t,
                           apply(invert(t), cloud), params)
    assert seen.has_position and seen.range_m == pytest.approx(0.6, abs=0.03)
    assert seen.top_height_m < 0.6
    assert not seen.valid and seen.reject_reason == REJECT_SEEN_THROUGH
    (off,) = locate_frame([Detection('survivor', 0.6, box)], CAMERA, t,
                          apply(invert(t), cloud), PARAMS)   # 0: check off
    assert off.valid
    # A print on a wall: the box's points are all at its range.
    print_box = box_around(np.array([[WALL_X, -0.1, 0.05],
                                     [WALL_X, 0.1, 0.35]]), t)
    (printed,) = locate_frame([Detection('survivor', 0.8, print_box)], CAMERA,
                              t, apply(invert(t), scene()), params)
    assert printed.valid


def test_survivor_box_above_the_wall_top_is_rejected():
    # A head over a 0.55 m wall 0.6 m away: the box reaches just into the
    # wall's top edge (so the wall is its nearest cluster) and its top is
    # under the 0.6 m limit, but its bottom is above 0.45 m. A print on the
    # wall is kept.
    t = camera_to_arena()
    wall = plane(0.6, (-0.4, 0.4), (0.0, 0.55))
    head = box_around(np.array([[0.6, -0.08, 0.5], [0.6, 0.08, 0.59]]), t)
    printed = box_around(np.array([[0.6, -0.1, 0.2], [0.6, 0.1, 0.45]]), t)
    params = dataclasses.replace(PARAMS, survivor_max_bottom_height_m=0.45)
    out = locate_frame([Detection('survivor', 0.6, head),
                        Detection('survivor', 0.8, printed)], CAMERA, t,
                       apply(invert(t), wall), params)
    assert out[0].has_position and out[0].top_height_m < 0.6
    assert not out[0].valid and out[0].reject_reason == REJECT_ABOVE_WALL
    assert out[1].valid
    (off,) = locate_frame([Detection('survivor', 0.6, head)], CAMERA, t,
                          apply(invert(t), wall), PARAMS)
    assert off.valid


def test_scene_box_seen_past_a_near_wall_is_rejected():
    """A far prop's box whose nearest cluster is a wall in front: rejected."""
    t = camera_to_arena()
    post = plane(0.6, (-0.02, 0.02), (0.0, 0.6), step=0.01)
    prop = plane(3.0, (-0.25, 0.25), (0.0, 1.0))
    box = box_around(np.array([[3.0, -0.25, 0.0], [3.0, 0.25, 1.0]]), t)
    cloud = apply(invert(t), np.vstack([post, prop]))
    params = dataclasses.replace(PARAMS, survivor_near_min_share=0.35,
                                 scene_class_prefix='vlm:')
    (seen,) = locate_frame([Detection('vlm:food:kitchen', 1.0, box)],
                           CAMERA, t, cloud, params)
    assert seen.has_position and not seen.valid
    assert seen.reject_reason == REJECT_SEEN_THROUGH
    (other,) = locate_frame([Detection('stairs', 1.0, box)], CAMERA, t,
                            cloud, params)
    assert other.valid
    near = box_around(np.array([[WALL_X, -0.1, 0.05],
                                [WALL_X, 0.1, 0.35]]), t)
    (kept,) = locate_frame([Detection('vlm:food:kitchen', 1.0, near)],
                           CAMERA, t, apply(invert(t), scene()), params)
    assert kept.valid


def test_decoded_qr_follows_the_qr_rules():
    # R12: 'qr:<text>' uses the rules of 'qr': placed by the blind-zone
    # fallback low on a wall, and never height-checked like a survivor.
    params = dataclasses.replace(BLIND, blind_zone_classes=frozenset(
        {'survivor', 'qr'}))
    t = camera_to_arena(pitch_deg=30.0)
    box = box_around(np.array([[NEAR_WALL, -0.06, 0.12],
                               [NEAR_WALL, 0.06, 0.24]]), t)
    det = Detection('qr:Please help me: now', 1.0, box)
    located = locate_frame([det], CAMERA, t, np.zeros((0, 3)), params,
                           wall_at(NEAR_WALL))[0]
    assert located.has_position and located.blind_zone and located.valid
    assert located.position[0] == pytest.approx(NEAR_WALL - 0.1, abs=0.02)
    assert math.isnan(located.top_height_m)
    assert located.detection.class_name == 'qr:Please help me: now'


# ------------------------------------------------------------ floor lines

LINE_PARAMS = dataclasses.replace(
    PARAMS, floor_line_classes=frozenset({'final_tape'}),
    floor_line_axis_tol_deg=15.0, floor_line_min_length_m=0.4,
    floor_line_max_range_m=4.0)


def _line_detection(a_arena, b_arena, t):
    """Build a final_tape rotated box through two arena points, as the detector."""
    uv, front = CAMERA.project(apply(invert(t), np.array([a_arena, b_arena])))
    assert front.all()
    (u0, v0), (u1, v1) = uv
    box = Box((u0 + u1) / 2, (v0 + v1) / 2, math.hypot(u1 - u0, v1 - v0), 6.0)
    return Detection('final_tape', 0.9, box, math.atan2(v1 - v0, u1 - u0))


def _locate_line(a, b, pitch_deg=20.0):
    t = camera_to_arena(pitch_deg=pitch_deg)
    det = _line_detection(a, b, t)
    return locate_frame([det], CAMERA, t, np.zeros((0, 3)), LINE_PARAMS)[0]


def test_floor_line_across_the_view_is_placed_at_its_midpoint():
    r = _locate_line((1.5, -0.5, 0.0), (1.5, 0.5, 0.0))
    assert r.valid and r.has_position and r.has_floor_position
    assert r.floor_position == pytest.approx((1.5, 0.0, 0.0), abs=0.01)
    assert r.position == r.floor_position
    assert r.range_m == pytest.approx(1.5, abs=0.01)


def test_floor_line_at_an_angle_to_the_view_follows_the_grid():
    r = _locate_line((1.0, 0.2, 0.0), (2.0, 0.2, 0.0))
    assert r.valid
    assert r.floor_position == pytest.approx((1.5, 0.2, 0.0), abs=0.01)


def test_floor_line_off_the_grid_axes_is_rejected():
    r = _locate_line((1.3, -0.5, 0.0), (1.7, 0.5, 0.0))
    assert not r.valid and r.reject_reason == 'line_off_axis'


def test_short_floor_line_is_rejected():
    r = _locate_line((1.5, -0.1, 0.0), (1.5, 0.1, 0.0))
    assert not r.valid and r.reject_reason == 'line_short'


def test_far_floor_line_is_rejected():
    r = _locate_line((5.0, -1.0, 0.0), (5.0, 1.0, 0.0), pitch_deg=5.0)
    assert not r.valid and r.reject_reason == 'line_far'


def test_line_above_the_horizon_is_not_on_the_floor():
    r = _locate_line((3.0, -0.5, 0.8), (3.0, 0.5, 0.8), pitch_deg=0.0)
    assert not r.valid and r.reject_reason == 'line_off_floor'
    assert not r.has_position


def test_floor_line_rule_needs_the_class():
    t = camera_to_arena(pitch_deg=20.0)
    det = _line_detection((1.5, -0.5, 0.0), (1.5, 0.5, 0.0), t)
    r = locate_frame([det], CAMERA, t, np.zeros((0, 3)), PARAMS)[0]
    assert not r.has_floor_position and r.valid


def test_red_line_on_an_object_is_rejected():
    """A red rim 0.2 m up (a trolley) has lidar points along its pixels."""
    t = camera_to_arena(pitch_deg=20.0)
    params = dataclasses.replace(LINE_PARAMS, floor_line_object_points=5)
    a, b = (1.0, -0.4, 0.2), (1.0, 0.4, 0.2)
    det = _line_detection(a, b, t)
    r = locate_frame([det], CAMERA, t, np.zeros((0, 3)), params)[0]
    assert r.valid                    # the image alone cannot tell
    rim = np.array([(1.0, y, z) for y in np.arange(-0.4, 0.41, 0.02)
                    for z in (0.18, 0.2, 0.22)])
    r = locate_frame([det], CAMERA, t, apply(invert(t), rim), params)[0]
    assert not r.valid and r.reject_reason == 'line_on_object'


def test_floor_line_with_only_floor_points_is_kept():
    t = camera_to_arena(pitch_deg=20.0)
    params = dataclasses.replace(LINE_PARAMS, floor_line_object_points=5)
    det = _line_detection((1.5, -0.5, 0.0), (1.5, 0.5, 0.0), t)
    floor = np.array([(x, y, 0.0) for x in np.arange(0.8, 3.0, 0.05)
                      for y in np.arange(-1.0, 1.0, 0.05)])
    wall_beyond = plane(3.0, (-1.0, 1.0), (0.0, 0.45))
    cloud = apply(invert(t), np.vstack([floor, wall_beyond]))
    r = locate_frame([det], CAMERA, t, cloud, params)[0]
    assert r.valid, r.reject_reason


def test_tape_under_a_wall_panel_is_kept():
    """Walk B, 245 s: the tape lies under the end wall's panel."""
    t = camera_to_arena(pitch_deg=20.0)
    params = dataclasses.replace(LINE_PARAMS, floor_line_wall_points=10)
    det = _line_detection((1.5, -0.5, 0.0), (1.5, 0.5, 0.0), t)
    for wall_x in (1.52, 1.3):        # on the line; 0.2 m before it
        wall = plane(wall_x, (-0.6, 0.6), (0.0, 0.55))
        r = locate_frame([det], CAMERA, t, apply(invert(t), wall), params)[0]
        assert r.valid, (wall_x, r.reject_reason)


def test_red_seen_over_a_wall_is_rejected():
    """Walk B, 94 s: red on a prop beyond the arena wall."""
    t = camera_to_arena(pitch_deg=20.0)
    params = dataclasses.replace(LINE_PARAMS, floor_line_wall_points=10)
    det = _line_detection((2.0, -0.5, 0.0), (2.0, 0.5, 0.0), t)
    wall = plane(1.0, (-0.6, 0.6), (0.0, 0.55))
    r = locate_frame([det], CAMERA, t, apply(invert(t), wall), params)[0]
    assert not r.valid and r.reject_reason == 'line_behind_wall'


def test_low_prop_before_the_tape_does_not_reject_it():
    t = camera_to_arena(pitch_deg=20.0)
    params = dataclasses.replace(LINE_PARAMS, floor_line_wall_points=10)
    det = _line_detection((1.5, -0.5, 0.0), (1.5, 0.5, 0.0), t)
    slots = np.array([(x, y, 0.12) for x in np.arange(0.8, 1.2, 0.02)
                      for y in np.arange(-0.4, 0.4, 0.02)])
    r = locate_frame([det], CAMERA, t, apply(invert(t), slots), params)[0]
    assert r.valid, r.reject_reason


def test_tape_across_an_opening_with_posts_is_kept():
    """Posts at the tape's ends and a wall 0.5 m beyond do not reject it."""
    t = camera_to_arena(pitch_deg=20.0)
    params = dataclasses.replace(LINE_PARAMS, floor_line_wall_points=10)
    det = _line_detection((1.5, -0.5, 0.0), (1.5, 0.5, 0.0), t)
    posts = np.vstack([plane(1.5, (y - 0.02, y + 0.02), (0.0, 0.55))
                       for y in (-0.5, 0.5)])
    beyond = plane(2.0, (-1.0, 1.0), (0.0, 0.55))
    r = locate_frame([det], CAMERA, t,
                     apply(invert(t), np.vstack([posts, beyond])), params)[0]
    assert r.valid, r.reject_reason


def test_wall_check_skipped_when_the_camera_is_close():
    """0.45 m from the line, the band between camera and gap is too thin."""
    t = camera_to_arena(height=0.35, pitch_deg=35.0)
    params = dataclasses.replace(LINE_PARAMS, floor_line_wall_points=10)
    det = _line_detection((0.45, -0.3, 0.0), (0.45, 0.3, 0.0), t)
    junk = plane(0.12, (-0.3, 0.3), (0.2, 0.5))      # 0.33 m before it
    r = locate_frame([det], CAMERA, t, apply(invert(t), junk), params)[0]
    assert r.valid, r.reject_reason
