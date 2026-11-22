"""Tests for test/sim_props.py and the props in gz_world.py."""

import math
import os

import arenas
import gz_world
import numpy as np
import pytest
import sim_props
from world3d import HeightWorld, LAB_FLOORS

HERE = os.path.dirname(os.path.abspath(__file__))
LAB_PROPS = os.path.join(HERE, 'props', 'arena_lab.yaml')
REAL_MAP = os.path.join(HERE, 'maps', 'arena_lab_real.yaml')


def _lab(props):
    grid = arenas.render(arenas.arena_lab())
    sim_props.mark_objects(grid, props.boxes)
    return grid, HeightWorld(grid, LAB_FLOORS, boxes=props.boxes)


def test_load_lab_props_and_textures_exist():
    props = sim_props.load(LAB_PROPS)
    assert {p.name for p in props.prints} >= {'survivor_a', 'qr_a',
                                              'survivor_b', 'qr_b'}
    assert {b.name for b in props.boxes} == {'medical_kit', 'water'}
    for item in props.prints + props.boxes:
        assert os.path.isfile(item.texture), item.texture
    kit = next(b for b in props.boxes if b.name == 'medical_kit')
    assert (kit.cx, kit.cy) == pytest.approx((1.02 + 0.32, 2.04 - 0.32))


def test_bad_side_rejected(tmp_path):
    f = tmp_path / 'p.yaml'
    f.write_text('prints:\n  - {name: a, cell: [0, 0], side: up, z: 0.3, '
                 'size: [0.1, 0.1], texture: a.png}\n')
    with pytest.raises(ValueError):
        sim_props.load(str(f))


def test_objects_are_obstacles_with_height():
    props = sim_props.load(LAB_PROPS)
    grid, world = _lab(props)
    kit = next(b for b in props.boxes if b.name == 'medical_kit')
    r, c = grid.to_pixel(kit.cx, kit.cy)
    assert grid.data[r, c] == sim_props.OCC
    assert world.box_mask[r, c]
    assert world.height(np.array([kit.cx]), np.array([kit.cy]))[0] == \
        pytest.approx(kit.sz)
    # The cell centre stays free.
    r, c = grid.to_pixel(1.02, 2.04)
    assert grid.data[r, c] != sim_props.OCC


def test_prints_on_wall_faces_facing_the_cell():
    props = sim_props.load(LAB_PROPS)
    _, world = _lab(props)
    placed = {pp.spec.name: pp for pp in
              sim_props.place_prints(world, props.prints)}
    b = placed['survivor_b']                 # +y wall of (1, 2), y = 2.55
    assert b.x == pytest.approx(1.02)
    assert 2.45 < b.y < 2.55
    assert math.cos(b.yaw) == pytest.approx(0.0, abs=1e-9)
    assert math.sin(b.yaw) == pytest.approx(-1.0)     # faces -y, the cell
    # The sheet is in front of the wall, not inside it.
    front = b.y - sim_props.SHEET_THICKNESS_M / 2
    assert world.height(np.array([b.x]), np.array([front - 0.001]))[0] == 0
    q = placed['qr_b']                        # +x wall of (1, 2)
    assert 1.45 < q.x < 1.53 and q.y == pytest.approx(2.04)
    assert math.cos(q.yaw) == pytest.approx(-1.0)


def test_offset_is_to_the_viewers_right():
    props = sim_props.load(LAB_PROPS)
    _, world = _lab(props)
    placed = {pp.spec.name: pp for pp in
              sim_props.place_prints(world, props.prints)}
    # Facing the +y wall of (0, 1), right is +x: offset -0.12 is at -x.
    assert placed['survivor_a'].x == pytest.approx(-0.12)
    assert placed['qr_a'].x == pytest.approx(0.12)


def test_room_props_are_not_taken_for_the_wall():
    # Real lab map: (0, 1) has clutter near its -x wall; a print there must
    # still land near the wall line, not on the clutter.
    grid = arenas.from_map_yaml(REAL_MAP)
    world = HeightWorld(grid, {})
    p = sim_props.Print('t', (0, 1), '-x', 0.0, 0.3, (0.2, 0.4), 'x.png')
    pp = sim_props.place_prints(world, [p])[0]
    assert pp.x < -(1.02 / 2 - sim_props.WALL_SLACK_M)


def test_missing_wall_raises():
    props = sim_props.load(LAB_PROPS)
    _, world = _lab(props)
    # The -x side of (0, 2) is the opening.
    p = sim_props.Print('t', (0, 2), '-x', 0.0, 0.3, (0.2, 0.2), 'x.png')
    with pytest.raises(ValueError):
        sim_props.place_prints(world, [p])


def test_world_with_props(tmp_path):
    env = {'FAKE_ROBOT_3D': 'lab', 'FAKE_ROBOT_PROPS': LAB_PROPS}
    world = gz_world.world_from_env('arena_lab', env)
    assert world.box_mask.any()
    sdf = gz_world.write_world(str(tmp_path), world, camera=True,
                               props=gz_world.props_from_env(env))
    text = open(sdf).read()
    for name in ('print_survivor_a', 'print_qr_b', 'object_medical_kit',
                 'object_water'):
        assert f'<model name="{name}">' in text
    assert text.count('<albedo_map>') == 7
    # Boxes are models, not part of the meshes: no vertex inside the kit.
    kit = next(b for b in gz_world.props_from_env(env).boxes
               if b.name == 'medical_kit')
    for mesh in ('walls.obj', 'features.obj'):
        v = np.array([[float(t) for t in ln.split()[1:]] for ln in
                      open(tmp_path / mesh) if ln.startswith('v ')])
        inside = (np.abs(v[:, 0] - kit.cx) < kit.sx / 2 - 0.03) & \
            (np.abs(v[:, 1] - kit.cy) < kit.sy / 2 - 0.03)
        assert not inside.any(), mesh


def test_gz_env_software_by_default():
    env = gz_world.gz_env('/p', 'part', gpu=False)
    assert env['LIBGL_ALWAYS_SOFTWARE'] == '1'
    assert 'MESA_GL_VERSION_OVERRIDE' not in env
    assert gz_world.gz_env('/p', 'part', gpu=True)[
        'MESA_GL_VERSION_OVERRIDE'] == '4.5'
