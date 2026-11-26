"""
Stairs registry node (SPEC_MISSION_NAV.md section 5.3).

Keeps the cells that hold stairs: every KIND_STAIRS hint from perception
with at least stairs_min_confidence (stairs do not move, so a cell stays
once reported), plus, in lab runs, the configured lab_keepout_cells. It
publishes them, latched, as a flat [i0, j0, i1, j1, ...] list for
exploration (no goals or paths there), mission control and the locomotion
manager (the cell rule of the stairs gait), and as the keepout mask that
Nav2's KeepoutFilter reads, once the arena frame exists.
"""

import math
from typing import List, Optional

from lite3_mission_nav_common import contract_qos
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER_ARRAY, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from lite3_interfaces.msg import Hint, MissionState
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, Int32MultiArray
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

from lite3_mission.core.cells import load_cell_pitch
from lite3_mission.core.grid import Transform2D
from lite3_mission.core.evidence import SingleFeature
from lite3_mission.core.keepout import (
    build_mask, carve, cell_pairs, cells_pixels, footprint_pixels, Mask)
from lite3_mission.core.walked import LevelCrossings, WalkedCells
from lite3_mission.nodes.tf_util import lookup_2d


class StairsRegistryNode(Node):
    """Stores confirmed stairs; publishes markers and the keepout mask."""

    def __init__(self) -> None:
        super().__init__('stairs_registry')
        p = self._params = declare_typed(self, {
            'markers_topic': STRING,
            'keepout_mask_topic': STRING,
            'map_frame': STRING,
            'arena_frame': STRING,
            'footprint_frame': STRING,
            'arena_yaml_path': STRING,
            'keepout_margin_m': DOUBLE,
            'keepout_resolution_m': DOUBLE,
            'hints_topic': STRING,
            'stairs_cells_topic': STRING,
            'stairs_min_confidence': DOUBLE,
            'terrain_cells_topic': STRING,
            'terrain_min_confidence': DOUBLE,
            'terrain_ignore_walked': BOOL,
            'terrain_walked_radius_m': DOUBLE,
            'terrain_keepout': BOOL,
            'terrain_level_drop': BOOL,
            'terrain_level_radius_m': DOUBLE,
            'terrain_tilt_on_rad': DOUBLE,
            'terrain_body_half_m': DOUBLE,
            'imu_topic': STRING,
            'curtain_sides_topic': STRING,
            'curtain_min_confidence': DOUBLE,
            'curtain_single': BOOL,
            'stairs_single': BOOL,
            'keepout_carve_enabled': BOOL,
            'keepout_carve_half_length_m': DOUBLE,
            'keepout_carve_half_width_m': DOUBLE,
            'keepout_carve_margin_m': DOUBLE,
            'curtain_far_is_terrain': BOOL,
            'mission_state_topic': STRING,
            'final_boundary_topic': STRING,
            'final_boundary_min_confidence': DOUBLE,
            'lab_keepout_set': BOOL,
            'lab_keepout_cells': INTEGER_ARRAY,
            'arena_check_period_s': DOUBLE,
        })
        # Lab keepout cells are kept out of, never crossed: they go into the
        # mask only. Stairs cells from hints go into both.
        self._lab_cells = list(cell_pairs(p['lab_keepout_cells'])) \
            if p['lab_keepout_set'] else []
        self._cells = []
        self._terrain = []              # terrain cells, crossed by script
        self._curtains = []             # (near, far) cell pairs, sorted
        if self._lab_cells:
            self.get_logger().warn(
                f'lab keepout cells {self._lab_cells} set by hand: lab only '
                '(booklet v6.3, H and K.2)')
        if not p['arena_yaml_path']:
            raise ValueError('arena_yaml_path is empty (set by the launch)')
        self._pitch = load_cell_pitch(p['arena_yaml_path'])
        self._markers_pub = self.create_publisher(
            MarkerArray, p['markers_topic'], contract_qos.LATCHED)
        self._mask_pub = self.create_publisher(
            OccupancyGrid, p['keepout_mask_topic'], contract_qos.LATCHED)
        self._cells_pub = self.create_publisher(
            Int32MultiArray, p['stairs_cells_topic'], contract_qos.LATCHED)
        self._terrain_pub = self.create_publisher(
            Int32MultiArray, p['terrain_cells_topic'], contract_qos.LATCHED)
        self._curtain_pub = self.create_publisher(
            Int32MultiArray, p['curtain_sides_topic'], contract_qos.LATCHED)
        self._final_pub = self.create_publisher(
            Float64MultiArray, p['final_boundary_topic'],
            contract_qos.LATCHED)
        # Final boundary (tape): (side, near, far, x, y, confidence) of the
        # most confident side seen, with the newest position for that side.
        self._final = None
        self._markers_pub.publish(MarkerArray())
        # An empty mask at once, so the KeepoutFilter has one and stays quiet.
        self._publish(build_mask([], 1.0, 0.0, Transform2D(),
                                 p['keepout_resolution_m']))
        self._publish_cells()
        self._mask_cells = []           # cells in the mask last published
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._hints_sub = self.create_subscription(
            Hint, p['hints_topic'], self._on_hint, contract_qos.HINTS)
        self._last_cell = None          # the robot's cell at the last check
        # Cells walked in the ordinary gait are not terrain (run9).
        self._walked = WalkedCells(self._pitch, p['terrain_walked_radius_m'])
        self._ordinary_gait = False     # Nav2 drives, ordinary gait
        # Tilt decides what is a tile (run10, run11): a terrain cell whose
        # middle is passed level is dropped again.
        self._level = LevelCrossings(self._pitch, p['terrain_level_radius_m'],
                                     p['terrain_tilt_on_rad'],
                                     p['terrain_body_half_m'])
        # Largest tilts since the last check: nose up, nose down, roll.
        self._tilts = [0.0, 0.0, 0.0]
        self._imu_sub = self.create_subscription(
            Imu, p['imu_topic'], self._on_imu, qos_profile_sensor_data)
        self._walked_logged = set()     # refused hints, logged once a cell
        self._pushing = False           # mission state PUSHING_CURTAIN
        self._ignored_side = None       # logged once per push
        self._on_stairs = False         # mission state ON_STAIRS
        self._curtain_single: SingleFeature = SingleFeature()
        self._stairs_single: SingleFeature = SingleFeature()
        # Keepout pixels left out under the robot (a cell closed while the
        # robot's body reached into it), until the robot is clear of them.
        self._full_mask: Optional[Mask] = None
        self._carve = None              # bool array on _full_mask's grid
        self._carve_before: List = []   # cells closed before the carve
        self._state_sub = self.create_subscription(
            MissionState, p['mission_state_topic'], self._on_state,
            contract_qos.MISSION_STATE)
        self._timer = self.create_timer(
            p['arena_check_period_s'], self._on_timer)
        self.get_logger().info('stairs_registry started')

    def _on_hint(self, msg: Hint) -> None:
        p = self._params
        cell = (msg.near_cell_x, msg.near_cell_y)
        far = (msg.far_cell_x, msg.far_cell_y)
        if msg.kind == Hint.KIND_FINAL_BOUNDARY:
            self._on_final_boundary(msg, cell, far)
            return
        # Slots are crossed as terrain (docs/SPEC.md 7.3, 2026-11-25).
        if msg.kind in (Hint.KIND_UNEVEN_TERRAIN, Hint.KIND_SLOTS):
            if msg.confidence >= p['terrain_min_confidence'] and \
                    far == cell and cell not in self._terrain and \
                    cell not in self._cells:
                if p['terrain_ignore_walked'] and cell in self._walked:
                    if cell not in self._walked_logged:
                        self._walked_logged.add(cell)
                        self.get_logger().warn(
                            f'terrain hint {msg.hint_id} for cell {cell} '
                            f'(confidence {msg.confidence:.2f}) ignored: '
                            'the start cell' if cell == self._walked.start
                            else f'terrain hint {msg.hint_id} for cell '
                            f'{cell} (confidence {msg.confidence:.2f}) '
                            'ignored: walked in the ordinary gait')
                    return
                if p['terrain_keepout'] and self._robot_cell() == cell:
                    # Closing the cell now would shut the robot in (Nav2
                    # cannot plan out of its own keepout). The hint comes
                    # again; it is taken once the robot has left the cell.
                    self.get_logger().warn(
                        f'terrain hint for cell {cell}, where the robot '
                        'stands: not closed yet', throttle_duration_sec=5.0)
                    return
                self._terrain.append(cell)
                self.get_logger().info(
                    f'terrain in cell {cell} (hint {msg.hint_id}, '
                    f'confidence {msg.confidence:.2f})')
                self._publish_cells()
            return
        if msg.kind == Hint.KIND_CURTAIN:
            side = tuple(sorted([cell, far]))
            if msg.confidence < p['curtain_min_confidence'] or \
                    abs(far[0] - cell[0]) + abs(far[1] - cell[1]) != 1:
                return
            if not p['curtain_single'] and side in self._curtains:
                return
            if p['curtain_single']:
                # One curtain in the course (owner, 2026-11-25): the side
                # with the most evidence. During a push the pushed side is
                # kept, so that the crossing is still recognised.
                changed, prev = self._curtain_single.add(
                    side, msg.confidence, frozen=self._pushing)
                if not changed:
                    if self._pushing and side != self._ignored_side and \
                            side != self._curtain_single.kept:
                        self._ignored_side = side
                        self.get_logger().info(
                            f'curtain hint {msg.hint_id} for {side} not '
                            f'taken during the push through {prev}')
                    return
                self._curtains = [side]
                self.get_logger().info(
                    f'curtain between cells {side[0]} and {side[1]} (hint '
                    f'{msg.hint_id}, confidence {msg.confidence:.2f}'
                    + (f'; replaces {prev}, evidence '
                       f'{self._curtain_single.evidence[side]:.1f} against '
                       f'{self._curtain_single.evidence[prev]:.1f})'
                       if prev is not None else ')'))
            else:
                self._curtains.append(side)
                self.get_logger().info(
                    f'curtain between cells {side[0]} and {side[1]} (hint '
                    f'{msg.hint_id}, confidence {msg.confidence:.2f})')
            self._publish_cells()
            return
        if msg.kind != Hint.KIND_STAIRS or \
                msg.confidence < p['stairs_min_confidence']:
            return
        if far != cell:
            return
        if p['stairs_single']:
            # One staircase (owner, 2026-11-25): the cell with the most
            # evidence; kept while the robot is on the stairs.
            changed, prev = self._stairs_single.add(
                cell, msg.confidence, frozen=self._on_stairs)
            if not changed:
                return
            self._cells = [cell]
            self.get_logger().info(
                f'stairs in cell {cell} (hint {msg.hint_id}, confidence '
                f'{msg.confidence:.2f}'
                + (f'; replaces {prev}, evidence '
                   f'{self._stairs_single.evidence[cell]:.1f} against '
                   f'{self._stairs_single.evidence[prev]:.1f})'
                   if prev is not None else ')'))
            self._publish_cells()
            return
        if cell in self._cells:
            return
        self._cells.append(cell)
        self.get_logger().info(
            f'stairs in cell {cell} (hint {msg.hint_id}, confidence '
            f'{msg.confidence:.2f})')
        self._publish_cells()

    def _on_final_boundary(self, msg: Hint, near, far) -> None:
        """
        Keep the final boundary: the red tape across the final cell's opening.

        Stored whatever its age, since the tape does not move (docs/SPEC.md
        7.3). The side with the highest confidence seen wins; its position
        follows the newest hint for it (nearer views measure it better).
        """
        p = self._params
        if msg.confidence < p['final_boundary_min_confidence'] or \
                abs(far[0] - near[0]) + abs(far[1] - near[1]) != 1:
            return
        side = (near, far)
        old = self._final
        if old is not None and old[0] != side and msg.confidence <= old[5]:
            return
        conf = msg.confidence if old is None or old[0] != side else \
            max(msg.confidence, old[5])
        self._final = (side, near, far, msg.position.x, msg.position.y, conf)
        if old is None or old[0] != side:
            self.get_logger().info(
                f'final boundary: final cell {near}, opening towards {far}, '
                f'tape at ({msg.position.x:.2f}, {msg.position.y:.2f}) '
                f'(hint {msg.hint_id}, confidence {msg.confidence:.2f})')
        out = Float64MultiArray()
        out.data = [float(near[0]), float(near[1]), float(far[0]),
                    float(far[1]), float(msg.position.x),
                    float(msg.position.y)]
        self._final_pub.publish(out)

    def _on_state(self, msg: MissionState) -> None:
        self._pushing = msg.state == MissionState.STATE_PUSHING_CURTAIN
        self._on_stairs = msg.state == MissionState.STATE_ON_STAIRS
        self._ordinary_gait = msg.state in (
            MissionState.STATE_EXPLORING, MissionState.STATE_APPROACHING,
            MissionState.STATE_FINISHING)
        if not self._pushing:
            self._ignored_side = None

    def _robot_cell(self):
        """Return the arena cell the robot stands in, or None."""
        p = self._params
        tf = lookup_2d(self._tf_buffer, p['arena_frame'],
                       p['footprint_frame'])
        if tf is None:
            return None
        return (int(math.floor(tf.x / self._pitch + 0.5)),
                int(math.floor(tf.y / self._pitch + 0.5)))

    def _publish_cells(self) -> None:
        msg = Int32MultiArray()
        msg.data = [int(v) for c in self._cells for v in c]
        self._cells_pub.publish(msg)
        msg = Int32MultiArray()
        msg.data = [int(v) for c in self._terrain for v in c]
        self._terrain_pub.publish(msg)
        msg = Int32MultiArray()
        msg.data = [int(v) for side in self._curtains for c in side
                    for v in c]
        self._curtain_pub.publish(msg)

    def _note_curtain_passed(self) -> None:
        """
        Take the cell behind a curtain as terrain once the robot is in it.

        Owner, 2026-11-25: "assume there is a terrain cell behind the
        curtain when passing through it". Only when the robot crosses a
        reported curtain side during the push (PUSHING_CURTAIN), not when
        the curtain is reported: a false curtain hint on a wall must not
        close the cell behind it (integrated simulation, 2026-11-25).
        """
        cell = self._robot_cell()
        if cell is None:
            return
        prev, self._last_cell = self._last_cell, cell
        if not self._params['curtain_far_is_terrain'] or prev is None or \
                prev == cell or not self._pushing:
            return
        if tuple(sorted([prev, cell])) in self._curtains and \
                cell not in self._terrain and cell not in self._cells:
            self._terrain.append(cell)
            self.get_logger().info(
                f'through the curtain: cell {cell} taken as terrain')
            self._publish_cells()

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if abs(n - 1.0) > 0.05:
            return                      # not an orientation (IMU glitch)
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                          1 - 2 * (q.x * q.x + q.y * q.y))
        # Negative pitch is nose up (checked on run69, 2026-11-27).
        t = self._tilts
        t[0], t[1], t[2] = max(t[0], -pitch), max(t[1], pitch), \
            max(t[2], abs(roll))

    def _note_level(self) -> None:
        """Drop a terrain cell the robot has just crossed level."""
        p = self._params
        tf = lookup_2d(self._tf_buffer, p['arena_frame'],
                       p['footprint_frame'])
        if tf is None:
            return
        tilts, self._tilts = self._tilts, [0.0, 0.0, 0.0]
        left = self._level.note(tf.x, tf.y, tf.yaw, *tilts)
        if left is None or not p['terrain_level_drop'] or \
                left not in self._terrain or not self._level.level(left):
            return
        self._terrain.remove(left)
        self._walked.add(left)
        self.get_logger().warn(
            f'terrain cell {left} crossed level (the body never raised '
            f'{math.degrees(p["terrain_tilt_on_rad"]):.0f} deg on it): '
            'not terrain, dropped; hints for it are ignored')
        self._publish_cells()

    def _note_walked(self) -> None:
        """Record the cell the robot walks in the ordinary gait."""
        p = self._params
        if not self._ordinary_gait:
            return
        tf = lookup_2d(self._tf_buffer, p['arena_frame'],
                       p['footprint_frame'])
        if tf is None:
            return
        here = (int(math.floor(tf.x / self._pitch + 0.5)),
                int(math.floor(tf.y / self._pitch + 0.5)))
        if here in self._terrain or here in self._cells or \
                self._level.tilted(here):
            # Known terrain or stairs, or a cell the robot tilted in (the
            # terrain gait may still be on there): not flat floor.
            return
        cell = self._walked.note(tf.x, tf.y, True)
        if cell is not None:
            self.get_logger().info(
                f'cell {cell} walked in the ordinary gait: terrain hints '
                'for it are ignored from now on')

    def _on_timer(self) -> None:
        p = self._params
        self._note_level()
        self._note_walked()
        self._note_curtain_passed()
        # Terrain cells are closed to Nav2 only with terrain_keepout; else
        # Nav2 drives through them and mission control sets the gait.
        cells = self._lab_cells + self._cells + \
            (self._terrain if p['terrain_keepout'] else [])
        if cells == self._mask_cells:
            self._check_carve()
            return
        tf = lookup_2d(self._tf_buffer, p['map_frame'], p['arena_frame'])
        if tf is None:
            return
        # map -> arena is static for the whole run.
        before = self._carve_before if self._carve is not None \
            else self._mask_cells
        self._mask_cells = cells
        mask = build_mask(cells, self._pitch, p['keepout_margin_m'],
                          tf, p['keepout_resolution_m'])
        self._full_mask = mask
        self._carve = None
        region = self._carve_region(mask, cells, before, tf)
        if region is not None:
            self._carve = region
            self._carve_before = list(before)
            self._publish(carve(mask, region))
            self.get_logger().warn(
                f'keepout mask published: cells {cells}; {int(region.sum())} '
                'px under the robot left out until it is clear of them')
            return
        self._publish(mask)
        self.get_logger().info(
            f'keepout mask published: cells {cells}, margin '
            f"{p['keepout_margin_m']} m, {mask.width} x {mask.height} px")

    def _robot_in_map(self):
        p = self._params
        return lookup_2d(self._tf_buffer, p['map_frame'],
                         p['footprint_frame'])

    def _carve_region(self, mask: Mask, cells, before, tf):
        """
        Pixels of newly closed cells under the robot, or None.

        Run2 of 25 Nov: a terrain cell was closed with the robot's body 3 cm
        inside its keepout; Nav2 then took every move for a collision for
        58 s. Cells closed before (the robot entered them on purpose) are
        not left out.
        """
        p = self._params
        new = [c for c in cells if c not in before]
        if not p['keepout_carve_enabled'] or not new:
            return None
        pose = self._robot_in_map()
        if pose is None:
            return None
        under = footprint_pixels(mask, pose, p['keepout_carve_half_length_m'],
                                 p['keepout_carve_half_width_m'],
                                 p['keepout_carve_margin_m'])
        region = under & cells_pixels(mask, new, self._pitch,
                                      p['keepout_margin_m'], tf)
        if before:
            region &= ~cells_pixels(mask, before, self._pitch,
                                    p['keepout_margin_m'], tf)
        return region if region.any() else None

    def _check_carve(self) -> None:
        """Publish the full mask once the robot is clear of the carve."""
        if self._carve is None or self._full_mask is None:
            return
        p = self._params
        pose = self._robot_in_map()
        if pose is None:
            return
        under = footprint_pixels(
            self._full_mask, pose, p['keepout_carve_half_length_m'],
            p['keepout_carve_half_width_m'], p['keepout_carve_margin_m'])
        if (under & self._carve).any():
            return
        self._carve = None
        self._publish(self._full_mask)
        self.get_logger().info('robot clear of the keepout: full mask '
                               f'published (cells {self._mask_cells})')

    def _publish(self, mask: Mask) -> None:
        msg = OccupancyGrid()
        msg.header.frame_id = self._params['map_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = mask.resolution
        msg.info.width = mask.width
        msg.info.height = mask.height
        msg.info.origin.position.x = mask.origin_x
        msg.info.origin.position.y = mask.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = mask.data
        self._mask_pub.publish(msg)


def main(args=None) -> None:
    """Run the stairs registry node."""
    run(StairsRegistryNode, args)


if __name__ == '__main__':
    main()
