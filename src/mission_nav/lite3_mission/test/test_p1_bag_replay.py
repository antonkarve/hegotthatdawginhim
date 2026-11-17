"""
P1 gate G1: SLAM on the lab_walk bag.

Replays the bag through mission_nav_bag.launch.py and samples TF
map -> base_link at 10 Hz of sim time from the first /map message to the end
of the replay. Pass: /map published and non-empty, TF available for more
than 95 % of samples. The bag is not in git: its path comes from
LITE3_LAB_WALK_BAG; without it the test is skipped, which does not pass the
gate. The final map is written as PGM + YAML to LITE3_P1_MAP_OUT for the
HUMAN map check.
"""

import os
import tempfile
import time
import unittest

from helpers import BAG_PRESENT, BAG_SKIP_REASON, bag_replay_description
from helpers import sim_time_probe
from launch.events.process import ProcessExited
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

MAP_OUT = os.environ.get(
    'LITE3_P1_MAP_OUT', os.path.join(tempfile.gettempdir(), 'lite3_p1_map'))
SAMPLE_PERIOD_S = 0.1          # sim time
MAX_TF_AGE_S = 0.5             # sim time
PASS_FRACTION = 0.95
WALL_TIMEOUT_S = 450.0


@pytest.mark.skipif(not BAG_PRESENT, reason=BAG_SKIP_REASON)
@pytest.mark.rostest
def generate_test_description():
    """Launch mission_nav with sim time and play the bag after a delay."""
    description, bag_play = bag_replay_description()
    return description, {'bag_play': bag_play}


def _save_map(grid: OccupancyGrid, base: str) -> None:
    """Write the map as a binary PGM and a map_server-style YAML."""
    w, h = grid.info.width, grid.info.height
    pixels = bytearray()
    for row in range(h - 1, -1, -1):          # PGM rows top to bottom
        for v in grid.data[row * w:(row + 1) * w]:
            pixels.append(205 if v < 0 else 254 - int(v * 254 / 100))
    with open(base + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode() + bytes(pixels))
    o = grid.info.origin.position
    with open(base + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(base)}.pgm\n'
                f'resolution: {grid.info.resolution}\n'
                f'origin: [{o.x}, {o.y}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


class TestBagReplay(unittest.TestCase):
    """Sample TF while the bag plays."""

    def test_map_and_tf_availability(self, proc_info, bag_play):
        """Map published; map -> base_link available > 95 % of the replay."""
        if not BAG_PRESENT:
            self.skipTest(BAG_SKIP_REASON)
        with sim_time_probe('p1_bag_probe') as node:
            self._run(node, proc_info, bag_play)

    def _run(self, node, proc_info, bag_play):
        buffer = Buffer()
        TransformListener(buffer, node)
        maps = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', maps.append, qos)

        samples = available = 0
        last_sample = None
        deadline = time.monotonic() + WALL_TIMEOUT_S
        bag_started = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            info = proc_info[bag_play] \
                if bag_play in proc_info.processes() else None
            bag_started = bag_started or info is not None
            if bag_started and isinstance(info, ProcessExited):
                break
            now = node.get_clock().now()
            if not maps or now.nanoseconds == 0:
                continue
            if last_sample is not None and \
                    (now - last_sample).nanoseconds < SAMPLE_PERIOD_S * 1e9:
                continue
            last_sample = now
            samples += 1
            try:
                tf = buffer.lookup_transform('map', 'base_link', Time())
                age = (now - Time.from_msg(tf.header.stamp)).nanoseconds
                if age * 1e-9 <= MAX_TF_AGE_S:
                    available += 1
            except TransformException:
                pass

        self.assertTrue(bag_started, 'bag play never started')
        self.assertTrue(maps, '/map was never published')
        grid = maps[-1]
        self.assertGreater(grid.info.width * grid.info.height, 0, 'empty map')
        _save_map(grid, MAP_OUT)
        fraction = available / samples if samples else 0.0
        print(f'G1: samples={samples} available={available} '
              f'fraction={fraction:.3f} map={grid.info.width}x'
              f'{grid.info.height} @ {grid.info.resolution:.3f} m '
              f'saved={MAP_OUT}.pgm', flush=True)
        self.assertGreater(samples, 0, 'no TF samples taken')
        self.assertGreater(fraction, PASS_FRACTION,
                           f'TF available for {fraction:.1%} of samples')
