"""
Contingency simulations (overnight plan L3; not collected by pytest).

Helpers for the closed-loop runs in which the operator interrupts: the
robot sat down by the remote (/sim/freeze), or driven by the remote
during MANUAL (/sim/remote). The checks after the run are those of the
exploration simulations (sim_checks.run_and_check): every required cell
passed, no collision, never outside the layout, the final cell found.
"""

from collections import deque
from typing import Dict, List, Optional, Tuple

import arenas
from geometry_msgs.msg import Pose, PoseArray
from lite3_interfaces.msg import MissionState
from lite3_mission.core.cells import side_between, sides_of, side_cells
from lite3_mission.core.grid import GridThresholds
from sim_checks import CLEARANCE_M, CP
from sim_helpers import PITCH, SimRecord, cell_of
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
import rclpy

Cell = Tuple[int, int]


class ContingencyRecord(SimRecord):
    """SimRecord with the operator's inputs: remote, freeze, manual."""

    def __init__(self) -> None:
        super().__init__()
        n = self.node
        self.freeze_pub = n.create_publisher(Bool, '/sim/freeze', 10)
        self.remote_pub = n.create_publisher(PoseArray, '/sim/remote', 10)
        self.manual_client = n.create_client(Trigger, '/mission_nav/manual')

    def call(self, client, what: str) -> None:
        """Call a Trigger service; fail unless it succeeds."""
        assert client.wait_for_service(timeout_sec=5.0), what
        fut = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.0)
        assert fut.result() is not None and fut.result().success, \
            f'{what}: {fut.result()}'

    def freeze(self, on: bool) -> None:
        """Sit the robot down (remote stand/sit) or stand it up again."""
        for _ in range(3):
            self.freeze_pub.publish(Bool(data=on))
            self.spin(0.1)

    def drive(self, points: List[Tuple[float, float]]) -> None:
        """Have the remote drive through world points."""
        msg = PoseArray()
        msg.header.frame_id = 'world'
        for x, y in points:
            p = Pose()
            p.position.x, p.position.y = x, y
            msg.poses.append(p)
        for _ in range(3):
            self.remote_pub.publish(msg)
            self.spin(0.1)

    def cell(self) -> Optional[Cell]:
        """Cell the robot stands in (true pose)."""
        return cell_of(*self.poses[-1]) if self.poses else None

    def wait_state(self, state: int, limit_s: float = 10.0) -> None:
        """Wait until the last mission state is the one given."""
        self.wait_for(lambda: self.states and self.states[-1][1] == state,
                      limit_s, f'state {state}')

    def resume(self) -> float:
        """Start again (rr go) and wait until exploring; return the time."""
        t = self.start()
        self.wait_state(MissionState.STATE_EXPLORING)
        return t


def remote_route(spec: arenas.ArenaSpec, start: Cell,
                 avoid: Dict[Cell, float], passed: set,
                 min_cells: int = 3) -> List[Cell]:
    """
    Cells from start to a cell not yet passed, through open sides.

    Cells with a prop are not driven through. The target is the farthest
    cell not yet passed, at least min_cells steps away if there is one.
    """
    walls = spec.walls()
    prev: Dict[Cell, Optional[Cell]] = {start: None}
    dist = {start: 0}
    q = deque([start])
    while q:
        c = q.popleft()
        for side in sides_of(c):
            a, b = side_cells(side)
            nxt = b if a == c else a
            if nxt not in spec.cells or nxt in prev or side in walls or \
                    nxt in avoid:
                continue
            prev[nxt] = c
            dist[nxt] = dist[c] + 1
            q.append(nxt)
    targets = [c for c in prev if c not in passed]
    assert targets, f'no cell left to drive to from {start}'
    far = [c for c in targets if dist[c] >= min_cells] or targets
    target = max(far, key=lambda c: (dist[c], c))
    route = [target]
    while prev[route[-1]] is not None:
        route.append(prev[route[-1]])
    route.reverse()
    for a, b in zip(route, route[1:]):
        assert side_between(a, b) not in walls
    return route


def centres(route: List[Cell]) -> List[Tuple[float, float]]:
    """Return the world point at the middle of each cell; arena = world."""
    return [(i * PITCH, j * PITCH) for i, j in route]


def check_run(test, rec: ContingencyRecord, spec: arenas.ArenaSpec,
              t_end: Optional[float], name: str) -> None:
    """Assert what the exploration simulations assert after a run."""
    summary = (f'passed {sorted(rec.passed)}, collisions {rec.collisions} '
               f'at {rec.collision_poses}, final {rec.final_cell}')
    print(f'{name}: {summary}')
    test.assertIsNotNone(t_end, f'not finished; {summary}')
    required = arenas.required_cells(spec, CP, CLEARANCE_M, GridThresholds())
    test.assertEqual(set(required) - rec.passed, set(), summary)
    test.assertEqual(rec.collisions, 0, summary)
    visited = {cell_of(x, y) for x, y in rec.poses}
    test.assertEqual(visited - set(spec.cells), set(), 'robot left the layout')
    test.assertEqual(rec.final_cell, spec.final_cell(), summary)
