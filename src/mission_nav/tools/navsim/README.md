# navsim: mission-level navigation research simulator

A ROS-free Python simulator for designing mission_nav's P3 logic: exploration objectives, room segmentation, room coverage, attention detours, stairs and curtain handling, and finishing. It is a research tool, not part of the robot software and not a colcon package.

Dependencies are those already on the dev machine and the NUC: numpy, scipy, OpenCV, matplotlib, Pillow.

## What is simulated

No IMU or lidar data. The layers are:

| Layer | Model |
|---|---|
| Arena (`arena.py`) | Random 13-17 x 9-12 m arena of 0.1 m walls: start zone and far zone split by a dividing wall crossed only by the stairs; rooms on a rough grid with 0.8-1.0 m doorways, some walls missing (open areas); rubble boxes; one curtain doorway in the start zone; one 1 x 1 m terrain cell; 2-3 survivors, 2 QR codes, 2 hazard signs, one room-type prop per room; Drone Launch Area in the far zone |
| Robot map (`world.Mapper`) | Occupancy grid (-1 / 0 / 100, 0.05 m) revealed by line of sight within 8 m, as a converged slam_toolbox map of the height slice would show it. Walls, stairs, curtain and rubble are obstacles. Mapping is paused on the stairs |
| Perception (`world.Perception`) | Front camera 90 deg / 4 m, side cameras 110 deg / 3 m, line of sight over walls. Per-frame detection probability 0.6. Hints (stairs 4 m, curtain 3 m, terrain 3 m, DLA 4 m) with 0.2 m noise; survivors reported after two sightings (rule 13); QR decoded within 1.2 m, otherwise an APPROACH request; room props and hazards go through a VLM queue of one with 3.5 s latency, 30 % "unsure" giving a SECOND_VIEW request; requests expire after 45 s |
| Planner (`world.Planner`) | Dijkstra on a 0.1 m grid of known free space inflated by 0.3 m |
| Controller (`mission.py`) | The logic under study (below) |
| Executor | 0.3 m/s, 0.15 m/s on terrain, 0.5 rad/s turns, 0.5 s steps; stairs crossing 25 s; curtain push at 0.15 m/s |

## Controller

Follows `SPEC_MISSION_NAV.md` 2.5-2.10 and `SPEC.md` 7.3. Priority each decision:

1. Accept an attention request if exploring, not on terrain, the detour (there and back plus 2 s dwell) is under 20 s and the total stays under 150 s.
2. Finish (drive to the DLA) if the DLA is known and time is short.
3. Turn on the spot in an uncovered room (if `room_turns`).
4. Next lidar frontier, by strategy: `nearest`, `utility` (frontier length against travel), `room_first` (finish the current room's turn and frontiers before leaving).
5. Camera coverage (if `visual_coverage`): go near the best 1.5 m tile of known cells the cameras have not yet seen within 3 m.
6. Remaining uncovered rooms.
7. Curtain portal (needed to reach the stairs or DLA, or once for its points), only with a fresh hint (< 1 s) at the line-up.
8. Stairs, once a hint near the stairs has been confirmed on approach.
9. Drive to the DLA.

Rooms come from `rooms.py` on the robot's own map; `wall_lines_aligned` by default.

## Running

```bash
cd src/mission_nav/tools/navsim
python3 run.py --out /tmp/navsim_results --seeds 20 --jobs 8
python3 -c "import arena as A, mission as M, viz; m = M.Mission(A.generate(4), M.Params(), 4, snapshot_every_s=6).run(); viz.save_gif(m, '/tmp/run.gif')"
```

## Limits (read before trusting numbers)

- The map is perfect (no SLAM drift, no misregistration, no dynamic obstacles); Nav2 behaviour (controller, recovery, costmap clearing) is not modelled.
- Arena geometry is axis-aligned in the world; the robot's real map frame follows its start heading, which only `rooms.py` alignment is tested against (rotated-map test).
- Perception is a geometric model with made-up rates; real detection ranges and VLM behaviour must replace them.
- Stairs and curtain behaviours are fixed-duration portals; their failure modes (aborts, drift, stuck curtain) are not modelled.
- Scores use the booklet table (TBC); the completion bonus and drone points are not included.
