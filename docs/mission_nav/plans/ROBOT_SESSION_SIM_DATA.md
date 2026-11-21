# Robot session: data for weekend simulation (plus P2 G3/G4)

> **Superseded (2026-11-21).** Parts M and B were recorded on 2026-11-20 (`~/bags/sim_data_20261120/`). Parts A and C, and the P2 G3 re-run, are now steps 3.1-3.3 of `ROBOT_SESSION_AUTONOMOUS.md`. Current state: `HISTORY_MISSION_NAV.md`, entry "STATUS and handover" (2026-11-21).

Written for the owner at the robot. Goal: record what the agent needs to make the closed-loop simulation behave like the real robot and arena, so mission_nav can be tested and tuned over the weekend without the robot. Machines, transfer and workspace as in `ROBOT_SESSION_P1G3_P2G3.md`: Group 9 computer `user@192.168.10.79`, domain 9, files via VC 9A; never touch the System Computer.

## What the simulation needs, and why

| # | Data | Used for | How |
|---|---|---|---|
| A | 30 s standing on the mock arena start pose, full lidar | How SLAM and the height slice see low arena walls; wall offsets; the map edge (all three caused simulation failures) | `sim_data_session.py`, part A |
| B | You drive through every cell with the remote, full lidar | Offline replay of SLAM, the wall model, opening detection and goal choice on a real arena; odometry drift while walking | part B |
| C | Our velocity commands on open floor: forward, turns, an arc, at 0.1 m/s and 0.4 rad/s, in the normal gait and the lab AI gait | Delay, achieved speed, turn rate and stopping distance for the fake robot | part C (needs P2 G3 passed) |
| M | Robot length and width with legs; wall height and thickness; arena layout; opening width | Footprint for Nav2 and the goal clearance (0.57 x 0.36 m roughly, owner; confirm with legs at stance); a synthetic copy of the mock arena | part M (typed answers), plus photos |
| — | P2 G3 and G4 results | Gate P2; the stop path must be checked before part C | `p2_g3_session.py --floor` |

Priority if time is short: P2 G3, then B, M, A, then C. B is the most valuable single recording.

## Bring

Vendor remote, tape measure, phone (photos of the mock arena from above, and of the robot beside a tape), laptop on RI_network. Build the mock arena first, as close to the competition arena as you can: at least 3 x 3 cells of 1.02 m, walls about 0.56 m, one 1 m opening in the outer wall, start pose and forward direction marked; at least one raised tile (10-15 cm), ideally also as the start cell in a second run; the 10-15 cm gaps between wall sections as they will be; ideally one grid position left out and one prop in a cell.

## Step 1. Two archives (dev laptop, agent prepares them)

- `lite3_session_8f1aaa0.tar.gz`: the P2 G3 code (already in `~/robot_transfer/`), into `~/mn_ws`.
- `lite3_session_<P3 commit>.tar.gz`: this session's tools and the P3 code, into `~/mn_ws_p3`. It also holds `src/lite3_bringup` (the launch reads its `arena.yaml`) and perception's contract samples (read only, for later practice runs).

Copy both as before (laptop → VC 9A → Group 9 computer).

## Step 2. P2 G3 and G4 (`~/mn_ws`, commit `8f1aaa0`)

As in `ROBOT_SESSION_P1G3_P2G3.md` Steps 2 and 4 (floor mode), then G4 per `PLAN_P2_MISSION_NAV.md`. Tell the agent the results before part C, or at least confirm that the lock and the watchdog stopped the robot.

## Step 3. Build the P3 archive (`~/mn_ws_p3`)

```bash
mkdir -p ~/mn_ws_p3 && cd ~/mn_ws_p3
tar xzf ~/lite3_session_<P3 commit>.tar.gz
cat SESSION_COMMIT
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_bringup lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common transfer_interfaces
source install/setup.bash
export S=~/sim_data_$(date +%Y%m%d)
python3 src/mission_nav/tools/session_checks.py --out $S/checks
```

- Stop on any FAIL, as before.
- The new line `Nav2 for the autonomous run` may say WARN (missing). The data session does not need Nav2. The autonomous run (`ROBOT_SESSION_AUTONOMOUS.md`) does, and installing it needs `sudo apt` and internet: tell the agent.
- If the build fails on Nav2 packages, send the first error; do not install anything.

## Step 4. The data session (guided)

```bash
python3 src/mission_nav/tools/sim_data_session.py --out $S --parts MABC
```

(`--parts` picks parts and their order, e.g. `--parts B` alone.) The script asks before every step and logs everything with wall time in `$S/events.csv`.

| Part | Script does | You do |
|---|---|---|
| M | Asks for measurements | Type: robot length and width incl. legs standing, wall height and thickness, gaps between wall sections, raised terrain tiles (cells, heights; is the start raised?), arena layout (cells as i,j with the start (0,0), +i forward, +j left; final cell; interior walls; props) or a photo file name, opening width |
| A | Records 30 s (`A_static`) | Robot on the start pose facing forward; leave the arena |
| B | Records until you press Enter (`B_walk`) | `lite3_manual`; drive slowly with the remote through every cell, near each centre, 2 s pause per cell; step up onto and down off every raised tile (2 s on top); into the final cell facing the opening (do not leave); back to the start. About 4 min. Then type the order of cells |
| C | Three safety questions; records (`C_response`); launches mission_nav with robot output (no SLAM, no Nav2); checks the robot link; normal gait: five moves of 4 s (forward 0.1 m/s, turn left 0.4 rad/s, turn right, forward 0.05 m/s, arc 0.1 m/s with 0.2 rad/s); asks if AI is unlocked; if yes, relaunches with the lab AI gait, enters AI, the same five moves, exits AI | `lite3_auto` when asked; before every move confirm 1.5 m clear all round (reposition with the remote); answer the questions; `lite3_manual` at the end |

Ctrl-C at any point stops teleop, sets the lock and stops the launch. The remote stays your E-stop.

Bags are zstd-compressed. A and B hold the full lidar (about 1-2 GB for B). Check free space first with `df -h ~` (16 GB were free on 18 Nov).

## Step 5. Copy back

```bash
cd ~ && tar czf sim_data_$(date +%Y%m%d).tar.gz sim_data_$(date +%Y%m%d)
scp sim_data_*.tar.gz user@192.168.10.109:~/         # then VC 9A -> laptop
```

On the laptop, put it in `~/bags/` and tell the agent. Add the photos (arena from above, robot beside a tape) to the same folder.

## If there is time afterwards

The autonomous lab run, `ROBOT_SESSION_AUTONOMOUS.md`, from `~/mn_ws_p3`. It needs Nav2 on the Group 9 computer, the AI unlock, and `final_cell` set in `arena_lab.yaml`.
