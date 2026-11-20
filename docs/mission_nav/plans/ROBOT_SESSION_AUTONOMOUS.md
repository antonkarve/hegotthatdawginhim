# Robot session: first autonomous lab run (P3 G4, AI gait, 0.1 m/s)

Step-by-step guide for the owner at the robot. Goal: the robot explores a lab mock arena on its own and stops when exploration is complete, so integration with perception can start. Network, machines and workspace as in `ROBOT_SESSION_P1G3_P2G3.md` (Group 9 computer `user@192.168.10.79`, domain 9, workspace `~/mn_ws`, files via VC 9A; never touch the System Computer).

Status of what this exercises (2026-11-20): everything here passed in the closed-loop simulation (exploration to completion in 130-200 s at 0.1 m/s, zero collisions, never leaving the arena), but nothing has moved on the real robot yet. Treat the first run as a test of every part at once.

## Before the session (must be done first)

1. **P2 G3 and G4 passed** (stop path: pause lock, watchdog, stop code, vendor remote), with the floor-mode script on `8f1aaa0` (`ROBOT_SESSION_P1G3_P2G3.md`). Do not run this guide before they pass.
2. **AI mode unlocked on our robot** by the organisers / DEEP Robotics (pending since 17 Nov). Check in the App that the AI mode exists.
3. **Lab mock arena:** at least 3 x 3 cells of 1.02 m, walls 0.35-0.5 m, one 1 m opening in the outer wall (the final cell), start pose and forward direction marked. Optional for the first run: a grid position left out, a prop in one cell. Keep 1 m clear around the arena.
4. **Final cell:** work out the final cell's [i, j] (start cell [0, 0], +i forward, +j left, one cell = 1.02 m) and write it into `src/mission_nav/lite3_mission/config/arena_lab.yaml` (`final_cell`). Exploration uses it instead of its own opening detection (owner decision 2026-11-20).
5. **Archive** of the tested commit (the agent names it) copied and built as in the P1/P2 session guide: `colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion transfer_interfaces`. Nav2 Humble must be installed on the Group 9 computer (`ros2 pkg list | grep nav2_bt_navigator`); if not, stop: the computer has no internet.
6. Group 10 told; vendor remote in hand; a spotter beside the arena.

## Step 1. AI gait check, robot on the floor, not moving (about 10 min)

Checks the AI codes before anything walks in AI mode (spec P4 HUMAN test, first part).

1. Terminal 1: `ros2 launch lite3_mission mission_nav.launch.py robot_output:=true locomotion_overrides:=$PWD/src/mission_nav/lite3_locomotion/config/lab_ai_gait.yaml mission_overrides:=$PWD/src/mission_nav/lite3_mission/config/arena_lab.yaml`
   - Expect: `lab_ai_gait ON`, `robot output ENABLED`, then `arena frame published` and `Nav2 active` within about 10 s (robot standing still on the start pose).
2. Terminal 2: `lite3_auto` (autonomous mode must come before the AI state).
3. Terminal 2: `ros2 service call /mission_nav/set_gait lite3_mission_nav_interfaces/srv/SetGait "{gait: 0}"`
   - Expect `success: true`; the locomotion manager sends enter AI (`0x21010528`), then 1 s later the AI basic gait (`0x2101052A`). The App should show the AI state. Record what it shows.
   - If nothing changes: stop here and tell the agent (unlock, codes or timing).
4. Leave the robot in the AI state for Step 2.

## Step 2. Autonomous run (about 5-10 min per run)

1. RViz on the laptop (domain 9): fixed frame `map`; add `/map`, `/mission_nav/exploration/markers` (cells: yellow to visit, green passed, red blocked; blue line: excluded opening; "FINAL" text), `/plan`, `/local_costmap/costmap`.
2. Terminal 3, record: `ros2 bag record -o auto_run_1 /mission/state /mission_nav/exploration/markers /map /tf /tf_static /mission_nav/odom /mission_nav/scan /cmd_vel /cmd_vel/nav /cmd_vel/mux /simple_cmd /plan /rosout`
3. Terminal 2: `ros2 service call /mission_nav/start std_srvs/srv/Trigger "{}"`
   - Expect `success: true`, state EXPLORING, then the log line `next goal: cell in cell (i, j)` and the robot walking at 0.1 m/s.
   - If refused: the message says why (arena frame, Nav2, exploration not ready).
4. Watch. Stop at once (`ros2 service call /mission_nav/stop std_srvs/srv/Trigger "{}"`, or the remote) if the robot heads for a wall or the opening, or behaves unexpectedly. The pause lock stops all motion within about 0.5 s (P2 G3).
5. The run ends by itself with `exploration complete` and state PAUSED (lock set). Or stop it after 10 min.
6. Exit the AI state: `ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553714987, size: 0, type: 0}"` (`0x2101052B`), then `lite3_manual`.

Repeat with the robot back on the start pose (relaunch Terminal 1 so the map and arena frame start fresh).

## What to record

- Each run: time from start to `exploration complete`, cells passed and blocked (from the log), any collision, stall, intervention or stop, whether the robot ever went through the opening.
- What the App showed after enter AI and the AI gait code; whether `/cmd_vel` at 0.1 m/s was obeyed in the AI state.
- Mission_nav memory and CPU with Nav2 running (`top`, or `python3 src/mission_nav/tools/g3_compute.py --no-perception --warmup 30` in a spare terminal while the launch runs; written for P1 G3, check `--help` first).
- The commit tested, the bags, Terminal 1's log.

## Known limits going in

- Opening detection is advisory (configured `final_cell` wins); the virtual wall at a suspected opening is the only thing keeping exploration from sending the robot out through it. Watch the opening.
- Footprint 0.57 x 0.36 m (owner's rough measurement); the data session's part M records it more exactly.
- The detour estimate assumes 0.25 m/s (owner decision), so accepted detours take about 2.5 times the budgeted time.
- No stairs, curtain or terrain behaviours yet (P4/P5); keep them out of the mock arena.
