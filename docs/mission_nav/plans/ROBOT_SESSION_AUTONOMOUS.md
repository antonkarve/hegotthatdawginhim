# Robot session: AI gait check and first autonomous run

Guide for the next robot session (prepared 2026-11-21, revised the same day for the fixed lab mock arena).

**Status (2026-11-21, end of day):**
- P2 G3 re-run done (4.2).
- Part C (4.3): the robot never entered auto mode, so no velocity test yet.
- **The autonomous run (4.4) is outstanding** (owner decision).
- **Next with the robot: the AI-mode arena walk (4.5)**, driven with the remote, to record data for an accurate home simulation. It includes part A's still period.

**Update 2026-11-23 (owner decisions):**
- **The lab arena has been rebuilt** and the competition arena will be new again. Section 0 and `config/arena_lab.yaml` describe the 2026-11-21 layout and are outdated: before the autonomous run (4.4), give the agent the new layout (cells, terrain, stairs, opening) so the override file can be rewritten.
- **First thing next session: the auto-mode test (4.0 below).** Part C and the autonomous run wait for it.
- `robot_output:=true` now turns the heartbeat on by itself; no override is needed for it.
- AI-gait runs use `odom_source: scan` (in `arena_lab.yaml`). While one runs, check the NUC load: `top -b -n 1 | head -20`, and note the `odom_bridge` line.
- P2 G3 is confirmed passed (takeover: stand/sit button only while our launch runs). 4.2 is done.

### 4.0 Auto-mode test (flat floor, mode check only; about 10 min)

Purpose: find how the robot is put into auto mode, the mode in which it obeys our velocity commands. On 2026-11-21 the `lite3_auto` alias did not do it.

Setup: robot standing on a flat floor with 2 m clear ahead, App connected, remote in hand, branch and commit as deployed in section 3.

The mode check of the session script does the measuring. It takes the robot through manual, auto, and manual again; at each step it asks you to set the mode, asks what the App shows and whether the sticks drive, and sends a 0.1 m/s pulse for 2 s (motion read from `/leg_odom2`). Run it twice, changing only how you set auto when it asks for `lite3_auto`:

1. **Run 1, App toggle.** `python3 src/mission_nav/tools/sim_data_session.py --out $S/auto_test_app --parts C`. At the auto step, do not use the alias: switch Settings > Auto Mode on in the App (and off again at the "manual after auto" step). When the script asks whether to continue to the moves, answer no.
2. **Run 2, repeated code.** Same command with `--out $S/auto_test_code`. At the auto step, in a second terminal: `ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"` (`0x21010C03`, six messages over 3 s). Answer no to the moves again.

Pass: at least one of the two puts the robot in auto (pulse moves it about 0.2 m, sticks ignored). That one becomes the start procedure. If only the App works, the start checklist gets an App step before the launch. If neither works, stop and report: the autonomous run cannot proceed.

Record: the script's mode table from each run, what the App showed, and the two output folders. UNVERIFIED until run: that `0x21010C03` is accepted through `/simple_cmd` at all.

Goal, in order (original plan):
1. Record part A (still on the start pose).
2. Re-run P2 G3 properly, with the heartbeat.
3. Confirm the AI gait on a flat floor (part C). This is the gate for step 4.
4. First autonomous run in the lab mock arena, in the lab AI gait the whole way, at 0.1 m/s, so integration with perception can start.

No stairs testing in the autonomous run. The AI-mode walk (4.5) includes the stairs (owner, 2026-11-21).

Read first: `HISTORY_MISSION_NAV.md`, the entry "STATUS and handover" (2026-11-21) and the entries after it.

Safety rules (AGENTS.md 5): the agent never runs anything that moves the robot. The agent does every non-motion step over ssh. The owner runs every motion step, with the remote in hand as E-stop.

## 0. The lab mock arena (fixed; cannot be changed)

3 x 2 cells of 1.02 m (owner, 2026-11-21; photos in `~/bags/sim_data_20261120/layout/`). Arena frame: start cell (0, 0), +i the robot's forward direction at the start, +j to its left.

| | j = 2 | j = 1 | j = 0 |
|---|---|---|---|
| **i = 1** | (1, 2) plain OSB floor | (1, 1) OSB block terrain, up to 0.15 m | (1, 0) OSB slotted terrain, up to 0.15 m |
| **i = 0** | (0, 2) **stairs: never entered** | (0, 1) lab floor, props, 2 QR codes, 2 victim pictures | (0, 0) **start**, OSB floor, robot faces (1, 0) |

How the code handles it (`config/arena_lab.yaml`):
- **Stairs (0, 2):**
  - Exploration only targets the five other cells (`allowed_cells`) and treats everything outside them as wall.
  - Nav2 is kept out of the stairs cell, grown by 0.1 m, through its keepout filter (`stairs_registry` `lab_keepout_cells`).
- **Terrain (1, 0) and (1, 1):** the height slice now starts at 0.20 m, so terrain up to 0.15 m does not map as an obstacle. The robot crosses it in the lab AI gait.
- **Final cell:** the cell with the opening, written into `arena_lab.yaml` before the run.

## 1. Machines and access (verified 2026-11-20)

| Machine | Address | Notes |
|---|---|---|
| Laptop (Windows, WSL2) | built-in Wi-Fi on RI_network (`192.168.20.x`), USB dongle "Wi-Fi 2" (ASUS USB-BE92) on SUTD_Wifi | See the route set-up below |
| Group 9 computer (LXC on the robot NUC) | `user@192.168.10.79`, `ROS_DOMAIN_ID` 9 | Our workspaces `~/mn_ws_p2`, `~/mn_ws_p3`. `~/lite3_ws` is the lab's: never touch. No internet. Nav2, slam_toolbox, twist_mux installed |
| VC 9A (workstation) | `user@192.168.10.109` | Optional file hop |
| System Computer | `192.168.10.65` | Drivers, `transfer` bridge. **Never touch** |

- **ssh key:** `~/.ssh/id_ed25519` on the laptop is installed on `.79` and `.109`, so the agent can run `ssh -o BatchMode=yes user@192.168.10.79 '...'`. Non-interactive ssh does not read `.bashrc`: source `/opt/ros/humble/setup.bash` explicitly, or use `bash -ic "..."` for the lab aliases and `ROS_DOMAIN_ID`.
- **Laptop routes** (owner, admin PowerShell). Needed each time Windows forgets the robot subnet; symptom: ping `192.168.10.79` fails while `192.168.20.1` answers.
  ```powershell
  Set-NetIPInterface -InterfaceAlias "Wi-Fi 2" -InterfaceMetric 10    # SUTD: internet
  Set-NetIPInterface -InterfaceAlias "Wi-Fi"   -InterfaceMetric 50    # RI_network: robot only
  New-NetRoute -DestinationPrefix 192.168.10.0/24 -InterfaceAlias "Wi-Fi" -NextHop 192.168.20.1 -RouteMetric 1
  ```
  Check (agent, read-only): `powershell.exe -NoProfile -Command "Find-NetRoute -RemoteIPAddress 192.168.10.79 | Select -Last 1 InterfaceAlias,NextHop"` must say `Wi-Fi 192.168.20.1`.
- After a robot power cycle, the Group 9 computer takes about a minute to answer ssh.
- A dropped RI_network kills the owner's ssh sessions. The session scripts then keep running orphaned: the agent checks for and stops them (`ps -eo pid,etime,cmd | grep -E "ros2|sim_data|p2_g3"`).

## 2. Before the session

Agent (no robot needed):
1. Build the archive from the commit to test. It contains `src/mission_nav`, `src/lite3_interfaces`, `src/lite3_bringup`, `docs/mission_nav/plans`, perception's `samples/contract` from `origin/main`, and `SESSION_COMMIT`. The recipe is in the history (2026-11-20 entries). Test-build it in a clean temporary workspace.
2. Run the full AUTO suite (`colcon test --executor sequential`, domain 77, localhost only) on that commit.

Owner:
1. **Power-cycle the robot** before the session (it walked off by itself once after the 20 Nov session).
2. **Final cell:** tell the agent which cell has the opening (arena frame, table in section 0). The agent writes it into `arena_lab.yaml` on the robot.
3. **Open floor** next to the arena, 1.5 m clear all round, for 3.2 and 3.3.
4. **Start pose:** robot on the centre of (0, 0), facing (1, 0), lined up within about 2 deg of the cell walls. The cell grid takes its yaw from the start heading; wall snapping exists but is off (`refine_from_walls: false`).
5. Tell Group 10; have a spotter.
6. Bring the remote, a tape measure and a phone.

## 3. Agent: deploy and check (no motion)

```bash
C=<commit>
scp -o BatchMode=yes ~/robot_transfer/lite3_session_$C.tar.gz user@192.168.10.79:~/
ssh -o BatchMode=yes user@192.168.10.79 "source /opt/ros/humble/setup.bash; cd ~/mn_ws_p3; \
  rm -rf ~/mn_ws_p3_new; mkdir ~/mn_ws_p3_new; tar xzf ~/lite3_session_$C.tar.gz -C ~/mn_ws_p3_new; \
  rm -rf src docs; mv ~/mn_ws_p3_new/src ~/mn_ws_p3_new/docs ~/mn_ws_p3_new/SESSION_COMMIT .; rmdir ~/mn_ws_p3_new; \
  colcon build --symlink-install --packages-up-to lite3_bringup lite3_mission lite3_locomotion lite3_tof \
    lite3_mission_nav_interfaces lite3_mission_nav_common transfer_interfaces"
ssh -o BatchMode=yes user@192.168.10.79 'bash -ic "cd ~/mn_ws_p3 && source install/setup.bash && \
  python3 src/mission_nav/tools/session_checks.py --out ~/session_$(date +%Y%m%d)/checks"'
```

- Expect ALL PASS, including `Nav2 for the autonomous run`, which now also needs `nav2_map_server` for the keepout filter. If it is missing, the autonomous run (3.4) cannot go ahead: ask the owner before any install.
- Then write the final cell into `src/mission_nav/lite3_mission/config/arena_lab.yaml` on the robot.

## 4. Owner: the session, in order

Two terminals on the laptop: `ssh user@192.168.10.79` in each. Terminal A runs the scripts; terminal B is for `lite3_auto` and `lite3_manual`. In both: `cd ~/mn_ws_p3 && source install/setup.bash && export S=~/session_$(date +%Y%m%d)`.

### 4.1 Part A: 30 s on the start pose (no commands)

```bash
python3 src/mission_nav/tools/sim_data_session.py --out $S/data --parts A
```

- Robot in the mock arena on the start pose (section 2, owner step 4). Nobody in the arena.
- Agent afterwards: replay it, then check two things against the known alignment:
  - the scan matcher's heading (the 20 Nov walk replays turned up to 21 deg at slice 0.10 m and about 3 deg at 0.20 m);
  - `refine_arena_frame`. Switch `refine_from_walls` on only if it agrees with the known alignment.

### 4.2 P2 G3 re-run on the floor, with the heartbeat (about 30 min)

```bash
python3 src/mission_nav/tools/p2_g3_session.py --floor --heartbeat --out $S/p2_g3
```

- On the open floor, not in the arena.
- Run from `~/mn_ws_p3`: P2 code plus the 2026-11-20 fixes (owner decision pending on porting them to the P2 branch).
- Without `--heartbeat` the robot ignores our velocity commands (found 2026-11-20).
- Watch the stop steps 5-7: the robot should now actually walk, then stop on the lock, on source loss and on lock silence.
- Step 8 (gaits) should now get past "not stopped" (stillness is now judged from pose change).
- Agent afterwards: pull `$S/p2_g3` and read `results.md` and the bag.

### 4.3 AI gait check on a flat floor (part C): gate for 4.4

```bash
python3 src/mission_nav/tools/sim_data_session.py --out $S/data --parts C
```

- Needs 4.2 passed (passed 2026-11-21, owner to confirm). Open floor, 1.5 m clear all round.
- **Order of mode commands (found 2026-11-21, first part C run: no motion in either gait):**
  - A gait code drops the robot back to manual mode: the remote sticks drive it and our velocity is ignored.
  - Auto mode cannot be set inside the AI state (spec 2.7).
  - So the script now asks for `lite3_auto` **after** the normal gait code, and **before** entering AI. Run it exactly when asked.
- **Mode check first (about 3 min, before any gait code).** With our launch and heartbeat running, the script takes the robot through three modes. In each it asks what the App shows, asks you to push the sticks briefly, and sends one 0.1 m/s pulse for 2 s, measuring from leg odometry whether the robot moved (over 0.05 m).

  | Mode | Expected (documented meaning) |
  |---|---|
  | `lite3_manual` | sticks drive; pulse ignored |
  | `lite3_auto` | sticks ignored; pulse moves the robot |
  | `lite3_manual` again, after auto (the P2 G3 step 11 case, which disagreed) | sticks drive; pulse ignored |

  It then stops our launch (heartbeat off) and asks whether the sticks drive now. It prints a table of what was expected and what happened. If the pulse did not move the robot in auto mode, it asks before going on, since the rest of part C would then test nothing.
- Five 4 s moves (0.1 m/s forward, ±0.4 rad/s turns, 0.05 m/s, an arc), heartbeat on, first in the normal gait.
- Then the same moves in the AI gait (enter AI, then 1 s later the AI basic gait; exit AI at the end).
- Answer what the App shows: gait, AI on or off, auto or manual. Also say whether the remote sticks drive the robot: they do in manual mode and don't in auto mode while our launch runs.
- E-stop: the remote's stand/sit button. The sticks are overridden while our launch runs in auto mode (P2 G3, 2026-11-21).
- If the network drops mid-test, exit AI from the App or remote before handing the robot over.

The agent pulls the bag. **4.4 goes ahead only if all of these hold in the AI gait:**
1. The App shows AI after the enter command.
2. Each of the five moves goes the commanded way: forward, turn direction, arc. Speed within about ±50% of the command, from leg odometry.
3. The robot stops and stays still within about 2 s when the command goes to zero.
4. Exit AI brings back the normal state, and `lite3_manual` works afterwards.

If any of them fails, stop here: no autonomous run this session. The agent logs what failed.

### 4.4 Autonomous run in the mock arena (lab AI gait the whole way, 0.1 m/s)

The robot uses the AI gait from start to finish, including both terrain cells. It must never enter the stairs cell (0, 2).

1. Robot on the start pose (section 2, owner step 4), still.
2. Terminal A:
   ```bash
   ros2 launch lite3_mission mission_nav.launch.py robot_output:=true \
     locomotion_overrides:=$PWD/src/mission_nav/lite3_locomotion/config/lab_ai_gait.yaml \
     mission_overrides:=$PWD/src/mission_nav/lite3_mission/config/arena_lab.yaml
   ```
   Expect, in about 10-20 s:
   - `lab_ai_gait ON`, `robot output ENABLED`;
   - `exploration started (cell pitch 1.02 m, allowed cells [(0, 0), (0, 1), (1, 0), (1, 1), (1, 2)])`;
   - `arena frame published`;
   - `keepout mask published: cells [(0, 2)]`;
   - `starting Nav2`, then `Nav2 active`.

   **Do not start if the keepout line is missing.** It is the only thing keeping the robot off the stairs; the first steps are below the 0.20 m slice and do not map as obstacles.
3. Terminal B: `lite3_auto` first (auto mode cannot be set inside AI), then `ros2 service call /mission_nav/set_gait lite3_mission_nav_interfaces/srv/SetGait "{gait: 0}"`. Expect `success: true` and the App showing AI and auto. Use the same order that worked in 4.3; if the robot ignored velocity in AI there, do not run 4.4.
4. Terminal C (third ssh), recording:
   ```bash
   ros2 bag record -o $S/auto_run_1 --compression-mode file --compression-format zstd \
     /mission/state /mission_nav/exploration/markers /map /tf /tf_static /mission_nav/odom /mission_nav/scan \
     /cmd_vel /cmd_vel/nav /cmd_vel/mux /simple_cmd /plan /rosout /livox/points /imu/data /leg_odom2 /joint_states \
     /global_costmap/costmap /mission_nav/keepout_mask
   ```
5. Terminal B: `ros2 service call /mission_nav/start std_srvs/srv/Trigger "{}"`. Expect state EXPLORING, a `next goal: cell in cell (i, j)` log line, and the robot walking at 0.1 m/s. Expected order: (1, 0) first (the only neighbour of the start the robot can enter, if a wall separates (0, 0) from (0, 1)), then (1, 1), then (0, 1) and (1, 2) in either order, ending in the final cell.
6. Stop at once with `ros2 service call /mission_nav/stop std_srvs/srv/Trigger "{}"` or the remote if:
   - it heads into the stairs cell or towards the first step;
   - it heads for a wall or out of the opening;
   - it stumbles or loses footing on the terrain.
7. The run ends with `exploration complete` and PAUSED. Then exit AI: `ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553714987, size: 0, type: 0}"` (`0x2101052B`), then `lite3_manual`. Stop terminal C, then terminal A with Ctrl-C (zero velocity is sent on shutdown).
8. Repeat from the start pose, relaunching terminal A (fresh map, arena frame and keepout).

Optional, perception practice: during a run, the agent can replay perception's mock run with `tools/play_contract.py --follow-robot` (domain 9). Its layout differs from the mock arena, so only the hint and detour handling are meaningful.

### 4.5 AI-mode arena walk, driven with the remote (data for the home simulation)

Owner decision 2026-11-21: the autonomous run stays outstanding. Instead, the owner walks the robot through the whole arena in the AI gait with the remote, stairs included, so the agent can make the home simulation match the real robot and arena.

**Why manual mode works for this:** in the first part C run (2026-11-21), our AI codes put the robot in the AI state (App showed AI), and the remote sticks drove it in manual mode. Auto mode never engaged (second part C run), and the walk does not need it.

**Recorded** (zstd, split into 500 MB pieces so compression keeps disk use low; the script checks for 3 GB free first):
- lidar and IMUs: `/livox/points`, `/livox/imu`, `/imu/data`;
- odometry and joints: `/leg_odom`, `/leg_odom2`, `/joint_states`;
- `/tf`, `/tf_static`, ultrasound;
- our command topics, `/simple_cmd`, `/rosout`;
- **`/handle_state`** (the remote's stick input, documented in DEEP Robotics' perception manual 5.3) and `/diagnostics`.

**Setup:** robot on the start pose (0, 0), facing (1, 0), squared up. Spotter beside the stairs, nobody on or below them. Remote in hand (stand/sit as E-stop), App connected, battery well charged.

```bash
cd ~/mn_ws_p3 && source install/setup.bash && export S=~/session_$(date +%Y%m%d)
python3 src/mission_nav/tools/sim_data_session.py --out $S/ai_walk --parts W
```

The script guides each step:
1. Three safety checks, then a disk check.
2. **30 s still** on the start pose, with only the recorder running. This replaces part A: it is for SLAM heading stability and wall snapping.
3. Starts our launch with the lab AI gait (heartbeat on, robot output on). You report the App mode (manual expected).
4. Enters AI through the locomotion manager (enter AI, then the AI basic gait). You confirm the App shows AI, then push the sticks gently to confirm they drive. If either fails, the walk ends and exit AI is sent.
5. **In the start cell:** turn in place 90 deg left, stop 2 s, 90 deg right, stop 2 s. This gives clean turn-response data.
6. **Walk slowly** (about 0.1-0.2 m/s), stopping 2 s near each cell centre: (0,0), (1,0) slots, (1,1) blocks, (0,1) props, (1,1), (1,2) OSB, stairs (0,2) up and down, then back (1,2), (1,1), (1,0), start (0,0).
   - Type each cell as you enter it (`1,0`), or a note (`stairs top`, `slipped`); `done` when back on the start pose.
   - On the stairs: straight and slow. Sit the robot with stand/sit if it slips.
7. 10 s still on the start pose, then exit AI (always sent once AI was entered, also on Ctrl-C or an error). Launch and recorder stop.
8. Questions: App AI off?, terrain behaviour, stairs (number of steps, step height, which side is the bottom, how it went), walls and gaps per cell side, OSB floor heights, opening position, anything unexpected. Then `lite3_manual`.

**Afterwards (agent, at home, no robot):**
- Copy and verify the data, then free the robot's disk.
- **Arena model:** a simulated `arena_lab` from the real map (walls, gaps, terrain cells, stairs footprint, opening), replacing the synthetic arenas for lab-like runs.
- **AI gait motion response:** fit delay, acceleration, and speed and turn tracking from `/handle_state` against leg odometry, and put them into the fake robot. The stick scaling to velocity is UNVERIFIED and is fitted from the data.
- **Terrain effects:** leg odometry, body pitch and roll, and the lidar slice on the slotted and block terrain and on the stairs.
- **SLAM heading:** replay the still period and the walk through SLAM with the current settings and with wall snapping on.

## 5. What to record

- 4.1: nothing beyond the script.
- 4.2: everything the script asks; the agent reads delays from `/joint_states`.
- 4.3: what the App shows in each gait; anything unexpected.
- 4.4, each run:
  - time to `exploration complete`;
  - cells passed and blocked;
  - collisions, stalls, interventions, stops;
  - how the robot handled each terrain cell;
  - closest approach to the stairs;
  - whether it went near or through the opening;
  - the App state, the commit, the bag, terminal A's log.
- Mission_nav CPU and RAM with Nav2 (`top` in a spare terminal).

## 6. Known limits going in

- **AI state:**
  - Verified 2026-11-21: the AI unlock, enter AI `0x21010528` and AI basic gait `0x2101052A`; the App showed AI.
  - Never verified: whether `/cmd_vel` is obeyed in the AI state with the robot in auto mode (the 4.3 re-run checks it), and the AI gait on terrain (4.4 is the first try).
- **Height slice 0.20-0.40 m (changed from 0.10 m, 2026-11-21):**
  - Anything lower than 0.20 m above the feet does not map: the first stair steps, low debris.
  - The stairs keepout is the only protection there. Watch the stairs.
- **Stairs keepout:** a lab setting. It assumes the arena frame is right; a start pose several degrees or centimetres off moves the keepout with the cell grid. Line the robot up carefully.
- **Gait codes:** REG and RUG never sent successfully (blocked by "not stopped" in G3; fixed).
- **Heartbeat:** the robot obeys velocity only while it runs; stopping our launch stops it, and the robot then halts about 1.7 s later.
- **Opening detection:** advisory and unreliable on real maps (clutter outside). The configured `final_cell` wins, and exploration never targets cells outside the five allowed ones.
- **Loop closure:** limited to corrections of 0.4 m (2026-11-21), after a false 1.68 m loop closure in simulation. It never fired in replays of the real recordings.
- **Scan-matcher heading jumps:** replays of real recordings showed heading corrections of 10-20 deg at slice 0.10 m. Watch the map in RViz for turns.
- **Detour estimate:** assumes 0.25 m/s (owner decision); the robot moves at 0.1 m/s.
- **Stairs:** RUG high-step climbed but rolled the robot over descending (2026-11-20). No stairs in this session.
