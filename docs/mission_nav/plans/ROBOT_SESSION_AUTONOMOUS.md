# Robot session: AI gait test and first autonomous run

Guide for the next robot session (prepared 2026-11-21). Goal: re-run P2 G3 properly, record the missing data (part A, part C), check the AI gait by command, then a first autonomous run in a lab mock arena at 0.1 m/s with the lab AI gait, so integration with perception can start.

Read first: `HISTORY_MISSION_NAV.md`, the entry "STATUS and handover" (2026-11-21) at the end. It lists everything that is known, decided and open.

Safety rules (AGENTS.md 5): the agent never runs anything that moves the robot. The agent does every non-motion step over ssh. The owner runs every motion step, with the remote in hand as E-stop.

## 0. Machines and access (verified 2026-11-20)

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

## 1. Before the session

Agent (no robot needed):
1. Build the archive from the commit to test. It contains `src/mission_nav`, `src/lite3_interfaces`, `src/lite3_bringup`, `docs/mission_nav/plans`, perception's `samples/contract` from `origin/main`, and `SESSION_COMMIT`. The recipe is in the history (2026-11-20 entries). Test-build it in a clean temporary workspace.
2. Run the full AUTO suite (`colcon test --executor sequential`, domain 77, localhost only) on that commit.

Owner:
1. **Power-cycle the robot** before the session (it walked off by itself once after the last session; see the history).
2. **Mock arena:** 1.02 m cells, walls about 0.56 m, one 1 m opening in the outer wall (the final cell), at least 3 x 3 cells; start pose and forward direction marked. No stairs, curtain or terrain for the autonomous run (P4/P5).
3. **Final cell:** its [i, j] with the start cell [0, 0], +i the robot's forward direction at the start, +j to its left. The agent writes it into `src/mission_nav/lite3_mission/config/arena_lab.yaml` on the robot.
4. **Line the robot up within about 2 deg** of the marked forward direction, on the start cell centre. The cell grid takes its yaw from the start heading; the 2026-11-20 walk started 17 deg off and the cell logic failed. Wall-based snapping exists but is off: `refine_from_walls: false`, not yet validated.
5. Tell Group 10; have a spotter.
6. Bring the remote, a tape measure and a phone (arena photo from above: the layout is still owed).

## 2. Agent: deploy and check (no motion)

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

Expect ALL PASS, including `Nav2 for the autonomous run`. Then write the final cell into `arena_lab.yaml` on the robot.

## 3. Owner: the session, in order

Two terminals on the laptop: `ssh user@192.168.10.79` in each. Terminal A runs the scripts; terminal B is for `lite3_auto` and `lite3_manual`. In both: `cd ~/mn_ws_p3 && source install/setup.bash && export S=~/session_$(date +%Y%m%d)`.

### 3.1 Part A: 30 s on the start pose (no commands; validates the wall snapping)
```bash
python3 src/mission_nav/tools/sim_data_session.py --out $S/data --parts A
```
Robot lined up on the marked start pose, nobody in the arena. Agent afterwards: replay it and run `refine_arena_frame` on the map. Switch `refine_from_walls` on only if it agrees with the known alignment.

### 3.2 P2 G3 re-run on the floor, with the heartbeat (about 30 min)
```bash
python3 src/mission_nav/tools/p2_g3_session.py --floor --heartbeat --out $S/p2_g3
```
- Run from `~/mn_ws_p3`: P2 code plus the 2026-11-20 fixes (owner decision pending on porting them to the P2 branch).
- Without `--heartbeat` the robot ignores our velocity commands (found 2026-11-20).
- Watch the stop steps 5-7: the robot should now actually walk, then stop on the lock, on source loss and on lock silence.
- Step 8 (gaits) should now get past "not stopped" (stillness is now judged from pose change).
- Agent afterwards: pull `$S/p2_g3` and read `results.md` and the bag.

### 3.3 Part C: our moves through the stack, normal gait then lab AI gait
```bash
python3 src/mission_nav/tools/sim_data_session.py --out $S/data --parts C
```
- Needs 3.2 passed.
- Open floor with 1.5 m clear all round; `lite3_auto` when asked.
- Five 4 s moves (0.1 m/s forward, ±0.4 rad/s turns, 0.05 m/s, an arc), heartbeat on.
- Then, if the App shows AI mode is unlocked: the same moves in the AI gait (enter AI, then 1 s later the AI basic gait; exit AI at the end).
- Answer what the App shows.

### 3.4 Autonomous run in the mock arena (lab AI gait, 0.1 m/s)
1. Robot lined up on the start pose, still.
2. Terminal A:
   ```bash
   ros2 launch lite3_mission mission_nav.launch.py robot_output:=true \
     locomotion_overrides:=$PWD/src/mission_nav/lite3_locomotion/config/lab_ai_gait.yaml \
     mission_overrides:=$PWD/src/mission_nav/lite3_mission/config/arena_lab.yaml
   ```
   Expect `lab_ai_gait ON`, `robot output ENABLED`, `arena frame published`, `starting Nav2`, then `Nav2 active` (about 10-20 s).
3. Terminal B: `lite3_auto`, then `ros2 service call /mission_nav/set_gait lite3_mission_nav_interfaces/srv/SetGait "{gait: 0}"`. Expect `success: true` and the App showing AI.
4. Terminal C (third ssh), recording:
   ```bash
   ros2 bag record -o $S/auto_run_1 --compression-mode file --compression-format zstd \
     /mission/state /mission_nav/exploration/markers /map /tf /tf_static /mission_nav/odom /mission_nav/scan \
     /cmd_vel /cmd_vel/nav /cmd_vel/mux /simple_cmd /plan /rosout /livox/points /imu/data /leg_odom2 /joint_states
   ```
5. Terminal B: `ros2 service call /mission_nav/start std_srvs/srv/Trigger "{}"`. Expect state EXPLORING, a `next goal: cell in cell (i, j)` log line, and the robot walking at 0.1 m/s.
6. Stop at once with `ros2 service call /mission_nav/stop std_srvs/srv/Trigger "{}"` or the remote if it heads for a wall or the opening.
7. The run ends with `exploration complete` and PAUSED. Then exit AI: `ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553714987, size: 0, type: 0}"` (`0x2101052B`), then `lite3_manual`. Stop terminal C, then terminal A with Ctrl-C (zero velocity is sent on shutdown).
8. Repeat from the start pose, relaunching terminal A (fresh map and arena frame).

Optional, perception practice: during a run, the agent can replay perception's mock run with `tools/play_contract.py --follow-robot` (domain 9). Its layout differs from the mock arena, so only the hint and detour handling are meaningful.

## 4. What to record

- 3.2: everything the script asks; the agent reads delays from `/joint_states`.
- 3.3: what the App shows in each gait; anything unexpected.
- 3.4, each run: time to `exploration complete`; cells passed and blocked; collisions, stalls, interventions, stops; whether it went near or through the opening; the App state; the commit; the bag; terminal A's log.
- Mission_nav CPU and RAM with Nav2 (`top` in a spare terminal).

## 5. Known limits going in

- **Never verified on the robot:** the AI unlock, the AI codes, and whether `/cmd_vel` is obeyed in the AI state.
- **Gait codes:** REG and RUG never sent successfully (blocked by "not stopped" in G3; fixed).
- **Heartbeat:** the robot obeys velocity only while it runs; stopping our launch stops it, and the robot then halts about 1.7 s later.
- **Opening detection:** advisory and unreliable on real maps (clutter outside). The configured `final_cell` wins; the virtual wall at a suspected opening is the only thing keeping exploration out of it. Watch the opening.
- **Slice 0.10-0.40 m:** a raised tile (up to 0.10 m) maps as an obstacle when the robot stands on the floor; keep raised tiles out of the first autonomous runs, or expect those cells to be skipped.
- **Detour estimate:** assumes 0.25 m/s (owner decision); the robot moves at 0.1 m/s.
- **Stairs:** RUG high-step climbed but rolled the robot over descending (2026-11-20). No stairs in these runs.
- **Final cell:** in simulation Nav2 currently cannot plan into the final cell next to the opening (`arena_a`, 2 of 2 runs since the 0.39 m footprint); exploration then marks it blocked and finishes without entering it. The first job of the next agent session is to fix this before the robot run (history, 2026-11-21 "Full suite on the snapping commit").
