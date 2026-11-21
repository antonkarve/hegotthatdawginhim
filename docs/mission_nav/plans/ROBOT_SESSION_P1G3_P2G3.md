# Robot session: P1 G3 (compute) and P2 G3 (lifted test)

> **Superseded (2026-11-21).** P1 G3 is done. For P2 G3 and the next robot session use `ROBOT_SESSION_AUTONOMOUS.md`: direct ssh from the laptop with the agent deploying, workspace `~/mn_ws_p3`, and G3 run with `--heartbeat`. The machine facts below still hold. Current state: `HISTORY_MISSION_NAV.md`, entry "STATUS and handover" (2026-11-21).

Step-by-step guide for the owner at the robot. The pass criteria are in `PLAN_P1_MISSION_NAV.md` (G3) and `PLAN_P2_MISSION_NAV.md` (G3); this file only says how to get the code onto the robot and run them. Network facts come from the lab handout summary `LITE3_TESTING_AND_BAGS.md` (kept outside git because it contains logins).

Everything except two things is recorded automatically into one session folder on the robot: the checks, topic rates, memory figures, a floor bag, a bag of the lifted test, every command with its time, the launch logs, and your typed answers. The two manual items are the tape measurement (you type it into a command) and what you see in the App (you type it when asked).

Time needed: about 1 h 15 min (transfer and build 15 min, P1 G3 15 min, P2 G3 30 min, copy back 10 min).

**Status 2026-11-18:** steps 1-3 done (P1 G3 passed); P2 G3 postponed because there was no stand. For the P2 G3 session, see "Next session: P2 G3 only" at the end.

**Bring:** the vendor remote, a tape measure, a phone for video, and either a **stand** that holds the robot with all four legs off the ground, or an open flat floor area (Step 4 floor variant, `--floor`).

## Facts about the Group 9 computer (2026-11-18)

- Ubuntu 22.04, ROS 2 Humble, 10 cores, 6 GB RAM, about 16 GB free disk. `slam_toolbox` 2.6.10, `pointcloud_to_laserscan` and `twist_mux` are installed.
- **No internet** (`apt` cannot resolve `archive.ubuntu.com`), and **no `tmux` or `screen`**. Use plain SSH shells and keep the laptop awake; open a second SSH shell for `lite3_auto`/`lite3_manual`.
- `~/.bashrc` sources `/opt/ros/humble`, `~/lite3_ws/install` and `~/ros2_ws/install` and sets `ROS_DOMAIN_ID=9`. **`~/lite3_ws` is the lab's workspace** (Livox driver and DEEP Robotics' `transfer_interfaces`): do not unpack into it. Our workspace is **`~/mn_ws`**.
- The lab's `transfer_interfaces/msg` is byte-identical to our copy, so colcon's warning that our build overrides `transfer_interfaces` is expected.
- The robot side is reached through a domain bridge (`lite3_domain_bridge_9`). `/cmd_vel` and `/simple_cmd` appear on domain 9 only once something here publishes them.

## The machines

| Machine | Address | Role today |
|---|---|---|
| Dev laptop (WSL) | — | Holds the code archive; receives the results |
| Workstation VC 9A | `user@192.168.10.109` | Storage: archive in, results out |
| Group 9 computer (LXC on the robot NUC) | `user@192.168.10.79`, `ROS_DOMAIN_ID` 9 | Builds and runs our code |
| System Computer (LXC on the robot NUC) | `192.168.10.65` | Drivers and the vendor `transfer` bridge. **Do not touch** |

All on RI_network. Group 10 shares Robot 5: tell them before you start, and make sure they are not controlling the robot during the session.

## What goes to the robot

One archive, under 100 kB: `lite3_session_<commit>.tar.gz`, made from the tested commit. It holds:

| Path | Why |
|---|---|
| `SESSION_COMMIT` | The commit the archive was made from; written into every result file |
| `src/mission_nav/` | Our six packages (incl. the `transfer_interfaces` copy) and the session scripts in `tools/` |
| `src/lite3_interfaces/` | Shared contract messages our packages build against |
| `docs/mission_nav/plans/` | This guide and the P1/P2 plans, to read on the robot |

Not needed on the robot: perception code, bags, `build/`, `install/`.

The session scripts in `src/mission_nav/tools/`:

| Script | Records |
|---|---|
| `session_checks.py` | ROS version, domain, robot topics, installed packages, message type, disk, `/cmd_vel` and `/simple_cmd` subscribers, all topics → `checks.txt` |
| `g3_compute.py` | P1 G3: topic rates, `/tf` publishers, `odom -> base_link` check, slam_toolbox version, 30 s floor bag, memory and CPU snapshots, your tape measurement → `summary.txt`, `floor_bag/` |
| `p2_g3_session.py` | P2 G3: guides you step by step and sends each command itself; bag of every light topic, `events.csv` (every command and answer with its time), launch logs |
| `p2_g3_analyse.py` | Run automatically at the end of P2 G3: delays from `/joint_states`, codes sent, topics that react to App buttons, all topics → `results.md` |

## Step 1. Copy the archive (dev laptop, then VC 9A)

On the dev laptop (WSL), with the laptop on RI_network:

```bash
scp ~/robot_transfer/lite3_session_<commit>.tar.gz user@192.168.10.109:~/
```

(No network route from the laptop? Upload the file in a browser through the VC's File Browser, `http://192.168.10.109:8080`.)

Then on VC 9A (`ssh user@192.168.10.109`):

```bash
scp ~/lite3_session_<commit>.tar.gz user@192.168.10.79:~/
```

## Step 2. Unpack, build and check (Group 9 computer)

```bash
ssh user@192.168.10.79
mkdir -p ~/mn_ws && cd ~/mn_ws        # not ~/lite3_ws: that is the lab's workspace
tar xzf ~/lite3_session_<commit>.tar.gz
cat SESSION_COMMIT                    # must print <commit>
export S=~/robot_session_$(date +%Y%m%d)    # one folder for all results; set it in every shell
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common transfer_interfaces
source install/setup.bash
python3 src/mission_nav/tools/session_checks.py --out $S/checks
```

- The build takes about 15 s. If it fails, send me the first error and do not install anything.
- `session_checks.py` prints PASS/FAIL per check and ends with `ALL PASS` or the list of failures. Stop on any FAIL:
  - `ROS_DISTRO` not `humble`: our code and the P1 results are for Humble (the handout said the robot side was Jazzy in Lab 3).
  - A package missing: installing it needs `sudo apt` on the Group 9 computer, which needs your go-ahead first.
  - Message type mismatch: our `transfer_interfaces` copy differs from the robot's.
- A `WARN` on `/joint_states` is not a stop: the P2 G3 delays then come from your phone video instead.
- `/cmd_vel` and `/simple_cmd` are `INFO` lines: they are normally absent here (see the facts above). `p2_g3_session.py` checks for a robot-side subscriber on both after its launch and stops before any motion if there is none.

Every new shell needs `cd ~/mn_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && export S=~/robot_session_$(date +%Y%m%d)`.

## Step 3. P1 G3: compute and live checks (robot standing on the floor, no motion)

Our software sends nothing to the robot in this step (robot output is off by default). Do not run `lite3_auto`.

1. Robot powered and standing still on open, flat floor (lab start-up steps in the handout, section 4.1).
2. Tape-measure the height of the lidar's centre above the floor (expected 0.40-0.45 m). Decide whether you will walk the robot with the remote during the snapshots (optional; it loads SLAM).
3. Nobody within 2 m of the robot for the first 30 s (floor recording). Then, with your numbers:

   ```bash
   python3 src/mission_nav/tools/g3_compute.py --floor-bag --out $S/p1_g3 --lidar-height-m 0.43 --walked no
   ```

   About 7 min, hands-off. It prints `OK`/`OVER` for mission_nav memory (target under 1.5 GB) and total used memory (target under about 5 GB).

This run includes the P2 nodes (twist_mux, locomotion manager with output off), so the mission_nav figure is slightly pessimistic for P1.

## Step 4. P2 G3: lifted test (guided)

Robot **on its stand, legs off the ground**, you holding the remote, ready to E-stop. A phone video of the legs is still useful as a backup, but the delays are computed from `/joint_states`.

```bash
python3 src/mission_nav/tools/p2_g3_session.py --out $S/p2_g3
```

**Without a stand (owner-approved 2026-11-19):** robot standing on open flat floor, at least 1.5 m clear in front (more in a straight line saves repositioning), nobody within 1 m, you beside it with the remote:

```bash
python3 src/mission_nav/tools/p2_g3_session.py --floor --out $S/p2_g3
```

Before every motion it asks you to confirm the space ahead (reposition with the remote, then Enter). Each motion is 2 s at 0.1 m/s (0.2 m). Before step 13 it warns you: that step stops our whole launch while the robot walks, and if the robot keeps walking you stop it with the remote.

The script asks three safety questions, then the robot's state from the App, and then walks through steps 1-14 of the plan's G3 procedure. What it does and what you do:

| Step | Script does | You do |
|---|---|---|
| 1 | Starts the bag and the launch with robot output, waits for `robot output ENABLED`, then checks that the robot side subscribes to `/cmd_vel` and `/simple_cmd`; stops if not | If it stops here, send me the last lines |
| 2 | Waits | Run `lite3_auto` in another window, press Enter |
| 3-4 | Releases the lock, streams 0.1 m/s forward, then stops it | Answer: did the legs step? |
| 5 | Moves, sets the lock while moving | Answer: did they stop? |
| 6 | Moves, then stops the source | Answer: did they stop? |
| 7 | Moves, then stops releasing the lock | Answer: did they stop? |
| 8 | Legs still; `set_gait` RUG then REG. If either fails, relaunches with moving mode, then also heartbeat, and repeats | Answer after each: did the App show the change? |
| 9 | `set_gait` stairs, must be refused | — |
| 10 | Moves, sends soft stop `0x21020C0E`; later moves, sends `0x21010C0E` | Answer: did it stop? Describe what happened; recover with the App (Stand/Sit, `lite3_auto` if needed), press Enter |
| 11 | Waits, then streams forward | Run `lite3_manual`, press Enter; answer whether the legs moved; describe the remote sticks |
| 12 | 10 s idle baseline, then a 10 s window | Press App and remote buttons in the window (no driving) |
| 13 | Waits, moves, then stops the whole launch | Run `lite3_auto`, press Enter; answer: did the robot keep moving? |
| 14 | Waits | Run `lite3_manual`, press Enter |

At the end it stops everything, writes `results.md` and prints the session folder. Ctrl-C at any time stops teleop, sets the lock and shuts everything down (then use the remote and `lite3_manual` as usual).

Expected for step 7: the legs stop within about 1-2 s, because mission control re-sends the lock every second; the 3 s lock timeout itself is covered by the AUTO test.

The script only ever sends forward 0.1 m/s, the lock, `set_gait` and the two soft stop codes. Do not use the controller's AI sub-modes, and do not type other codes by hand (organiser rule).

## Step 5. Copy the results back (VC 9A, then laptop)

Two hops, in this order: first `.79` to VC 9A, then VC 9A to the laptop. On VC 9A:

```bash
mkdir -p ~/robot_results
rsync -avP user@192.168.10.79:~/robot_session_* ~/robot_results/
```

On the dev laptop (WSL):

```bash
mkdir -p ~/bags && rsync -avP user@192.168.10.109:~/robot_results/robot_session_* ~/bags/
```

The folder holds `checks/`, `p1_g3/` (with the floor bag, about 150 MB) and `p2_g3/` (bag, `events.csv`, `results.md`, launch logs).

## Step 6. What to send me

Just tell me the session folder is on the laptop (`~/bags/robot_session_<date>`). If something stopped early, paste the last lines the script printed. I then log P1 G3, P1 G4 and the P1 gate, and P2 G3, and give you G4 (on the floor) next.

## If something goes wrong

| Problem | Do |
|---|---|
| Legs keep moving | E-stop on the remote; Ctrl-C the session script; `lite3_manual` |
| SSH drops during a script (no tmux) | Stop the robot with the remote or `lite3_manual`; log back in; `pkill -INT -f mission_nav.launch; pkill -INT -f "ros2 bag record"`; start the step again |
| `no robot-side subscriber` at P2 G3 step 1 | Nothing was sent. Send me the last lines; ask the instructor whether the bridge to the System Computer is running (do not touch `.65` yourself) |
| No robot topics on the Group 9 computer | `echo $ROS_DOMAIN_ID` is 9; ask the instructor or Group 10 before anyone restarts the System Computer (`lite3.service`) |
| `launch not ready` | Send me `$S/p2_g3/launch_1.log` |
| `set_gait` answers `not_stopped` with the legs still | The robot's leg odometry is not reaching `/mission_nav/odom`; finish the session, I will read the logs |
| Build fails | Send me the first error; do not install anything |

## Next session: P2 G3 only

P1 G3 is done; the build in `~/mn_ws` on `.79` stays. The code has changed since (robot-link check, `odom_bridge` tilt fix, floor mode), so bring the newest archive: `lite3_session_<commit>.tar.gz` for the P2 G3 test commit named in the latest history entry.

1. Laptop: `scp ~/robot_transfer/lite3_session_<commit>.tar.gz user@192.168.10.109:~/`; then on VC 9A: `scp ~/lite3_session_<commit>.tar.gz user@192.168.10.79:~/`.
2. On `.79` (shell 1):

   ```bash
   cd ~/mn_ws && tar xzf ~/lite3_session_<commit>.tar.gz && cat SESSION_COMMIT
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common transfer_interfaces
   source install/setup.bash && export S=~/robot_session_$(date +%Y%m%d)
   python3 src/mission_nav/tools/session_checks.py --out $S/checks
   ```

3. Shell 2 (laptop → VC 9A → `.79`): `cd ~/mn_ws && source /opt/ros/humble/setup.bash && source install/setup.bash`.
4. Robot on the stand (or on the floor with `--floor`), remote in hand, phone video running: Step 4 above.
5. Step 5 (copy back), then tell me.
