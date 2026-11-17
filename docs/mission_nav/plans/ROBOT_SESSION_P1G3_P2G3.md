# Robot session: P1 G3 (compute) and P2 G3 (lifted test)

Step-by-step guide for the owner at the robot. The pass criteria are in `PLAN_P1_MISSION_NAV.md` (G3) and `PLAN_P2_MISSION_NAV.md` (G3); this file only says how to get the code onto the robot and run them. Network facts come from the lab handout summary `LITE3_TESTING_AND_BAGS.md` (kept outside git because it contains logins).

Time needed: about 1 h 15 min (transfer and build 15 min, P1 G3 15 min, P2 G3 30 min, copy back 10 min).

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
| `src/mission_nav/` | Our six packages (incl. the `transfer_interfaces` copy) and `tools/g3_compute.py` |
| `src/lite3_interfaces/` | Shared contract messages our packages build against |
| `docs/mission_nav/plans/` | This guide and the P1/P2 plans, to read on the robot |

Not needed on the robot: perception code, bags, `build/`, `install/`.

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

## Step 2. Unpack, check and build (Group 9 computer)

```bash
ssh user@192.168.10.79
tmux new -s session                 # keeps running if SSH drops; Ctrl+B C opens a new window
mkdir -p ~/lite3_ws && cd ~/lite3_ws
tar xzf ~/lite3_session_<commit>.tar.gz
```

Checks. Stop at the first failure and send me the output:

```bash
echo $ROS_DISTRO                    # must be: humble
echo $ROS_DOMAIN_ID                 # must be: 9
echo ${ROS_LOCALHOST_ONLY:-unset}   # must be: unset (or 0)
ros2 topic list | grep -E "livox|leg_odom2|imu/data|simple_cmd|cmd_vel"
ros2 pkg list | grep -E "^(slam_toolbox|pointcloud_to_laserscan|twist_mux|transfer_interfaces)$"
ros2 interface show transfer_interfaces/msg/MotionSimpleCMD   # only if the line above lists it
df -h ~                             # at least 2 GB free
```

- If `ROS_DISTRO` is not `humble` (the handout said the robot side was Jazzy in Lab 3), stop. Our code and the P1 results are for Humble.
- If `slam_toolbox`, `pointcloud_to_laserscan` or `twist_mux` is missing, stop. Installing them needs `sudo apt` on the Group 9 computer, which needs your go-ahead first.
- If the robot's `transfer_interfaces` is listed, `ros2 interface show` must print exactly `int32 cmd_code`, `int32 size`, `int32 type`.

Build (about 2-5 min on the NUC):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common transfer_interfaces
source install/setup.bash
```

Every new tmux window needs `cd ~/lite3_ws && source install/setup.bash`.

## Step 3. P1 G3: compute and live checks (robot standing on the floor, no motion)

Our software sends nothing to the robot in this step (robot output is off by default). Do not run `lite3_auto`.

1. Robot powered and standing still on open, flat floor (lab start-up steps in the handout, section 4.1).
2. **Tape-measure** the height of the lidar's centre above the floor. Expected 0.40-0.45 m. Write it down.
3. Nobody within 2 m of the robot for the first 30 s (floor recording). Then run:

   ```bash
   cd ~/lite3_ws && python3 src/mission_nav/tools/g3_compute.py --floor-bag
   ```

   It takes about 7 min, hands-off. It prints `OK`/`OVER` for mission_nav memory (target under 1.5 GB) and total used memory (target under about 5 GB), and writes everything to `~/g3_<date>_<time>/`.
4. Optional (your call): walk the robot with the vendor remote for one minute during the snapshots to load SLAM. Note whether you did.

This run includes the P2 nodes (twist_mux, locomotion manager with output off). They count towards the mission_nav total, so the figure is slightly pessimistic for P1.

## Step 4. P2 G3: lifted test

Follow `PLAN_P2_MISSION_NAV.md`, sections "Before G3 and G4" and "G3 procedure", steps 1-14. Short version:

- Robot **on its stand, legs off the ground**, you holding the remote, ready to E-stop. Phone video of the legs with the terminal in view.
- Window 1: `ros2 launch lite3_mission mission_nav.launch.py robot_output:=true slam:=false`; check the line `robot output ENABLED`.
- `lite3_auto`, then: lock released (window 3), slow forward (window 4), lock on, source stopped, lock publisher stopped (3 s timeout), gait switches by `set_gait` (2 = RUG, 0 = REG, 1 = stairs must be refused), the two soft emergency stop codes, manual mode, App topic names, our stream stopping.
- Finish with `lite3_manual`.
- Never type any `/simple_cmd` code other than the two stop codes in step 10. No AI, jump or stunt codes, and no AI sub-modes on the controller (organiser rule).
- The soft emergency stop may make the robot drop its posture on the stand. Recover with the App (Stand/Sit) before continuing, and note how.

## Step 5. Copy the results back (VC 9A, then laptop)

On VC 9A:

```bash
mkdir -p ~/robot_results
rsync -avP user@192.168.10.79:~/g3_* ~/robot_results/      # P1 G3 folder incl. the floor bag (about 150 MB)
```

On the dev laptop (WSL):

```bash
mkdir -p ~/bags && rsync -avP user@192.168.10.109:~/robot_results/g3_* ~/bags/
```

Keep the phone video on your phone or laptop; I only need the numbers from it.

## Step 6. What to send me

- The output of the Step 2 checks (or the first failure).
- P1 G3: `summary.txt` (paste it), the tape measurement, whether you walked the robot, where the folder is on the laptop.
- P2 G3: for each of steps 4-7, the delay and whether it stopped; step 8 gait results and whether `send_moving_mode` or `heartbeat_enabled` were needed; step 9 answer; which stop code acted and how you recovered; what manual mode did; App topic names; what happened when our stream stopped; the robot's state at start (AI on or off).

I then log P1 G3 and G4 (P1 gate) and P2 G3, and give you G4 (on the floor) next.

## If something goes wrong

| Problem | Do |
|---|---|
| Legs keep moving | E-stop on the remote; Ctrl-C window 1 and window 4; `lite3_manual` |
| No robot topics on the Group 9 computer | `echo $ROS_DOMAIN_ID` is 9; ask the instructor or Group 10 before anyone restarts the System Computer (`lite3.service`) |
| `set_gait` says `not_stopped` with the legs still | Wait 1 s with no source running, try again; send me the window 1 log |
| `set_gait` says `output_disabled` | Window 1 was launched without `robot_output:=true` |
| Build fails | Send me the first error; do not install anything |
