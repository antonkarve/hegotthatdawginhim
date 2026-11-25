# Robot session guide: auto mode, manual hand-over, first run under the v6.3 rules

For Luke. Work through the parts in order. Every command is short and runs on the robot itself, so a slow or dropped link only delays what you see, not what the robot does.

- **Branch:** `mission_nav/mission-start`. The commit is printed by the deploy step; write it down.
- **You need:** the remote, a spotter, 2 m of clear flat floor, and later the practice arena.
- **Not in this session:** crossing the stairs. The ToF sensor is not mounted, so the robot cannot cross by itself (Part 4 explains what it does instead).

## Stopping the robot

| Situation | Do this |
|---|---|
| Anything unsafe | Remote: stand/sit button. It works even while our software runs |
| Stop and hold still | `rr stop`, then auto mode (terminal 2) so the sticks stay off |
| You want to drive it yourself | `rr manual`, then `lite3_manual` (terminal 2), then the remote |
| SSH has dropped | Use the remote. The software keeps running on the robot; reconnect and type `rr status` |

## Quick reference

Terminal 1 runs `rr`; terminal 2 changes the robot's mode. Both are ssh sessions on the robot.

**Connect** (laptop, WSL). Paste this line on its own and wait for the prompt `user@group9` before pasting anything else; if ssh drops, the next lines would run on the laptop.

```bash
ping -c 2 192.168.1.79                                                 # is the cable link up?
ssh -o ServerAliveInterval=5 -o ServerAliveCountMax=12 user@192.168.1.79   # open a robot terminal
```

**Set up each robot terminal** (two separate lines: an alias only works from the next line on):

```bash
cd ~/mn_ws_p3 && source install/setup.bash                 # use the deployed code, not the older ~/hegotthatdawginhim
alias rr='bash src/mission_nav/tools/run_robot.sh'         # the rr shortcut (terminal 1)
```

**Robot mode** (terminal 2). `rr manual` and `rr stop` do not change the robot's mode; these do. The App's Auto Mode switch did not work (24 Nov).

```bash
# Auto mode (our software drives, sticks off): the pub line, wait 3 s, then lite3_auto. Check the App shows auto.
ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"
lite3_auto
# Manual mode (the remote drives):
lite3_manual
```

**Gait.** Since 2026-11-25 the software sets the gait itself: at every `rr go` it requests the ordinary gait (`{gait: 0}`: REG low speed, `normal_gait_code` in `locomotion.yaml`) and waits 3 s before the first goal, so a gait set by hand before `rr go` is overwritten. `{gait: 2}` is now the **high-step** gait, which the software uses only to cross a terrain cell. To run a whole attempt in another gait (as the obstacle gait on 24 Nov), `normal_gait_code` must be changed before deploying; say so before the session.

By hand, robot standing still, only for tests outside a run:

```bash
ros2 service call /mission_nav/set_gait lite3_mission_nav_interfaces/srv/SetGait "{gait: 0}"   # ordinary gait; {gait: 2} is high step
```

Expect `success=True`; then check the App still shows auto.

**`rr` commands** (terminal 1, from `~/mn_ws_p3`):

| Command | What it is for |
|---|---|
| `rr status` | State and the last log lines; `stack NOT running` when stopped |
| `rr up` | Start our software; waits for `READY`. Robot must be standing up (not sitting or lying) and still: while the body is low, the map can mark the floor as walls |
| `rr go` | Start or resume the autonomous run (robot in auto mode first) |
| `rr stop` | Pause: our software holds the robot still |
| `rr manual` | Hand over: our output off. Follow with `lite3_manual` |
| `rr restart` | New attempt: fresh map and state. Robot still on the start pose |
| `rr down` | Stop our software (zero velocity is sent first) |
| `rr stairs <i> <j>` | Practice only: mark the stairs cell; expect `keepout mask published` |
| `rr rec <name>` / `rr recstop` | Start / stop recording a bag of the run |
| `rr cpu` | Measure CPU and memory load for 10 s and save it |

**Hand-over sequence:** `rr manual`, `lite3_manual`, drive; then stand still, `rr stop`, auto mode (pub line, `lite3_auto`), gait if the App does not show it (refused with `error='manual'` until `rr stop`), `rr go`.

**`rr go` prints a blank line** (it shows only the last line of the reply); check with `rr status`.

**Copy results back** (laptop, WSL; run again until it finishes):

```bash
rsync -avP user@192.168.1.79:~/mn_logs/ ~/bags/robot_session_20261124/                                        # run logs and bags
rsync -avP user@192.168.1.79:session_auto_app2 :session_auto_code ~/bags/robot_session_20261124/              # Part 2 results
```

---

## Part 0. Before you go (needs internet)

On the laptop, in WSL:

```bash
cd ~/hegotthatdawginhim
git fetch origin
git checkout mission_nav/mission-start
git pull --ff-only
```

Expect: `Already up to date` or a list of updated files.

## Part 1. Connect and deploy (robot may stay sitting)

1. Power-cycle the robot. Wait one minute.
2. Laptop on the robot's switch by Ethernet cable (USB adapter, Windows name `Ethernet 3`, fixed address `192.168.1.200/24`, VirtualBox Host-Only adapter disabled). Check the link:

   ```bash
   ping -c 2 192.168.1.79
   ```

   If it fails, check the cable and that `Ethernet 3` still has `192.168.1.200` (`ipconfig` in PowerShell). If Windows renamed the adapter (different USB port), set the address again on the new name in an **administrator PowerShell**:

   ```powershell
   Disable-NetAdapter -Name "VirtualBox Host-Only Network" -Confirm:$false
   Set-NetIPInterface -InterfaceAlias "<adapter name>" -AddressFamily IPv4 -Dhcp Disabled
   New-NetIPAddress -InterfaceAlias "<adapter name>" -IPAddress 192.168.1.200 -PrefixLength 24
   ```

3. Deploy (one command; it retries the copy by itself on a slow link):

   ```bash
   cd ~/hegotthatdawginhim
   ROBOT=user@192.168.1.79 bash src/mission_nav/tools/deploy_robot.sh
   ```

   Expect four lines `1/4` to `4/4`, and `ALL PASS` above the last one. Note the commit shown after `1/4 archive`.

4. Open **one** terminal on the robot and set the shortcut:

   ```bash
   ssh -o ServerAliveInterval=5 user@192.168.1.79
   cd ~/mn_ws_p3
   source install/setup.bash
   alias rr='bash src/mission_nav/tools/run_robot.sh'
   rr status
   ```

   Expect: `stack NOT running`.

   If the SSH session drops at any time: run the first four lines again. Nothing on the robot is lost. The `source` line matters: the robot's `.bashrc` also loads an older workspace (`~/hegotthatdawginhim`), and Part 2's script must use the code just deployed.

## Part 2. Auto-mode test (flat floor, 10 minutes)

**Why:** on 21 Nov the robot never entered auto mode, so it ignored our commands. Everything else waits for this.

Robot standing on the flat floor, 2 m clear ahead, App connected.

The script below guides you. It takes the robot through **manual, auto, manual** in turn. At each step it:

1. tells you to switch the mode ("Run lite3_manual / lite3_auto in another window"), then waits for Enter;
2. asks what the App shows (type what you see, e.g. `auto flat`);
3. asks whether the sticks make the robot walk (push one briefly, answer `y` or `n`);
4. sends a 2 s pulse of 0.1 m/s by itself and measures whether the robot moved.

At the end it stops our software, asks about the sticks once more, and prints a table with `AUTO MODE WORKED` or `AUTO MODE DID NOT WORK`. It sends no gait code and makes no other move.

**Run A: auto from the App**

```bash
python3 src/mission_nav/tools/sim_data_session.py --out ~/session_auto_app --parts D
```

- When it says "Run lite3_manual": make sure **Settings > Auto Mode is off** in the App, then press Enter.
- When it says "Run lite3_auto": **do not type it.** Switch **Auto Mode on** in the App, then press Enter.

Write down the table.

**Run B: auto by repeated code**

```bash
python3 src/mission_nav/tools/sim_data_session.py --out ~/session_auto_code --parts D
```

- When it says "Run lite3_manual": type `lite3_manual` in a second SSH terminal, then press Enter in the first.
- When it says "Run lite3_auto": in the second terminal run the line below, wait for it to finish (3 s), then press Enter in the first:

  ```bash
  ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"
  ```

Write down the table.

**Pass:** at least one run ends with `AUTO MODE WORKED` (the pulse moved the robot about 0.2 m), with the sticks not driving in auto.

| Result | What it means |
|---|---|
| Run A works | Before every run: Auto Mode on in the App. Use that in Parts 3 and 4 |
| Only run B works | Before every run: the `ros2 topic pub` line above |
| Neither works | **Stop here** and send me both tables. Parts 3 and 4 cannot run |

## Part 3. Manual hand-over test (flat floor, 5 minutes)

**Why:** in competition a manual intervention must hand the robot to the remote and back without restarting. This is new and has never run on the robot.

Robot standing still on the flat floor, in auto mode (the way that worked in Part 2).

```bash
rr up
```

Expect within about 30 s: `READY`, and lines including `robot output ENABLED`, `arena frame published`, `Nav2 active`. The robot does not move.

If it says `NOT READY`: the robot must stand completely still for the arena frame. Run `rr restart`.

Now three checks. The robot is never told to walk in this part.

| Step | Command | Then try the sticks | Expected |
|---|---|---|---|
| 1 | (none) | Push a stick gently | Robot does **not** walk (our software holds it) |
| 2 | `rr manual` | Push a stick gently | Robot **walks** under the remote |
| 3 | `rr stop` | Push a stick gently | Robot does **not** walk again |

If step 2 fails, try once more after switching the robot to manual mode in the App, and note which was needed.

```bash
rr down
```

Tell me the result of each of the three steps.

## Part 4. First run in the practice arena

**What the robot will do:** explore every cell it can reach, keep out of the stairs cell, then go to the middle of the cell before the stairs, turn to face them and perhaps sidestep a few centimetres to centre itself. With no ToF sensor it then refuses to climb and ends `PAUSED` there. That is the expected end of this run.

**Terrain and curtains (new on 2026-11-25, simulated only, never run on the robot; test procedures G2, G3, G7, G8 in `PLAN_P5_MISSION_NAV.md`):**

- **Uneven terrain.** The software crosses a terrain cell only if it has been told about it by a terrain hint (from perception, or by hand for practice: `rr terrain <i> <j>`, cells counted from the start cell, +i forward, +j left). It then keeps Nav2 out of the cell, lines up at the centre of the cell before, switches to the high-step gait, walks straight through at 0.10 m/s and switches back. **Without a hint it knows nothing of the terrain:** the lidar sees nothing under 0.35 m, so it walks onto the terrain in the ordinary gait (REG low speed). If the arena has terrain cells and no hint will come, stop the robot with `rr stop` before it steps onto terrain and count that as the end of the run.
- **Curtains.** Without a curtain hint it treats a curtain as a wall. With a hint under 1 s old for that side (from perception, or by hand for practice: `rr curtain <i> <j> <k> <l>` keeps sending one for 3 minutes), once it has nothing else to do it lines up and walks straight through. If the curtain then covers the lidar, it stops and turns left and right until the lidar is clear. **It assumes a terrain cell behind every curtain (2026-11-25):** it switches to the high-step gait before the push, walks through at 0.10 m/s, stops in the middle of the cell behind the curtain still in that gait, and leaves that cell by a terrain crossing (straight on if that side is open) before switching back to the ordinary gait.

1. Place the robot on the start cell, facing the marked direction, square to the walls. It must be standing up (not sitting or lying) and still before `rr up`.
2. Put it in auto mode (the way that worked in Part 2).
3. Find the stairs cell's number. Cells count from the start cell `(0, 0)`: the first number goes up one per cell **forward** of the start pose, the second one per cell to the **left** (negative to the right). Example: stairs two cells ahead and one to the left are `2 1`.
4. Start the software and the recording:

   ```bash
   rr up
   rr rec run1
   ```

   Expect `READY` as in Part 3.

5. Mark the stairs (practice only: in competition this comes from perception):

   ```bash
   rr stairs 2 1
   ```

   Use your own two numbers. Expect a line `stairs in cell (2, 1)` and one `keepout mask published: cells [(2, 1)]`.

   **Do not start the run if the keepout line is missing.** It is what keeps the robot off the stairs.

6. Start the run:

   ```bash
   rr go
   ```

   Expect `success=True` and the robot walking at 0.1 m/s.

7. Watch. Use `rr status` now and then: it shows the state and the last log lines.

   **Twice during the run, while the robot is walking**, measure the computer's load (takes 10 s, changes nothing):

   ```bash
   rr cpu
   ```

   It prints the busiest processes and saves them. You do not need to read them; they come back with the logs in Part 5.

   **Stop at once** (`rr stop`, or the stand/sit button) if the robot:
   - puts a foot on the first stair;
   - heads into a wall;
   - leaves the arena.

8. The run ends by itself. Expected: the robot stands in the middle of the cell before the stairs, facing them, and `rr status` shows `stairs crossing in (2, 1) failed: no ToF data` and state `PAUSED`. It must not climb. If it puts a foot on a step, press stand/sit and tell me.

9. Try the hand-over in the arena, once:

   ```bash
   rr manual
   ```

   Drive one cell with the remote, then stand still and:

   ```bash
   rr go
   ```

   Expect: state `EXPLORING` again. It may line up for the stairs once more and pause again, or end with `exploration complete`.

10. Finish:

    ```bash
    rr down
    ```

For a second attempt: robot back on the start pose, standing still, then `rr restart` and repeat from step 4 with `rr rec run2`.

## Part 5. Bring the results back

From the laptop (resumes if the link drops; run it again until it finishes):

```bash
rsync -avP user@192.168.1.79:~/mn_logs/ ~/bags/robot_session_20261124/
rsync -avP user@192.168.1.79:session_auto_app2 :session_auto_code ~/bags/robot_session_20261124/
```

The bags are large. If the link is very slow, copy only the logs now and leave the bags for later:

```bash
rsync -avP --include='*.log' --exclude='*/' --exclude='*.db3*' user@192.168.1.79:~/mn_logs/ ~/bags/robot_session_20261124/
```

## What to tell me afterwards

1. The commit from the deploy step.
2. Part 2: the two tables, and which way of entering auto mode worked.
3. Part 3: the three stick results, and whether the App was needed.
4. Part 4: where the robot ended, any stop you made and why, and the stairs cell numbers you used.
5. Anything that looked wrong, in your own words.
