# Robot session guide: stairs crossing without the ToF

For Luke. Work through the parts in order. You run every step that moves the robot; I read the logs with you.

- **Branch:** `mission_nav/mission-start`, the head I name at the start of the session (after 25 Nov: later than `da8c483`). The commit is printed by the deploy step; write it down.
- **Goal of the next session: a stairs crossing that works.** Nothing else. The robot is placed by hand in the cell before the stairs and explores nothing (Part C). A run through the whole arena comes only after three crossings (Part C5).
- **You need:** the remote, a spotter, a tape measure, the practice arena with the stairs, RViz on the laptop, and either the Ethernet cable with its USB adapter or the USB Wi-Fi adapter (Part A step 3).
- **What has run on the robot (25 Nov):** deploy over Wi-Fi, the auto-mode test (Part A2: worked), and two runs that Nav2 stopped before the stairs. **The crossing itself has never run on the robot**: it is tested on the desktop only, in simulation and against stand-ins. `UNVERIFIED` marks what the robot has still to show.
- **Not in this session** unless you say so: terrain, pipe, curtain and covered-lidar tests (G2, G3, G7, G8 in `PLAN_P5_MISSION_NAV.md`).

Connecting, the two robot terminals, auto and manual mode, and the `rr` table are as in `SESSION_GUIDE_V63.md` ("Quick reference"). The lines you need are repeated here.

## Stopping the robot

| Situation | Do this |
|---|---|
| Anything unsafe on flat floor | Remote: stand/sit button. It works even while our software runs |
| Anything unsafe **on the stairs** | `rr stop` first: the robot stops and stays standing, still in the AI gait. What stand/sit does on a step in the AI state is UNVERIFIED; the spotter decides |
| Stop and hold still | `rr stop` |
| You want to drive it yourself | `rr manual`, then `lite3_manual` (terminal 2), then the remote |
| SSH has dropped | Use the remote. The software keeps running on the robot; reconnect and type `rr status` |

---

## Part A. Deploy

1. On the laptop, in WSL (needs internet, so do it before you go):

   ```bash
   cd ~/hegotthatdawginhim
   git fetch origin
   git checkout mission_nav/mission-start
   git pull --ff-only
   git log --oneline -1
   ```

   Expect `89093bb` or a later commit.

2. Check that this is not set on the laptop (it is for desktop test runs only):

   ```bash
   echo "stagger: '${LITE3_START_STAGGER_S:-}'"
   ```

   Expect `stagger: ''`. If it shows a value: `unset LITE3_START_STAGGER_S`, and remove it from `~/.bashrc` if it is there.

3. Power-cycle the robot and wait one minute. **From now until our software has started once (Part A2's script, or `rr up`), do not type `lite3_auto`, `lite3_manual` or the `ros2 topic pub` line.** The lab's bridge copies the settings of the first program that publishes `/simple_cmd` after a power cycle; if one of those lines comes first, our software is cut off from the robot until the next power cycle (found 25 Nov: a warning `requesting incompatible QoS ... DURABILITY`, and the robot ignores us). Stand the robot up with the remote only. Then connect the laptop one of two ways. Either way you end with the robot's address in `R`, which every laptop command below uses. **Set `R` again in each new laptop terminal.**

   **Way 1: Ethernet cable** (used on 24 Nov; steadier, use it if you can). Cable from the robot's switch to the USB Ethernet adapter, Windows name `Ethernet 3`, fixed address `192.168.1.200/24`, VirtualBox Host-Only adapter disabled. In WSL:

   ```bash
   R=192.168.1.79
   ping -c 2 $R
   ```

   If it fails: check the cable and that `Ethernet 3` still has `192.168.1.200` (`ipconfig` in PowerShell). If Windows renamed the adapter (different USB port), set the address again on the new name in an **administrator PowerShell**:

   ```powershell
   Disable-NetAdapter -Name "VirtualBox Host-Only Network" -Confirm:$false
   Set-NetIPInterface -InterfaceAlias "<adapter name>" -AddressFamily IPv4 -Dhcp Disabled
   New-NetIPAddress -InterfaceAlias "<adapter name>" -IPAddress 192.168.1.200 -PrefixLength 24
   ```

   **Way 2: Wi-Fi with the USB network adapter** (used on 25 Nov: the deploy and the whole session ran over it; 1 GB of bags came back at about 3 MB/s). The laptop's built-in `Wi-Fi` joins `RI_network` (it gets a `192.168.20.x` address) and reaches the robot through the lab router; the USB adapter (ASUS USB-BE92; Windows called it `Wi-Fi 3` on 25 Nov, `Wi-Fi 2` before) stays on `SUTD_Wifi` for internet. The robot's address on this side is different. In WSL:

   ```bash
   R=192.168.10.79
   ping -c 2 $R
   ```

   If it fails, in PowerShell:

   ```powershell
   netsh wlan show interfaces
   ```

   - `Wi-Fi` is not on `RI_network` (Windows moves it to `SUTD_Wifi` when the lab router drops):

     ```powershell
     netsh wlan connect name="RI_network" interface="Wi-Fi"
     netsh wlan set profileparameter name="SUTD_Wifi" interface="Wi-Fi" connectionmode=manual
     ```

   - `Wi-Fi` is on `RI_network`, `ping 192.168.20.1` answers, but the robot does not: Windows has forgotten the route to the robot's subnet. In an **administrator PowerShell**:

     ```powershell
     New-NetRoute -DestinationPrefix 192.168.10.0/24 -InterfaceAlias "Wi-Fi" -NextHop 192.168.20.1 -RouteMetric 1
     ```

   - `RI_network` is not in the list (`netsh wlan show networks interface="Wi-Fi"`): the lab router is down. Wait, or use the cable.

   On Wi-Fi, expect drops (three on 21 Nov). A drop does not stop the robot: the software runs on the robot, and `rr` commands are short. But while the link is down you cannot type `rr stop`, so **the remote is the only stop**; the spotter must know this. After a drop, reconnect, set up the terminal again and type `rr status`. Other teams share `RI_network`: every robot terminal must show `ROS_DOMAIN_ID` 9 (`echo $ROS_DOMAIN_ID`), and RViz on the laptop needs `export ROS_DOMAIN_ID=9` too.

   Do not mix the two ways in one session: with both connected, check which address answers and use that one for every terminal.

4. Deploy (one command; it retries the copy by itself on a slow link):

   ```bash
   cd ~/hegotthatdawginhim
   ROBOT=user@$R bash src/mission_nav/tools/deploy_robot.sh
   ```

   Expect four lines `1/4` to `4/4`, and `ALL PASS` above the last one. Note the commit shown after `1/4 archive`.

   The build takes longer than on 24 Nov: the internal interfaces changed (`CrossTerrain.action`, `ClearLidar.action`, new fields in `NextGoal.srv`) and are rebuilt on the robot.

5. Open two robot terminals. In each (paste the ssh line alone and wait for the prompt `user@group9`):

   ```bash
   ssh -o ServerAliveInterval=5 -o ServerAliveCountMax=12 user@$R
   ```

   ```bash
   cd ~/mn_ws_p3 && source install/setup.bash
   alias rr='bash src/mission_nav/tools/run_robot.sh'
   echo "stagger: '${LITE3_START_STAGGER_S:-}'"
   rr status
   ```

   Expect `stagger: ''` and `stack NOT running`.

6. **If the build, or the first `rr up`, complains about a message type** (for example `CrossTerrain`, `ClearLidar`, `NextGoal`, "type support", "has no attribute"): in a robot terminal, with the stack down,

   ```bash
   rr down
   cd ~/mn_ws_p3 && rm -rf build install log
   ```

   then run the deploy line of step 4 again from the laptop, and `source install/setup.bash` again in both robot terminals.

## Part A2. Auto-mode command test (flat floor, 5 minutes)

**Why:** everything after this needs the robot to obey our velocity commands in auto mode, and this is the first run of the newly deployed build. Run it **first after the power cycle, before any `lite3_` alias** (Part A step 3): it is also what sets the bridge right. If the script prints `requesting incompatible QoS`, stop it with Ctrl-C, power-cycle the robot and start again. It is the same test as Part 2, run B, of 24 Nov (the script's part D), which passed then: the 2 s probe moved the robot 0.18 m. It sends no gait code and does not enter the AI state.

Robot standing on the flat floor, 2 m clear ahead, App connected, remote in hand. In terminal 1:

```bash
python3 src/mission_nav/tools/sim_data_session.py --out ~/session_auto_$(date +%m%d_%H%M) --parts D
```

The script takes the robot through **manual, auto, manual**. At each step it waits for you to switch the mode, asks what the App shows and whether the sticks drive, then sends a 2 s pulse of 0.1 m/s by itself and measures whether the robot moved.

- When it says "Run lite3_manual": type `lite3_manual` in terminal 2, then press Enter in terminal 1.
- When it says "Run lite3_auto": in terminal 2 run the line below, wait for it to finish (3 s), then press Enter in terminal 1.

  ```bash
  ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"
  ```

**Pass:** the table ends `AUTO MODE WORKED` (the pulse moved the robot about 0.2 m in auto, and not in manual), with the sticks not driving in auto. Write down the table.

| Result | Do this |
|---|---|
| `AUTO MODE WORKED` | Go on to Part C |
| `AUTO MODE DID NOT WORK` | **Stop here** and send me the table. The stairs run cannot work |
| The script stops with an error about a message type or the launch | Part A step 6, then run it again with a new `--out` folder (it refuses a folder that already has files) |

Not tested here: velocity commands in the AI state. That first happens on the stairs (Part F).

## Part B. What is different from 24 Nov

| You will notice | Why |
|---|---|
| At `rr go` the App shows REG low speed and the robot stands about 3 s before it moves | The software requests the ordinary gait itself at every `rr go`. A gait set by hand before is overwritten. Do not send `set_gait` before a run |
| `{gait: 2}` is now **high step**, not the obstacle gait of 24 Nov | Used by the software only for terrain cells. Not needed today |
| `rr up` may take up to 5 s longer | Nav2 start-up waits for its lifecycle manager |
| The rear legs may brush walls on tight turns | Nav2's footprint is back to 0.57 m, the body alone (your decision, 25 Nov, after Nav2 refused to move in the cell before the stairs). The rear legs' reach is not in it |
| Between cells the robot walks at **0.3 m/s**, three times as fast as before | Your decision, 25 Nov. Not yet simulated or run at that speed: stand closer with the remote. On the stairs it still walks at 0.1 m/s. In the stairs-only run of Part C it hardly walks at all |
| Near the line-up point the robot no longer waits for Nav2 | Within 0.3 m of it, the stairs behaviour turns and steps onto the point itself; no blind back-up there |
| A run ends `exploration ended short: N cells seen but not reached ...` | Replaces `exploration complete` when cells are left; each cell is listed |
| At the stairs the robot no longer ends `no ToF data`: it tries to cross | Part C |

## Part C. The stairs run

### Safety and stop rules (read these to the spotter)

1. **Spotter at the stairs, one hand on the remote, for every attempt.** A second person at the laptop with `rr stop` typed and ready.
2. **KNOWN BLIND SPOT: the robot cannot always tell a wall from the stairs.** Its wall check cannot see anything nearer than 0.45 m, and a wall at the side of the cell is only 0.46 to 0.48 m from where the robot lines up. If the robot stands a few centimetres too near, it sees no wall and walks into it in the AI gait. So:
   - give the stairs hint **only for the true stairs cell**; count the cells twice;
   - before the run reaches the stairs, check in RViz that the side the robot will line up at shows no wall;
   - **stop at once (`rr stop` or the remote) if the robot lines up facing a wall.**
3. **A refusal ends the run `PAUSED`.** If the robot refuses to climb (`wall ahead, not a step`, `no scan to confirm the step`, `could not turn to the stairs`, `could not square up`), it stops where it is, in REG low speed, and waits for you; it no longer goes on to another side by itself. Tell me the line before `rr go`. After `rr go` it gives that side up and tries only another side that the map shows open, if there is one.
4. **Stop at once if the robot drifts towards an edge of the stairs or the platform, or pitches hard.** It rolled over at 69 degrees on 20 Nov; the software stops by itself only at 46 degrees (0.8 rad), and climbing was measured at 33 to 38 degrees.
5. **Stop at once if the robot is down the stairs, level, and walks past the middle of the cell after the stairs.** The end of the stairs is judged from body pitch alone, with no check ahead. If the level floor is not recognised, the software stops by itself only 12 s (1.2 m commanded) after the body first tilted down, with `no level floor after the descent`; in simulation that is about 0.05 m before the robot's front reaches the far side of that cell. Do not wait for it. If the body never tilts down by 0.15 rad, only the 30 s limit stops it.
6. **The AI gait is allowed only from the cell before the stairs to the cell after.** Note where it switches on and where it switches off (App, and the spotter's eye) on every attempt.

### C1. Stairs-only run: place, start, mark the stairs

The robot starts **in the cell before the stairs** and explores nothing else. That cell is then the start cell `(0, 0)`, the stairs are `(1, 0)` and the cell after them `(2, 0)`. A lab-only settings file allows just these three cells; it is on the robot since 25 Nov. Check it is there (terminal 1):

```bash
cat ~/mn_logs/overrides_stairs_only.yaml
```

It must read as below. If it is missing, make it again with an editor (`nano ~/mn_logs/overrides_stairs_only.yaml`) or ask me to write it:

```yaml
exploration:
  ros__parameters:
    allowed_cells_set: true
    allowed_cells: [0, 0, 1, 0, 2, 0]
    stairs_refused_within_m: 0.0
```

1. With the remote (manual mode), put the robot at the **centre of the cell before the stairs, facing the stairs squarely, standing up and still**. Where it stands now becomes the line-up point, so take care over it: a tape from each side wall helps.
2. Start our software first (terminal 1):

   ```bash
   rr up mission_overrides:=$HOME/mn_logs/overrides_stairs_only.yaml
   ```

   Expect `READY` with `robot output ENABLED`, `arena frame published`, `Nav2 active`. If `NOT READY`: the robot must stand completely still; `rr restart mission_overrides:=$HOME/mn_logs/overrides_stairs_only.yaml`.

3. Then auto mode (terminal 2). Check the App shows auto.

   ```bash
   ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"
   lite3_auto
   ```

4. Record and mark the stairs (terminal 1):

   ```bash
   rr rec stairs1
   rr stairs 1 0
   ```

   Expect `stairs in cell (1, 0)` and `keepout mask published: cells [(1, 0)]`. **Do not start if the keepout line is missing.**

5. RViz on the laptop if you use it (`export ROS_DOMAIN_ID=9`; Fixed Frame `map`; Map `/map` with Durability Transient Local; LaserScan `/mission_nav/scan`; TF).
6. Tell me "ready". I check the log, the settings and the bridge from the laptop. Then:

   ```bash
   rr go
   ```

   Expect `success=True` or a blank line. The robot stands about 3 s in REG low speed. It should then go straight into the crossing with `at the line-up point for the stairs in cell (1, 0): no Nav2 approach`. If instead it starts to walk away, or backs up, `rr stop` at once and tell me.

### C2. What the robot does, stage by stage

The robot keeps out of the stairs cell and explores everything else on its side first. It goes to the stairs **only when nothing else is left on its side**. `rr status` shows the last log lines; the lines to look for are below. The stages inside the crossing are not logged one by one: recognise them by what the robot does.

| Stage | What you see | Log line (`rr status`) | If not |
|---|---|---|---|
| 1. Approach | In the stairs-only run: none, it already stands there (`at the line-up point for the stairs in cell (1, 0): no Nav2 approach`). In a full-arena run: Nav2 walks it to the centre of the cell before the stairs, and the stairs behaviour takes over within 0.3 m | `next goal: line up ... m away to cross the stairs in cell (2, 1)`, `lining up for the stairs in cell (2, 1)` | `stairs stairs_approach failed for cell (2, 1)` (Nav2 could not get there; it may try again), or it never goes: `rr status`, tell me |
| 2. Line up | Turns to the crossing direction; sidesteps onto the centre line and shuffles forward or back along it (at most 0.08 m/s) until it stands **0.05 m behind** the line-up point (the cell centre), to 0.03 m: expect a small step back; then squares up on the map heading, to 0.03 rad (1.7 degrees) | `stairs_start: crossing the stairs in (2, 1)`, state `ON_STAIRS`, `stairs crossing started` | Takes over 15 s: ends `could not turn to the stairs` or `could not square up`, `PAUSED`. **Now look: is it facing the stairs, and no wall? If not, `rr stop`** |
| 2b. Centre between the rails (new 2026-11-25, desktop; simulated only) | Sidesteps (at most 0.08 m/s) until it stands in the middle between the two sides of the stairs as the lidar sees them 0.60 to 0.90 m ahead, to 0.03 m. Up to 0.25 m of sidestep; in simulation it was 0.16 m. Skipped after 1 s if it does not see two sides 0.60 to 1.05 m apart | `centred between the sides of the stairs`, or `no stairs sides in the scan: position from the map` | `stairs crossing ended: could not centre between the rails` after 15 s; no gait change happened. **If the sidestep goes towards a rail instead of away from it, stop the robot and tell me.** To switch the step off: `rail_centre_enabled: false` in `locomotion.yaml` (`stairs_behaviour`), rebuild not needed with a symlink install, restart the stack |
| 3. Wall check | Stands still for about 0.3 s: three clear readings of the lidar slice, no wall within 0.68 m straight ahead | none if it passes | `stairs crossing ended: wall ahead, not a step`, or after 3 s `no scan to confirm the step`. No gait change happened; the run ends `PAUSED` with `fault: stairs crossing in (2, 1) failed: ...`. Stop rule 3 |
| 4. Gait switch | Stands 1.5 s; App changes to the AI gait (enter AI, then AI basic gait one second later); SLAM is paused; stands 2.5 s more | `set_gait 1: sent` | `stairs_gait refused: ...`, `stairs_gait: no reply`, `pause_slam refused: ...`: ends `PAUSED`, possibly already in AI. See C3 |
| 5. Climb | Walks straight at 0.1 m/s holding its heading: three steps up, the platform, three steps down. It does **not** stop on the platform. The end is judged from pitch alone: tilted one way (up), then the other way (down), then level for 0.5 s | none while climbing | Aborts: `heading error N deg` (over 0.2 rad, 11 degrees), `pitch N deg` (over 0.8 rad), `timeout after 30 s`, `no level floor after the descent` (12 s after it first tilted down). See C3. Stop rules 4 and 5 |
| 6. Finish | Walks on 0.20 m, stands 1.5 s; App back to REG low speed (exit AI, then REG low); SLAM resumed; stands 2.5 s; then explores on from the cell after the stairs | `set_gait 0: sent`, `stairs crossing done: success`, `stairs_done: stairs in (2, 1) crossed`, state `EXPLORING` | `normal_gait refused: ...`, `normal_gait: no reply` (after 10 s), `resume_slam refused: ...`: ends `PAUSED`, possibly still in AI. C3 step 3 |

In simulation the climb (stage 5) took about 18 s and the robot stopped 0.06 m short of the next cell's centre and, with the centring of stage 2b, 0.06 m to the side (0.16 m without it).

**Known weak point after the stairs (simulation, 2026-11-25):** in 5 of 6 simulated runs Nav2 refused to move the robot out of the cell after the stairs (`final cell goal failed` twice, then `PAUSED`, or the same for an ordinary goal). The place where it can turn there is about 0.1 m square: the stairs cell behind is closed to Nav2 and the walls are mapped thicker than they are. If the robot stands still in the cell after the stairs with `detected collision ahead` in `rr status`, that is this; record where it stands (distance to the wall ahead and to each side) and stop the run.

After the crossing let it explore on until it stops by itself (`exploration ended short ...`, `final cell reached: stopped`, or `PAUSED`), unless a stop rule applies. Then:

```bash
rr status
rr recstop
```

Once in the session, while the robot is walking on the flat: `rr cpu`.

### C3. If the climb aborts, or you stopped it on the stairs

The robot stops where it is, **stays in the AI gait**, and the run ends `PAUSED` with `fault: stairs crossing in (2, 1) failed: <reason>`. Our software holds it still. The same holds after `rr stop` during the climb. SLAM mapping may still be paused.

1. Spotter steadies the situation first. Write down the reason line and where the robot stands.
2. Take over (as found on 24 Nov: `rr manual` alone does not give the sticks back):

   ```bash
   rr manual
   ```

   then in terminal 2:

   ```bash
   lite3_manual
   ```

   then drive it off the stairs with the remote, in the AI gait, to a flat cell. On 21 Nov the sticks drove the robot in the AI state; switching from auto to manual while in AI is UNVERIFIED. If the sticks do nothing, the spotter lifts the robot off or uses stand/sit.

3. **Leave the AI state.** Robot standing still on the flat:

   ```bash
   rr stop
   ros2 service call /mission_nav/set_gait lite3_mission_nav_interfaces/srv/SetGait "{gait: 0}"
   ```

   Expect `success=True` and the App no longer showing AI (it is refused with `error='manual'` until `rr stop`). If the App still shows AI, tell me before doing anything else; the robot cannot be put in auto mode while in AI (motion host manual; UNVERIFIED on our robot).

   If you forget this step: the software now remembers the AI state across `rr down`, `rr restart` and `rr up` (`rr status` shows `AI state: ON`, `rr down` warns), and the next `rr go` sends exit AI before REG low speed. It knows only what it commanded itself: if you leave AI with the App or the remote, or power-cycle the robot, it is not told. A power cycle clears the memory (it is kept in `/tmp` on the robot).

4. The attempt is over. `rr recstop`, then start the next one from the start cell (C4). Do not resume this run with `rr go`: the map near the stairs was made with mapping paused and the robot moved by hand.

### C4. Next attempt

Drive the robot with the remote back to the centre of the cell before the stairs, facing them, standing and still, App not showing AI. Then:

```bash
rr restart mission_overrides:=$HOME/mn_logs/overrides_stairs_only.yaml
```

then auto mode again (terminal 2: the pub line, `lite3_auto`), and

```bash
rr rec stairs2
rr stairs 1 0
rr go
```

`rr restart` clears the map and the stairs hint, so the hint is sent again each time. Third attempt: `stairs3`. After each attempt I copy its bag to the laptop and, once checked, clear it from the robot.

### C5. Full-arena run (only after three crossings worked, and only if you say so)

Robot on the arena's start cell, facing the marked direction. As C1, with these differences: `rr up` with no settings file; the stairs cell counted from the start cell (on 25 Nov it was `2 1`: first number forward, second number left); the robot explores every other cell on its side first, at 0.3 m/s, and goes to the stairs only when nothing else is left.

Known from 25 Nov and not fixed: in the cell before the stairs Nav2 refused every move with the 0.585 m footprint (now 0.57 m, untested); exploration took the stairs cell for the arena's final cell and said `exploration complete`; and under heavy load on the robot computer Nav2 lost the robot's position and its recovery backed the robot up blind into a wall. **Stop at once if the robot reverses towards a wall.**

## Part D. What to measure and record

These are things the desktop could only check in simulation. Tape measure, before the first attempt:

| Measure | Why | Value |
|---|---|---|
| Distance from the centre of the cell before the stairs to the first riser | The software assumes the first riser is at the stairs cell's side: 0.51 m from the centre, 0.56 m from where the robot stands for the check. UNVERIFIED | |
| Free space behind the robot when it has stepped back 0.05 m in the cell before the stairs | The rear legs reach 0.435 m behind the robot's centre; about 0.025 m is left to a wall behind. UNVERIFIED | |
| Height of each step | 15 cm bottom, 12 cm the others (you, 21 Nov): confirm | |
| Tread depth | UNVERIFIED | |
| Platform length (along the crossing) and width | UNVERIFIED; robot body 0.57 m | |
| Is there a wall, a rail or nothing at each side of the stairs and of the line-up cell? | The blind spot | |

For each attempt (the bag has the rest: I read pitch from `/imu/data`):

| | Attempt 1 | Attempt 2 | Attempt 3 |
|---|---|---|---|
| Bag name, stairs cell, cell climbed from | | | |
| Line-up: facing the stairs, centred? Offset by eye (cm) | | | |
| Wall check passed (it went on to the gait switch)? | | | |
| Where AI switched **on** (cell) | | | |
| Climb time, first step to stop (s; limit 30, simulation about 18) | | | |
| Did it stop on the platform? (it must not) | | | |
| Contact with walls, rails or edges | | | |
| Where it stopped after the stairs: cm short or past the next cell's centre, cm to the side, heading by eye (simulation: 0.04 m short, 0.13 m to the side) | | | |
| Where AI switched **off** (cell) | | | |
| RViz, when mapping resumes: does the robot jump in the map? By how much (simulation about 0.2 m) | | | |
| What it did next, and the state at the end (`rr status`) | | | |
| Any stop you made, and why | | | |

From the bags I will report: pitch while standing still before the climb (24 Nov: -0.5 to -0.7 degrees), the largest pitch up and down on the stairs (the exit needs more than 0.15 rad, 8.6 degrees, each way from the standing value, and then within 0.05 rad of it for 0.5 s), and the crossing time.

Bring back (laptop, WSL; run again until it finishes):

```bash
mkdir -p ~/bags/robot_session_stairs
rsync -avP user@$R:~/mn_logs/ ~/bags/robot_session_stairs/
rsync -avP user@$R:'session_auto_*' ~/bags/robot_session_stairs/
```

That holds a bag for every attempt, the `rr cpu` file and the launch logs. If the link is slow, logs first:

```bash
rsync -avP --include='*.log' --include='*.txt' --exclude='*/' --exclude='*.db3*' user@$R:~/mn_logs/ ~/bags/robot_session_stairs/
```

## Part E. Pass criteria for the session

Three attempts. For each, all of:

1. The step check passed (the robot went on to the gait switch at the true stairs).
2. The crossing ended after the descent, not on the platform.
3. No contact with walls or edges.
4. AI on in the cell before the stairs and off in the cell after.
5. The state at the end is recorded (`EXPLORING` on from the cell after, then how the run ended).

An attempt you stopped, or that aborted, counts as failed; record the reason. This is the P4 full-crossing HUMAN test (G7) on the ToF-free path; I log the result in the history.

## Part F. Not covered, not verified

- Sidestepping and moving along the line in REG low speed: never tried on the robot.
- SLAM heading accuracy at the line-up: the robot squares up on the map heading, to 0.03 rad; how true that heading is on the robot is UNVERIFIED.
- The wall-check blind spot (stop rule 2): since 2026-11-25 the robot stands 0.05 m behind the line-up point, so a wall on the cell side reads 0.51 to 0.53 m instead of 0.46 to 0.48 m, clear of the 0.45 m blind zone by about 3 cm at the worst line-up error; exploration no longer offers a side the map shows as walled; and any refusal ends `PAUSED`. All unit-tested only: the stop rule stays. SLAM's own position error at the line-up is UNVERIFIED and could still use up the margin.
- The descent limit (stop rule 5) and the AI-state memory (C3 step 3): unit-tested and simulated, never run on the robot. The 1.2 m is commanded distance; how far the AI gait really walks per metre commanded on the stairs is UNVERIFIED.
- If the map shows a wall on every reachable side of the stairs cell (for example the steps mapped as a wall), the stairs are no longer tried at all and the run ends `exploration ended short`. Tell me if that happens: `stairs_walled_sides: true` in `mission_nav.yaml` brings back the old rule (walled sides last).
- Whether the robot obeys our velocity commands in the AI state in auto mode: I found no record of it (spec 2.7 marks it UNVERIFIED). If the App shows AI and the robot does not walk at stage 5, it ends `timeout after 30 s`: tell me.
- The AI codes sent by the stairs gait request, the 1 s pause between them and the cell rule (P4 G6) have not run on the robot.
- Descent pitch over 0.15 rad on the real stairs; the AI gait's body sway against the 0.05 rad "level" limit.
- The climb abort uses absolute pitch (0.8 rad), the exit pitch relative to the start of the climb.
- The position shift when mapping resumes (about 0.2 m in simulation): the final cell after the stairs was reached only in some simulated runs, and the simulated robot stopped 0.10 m short of the final cell's edge.
- Nav2's back-up recovery still reverses 0.15 m without seeing behind when a goal fails.
- The stairs are crossed once, one way. A hint for a cell the robot already stands in is not tested.
- New since the guide was first written (desktop, 2026-11-25; simulated only): `tof_node` is no longer started; in the final cell the robot turns to face the opening before it stops; the cell behind a curtain is treated as terrain. None of it should show before the stairs.
- Terrain, pipe, curtain and covered lidar need hints and have their own procedures (G2, G3, G7, G8 in `PLAN_P5_MISSION_NAV.md`): not part of this run unless you say so. Without a hint an unhinted terrain cell is walked onto in REG low speed: `rr stop` before the robot steps onto terrain.

## What to tell me afterwards

1. The commit from the deploy step, whether Part A step 6 was needed, and the Part A2 table.
2. The Part D measurements and the table.
3. Every stop, refusal or abort line, in the order they happened.
4. Anything that looked wrong, in your own words.
