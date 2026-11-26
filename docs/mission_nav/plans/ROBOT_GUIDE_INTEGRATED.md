# Running the full stack on the robot (mission_nav and perception)

Step by step, from a powered-off robot to an autonomous run with both stacks, and back. With or without the side cameras; by Ethernet cable or by Wi-Fi.

- **Code:** branch `main`, at `f22e8af` or later (perception's `bringup.sh --no-side-cameras`, 2026-11-25).
- **Robot computer (NUC):** one workspace for both stacks, `~/hegotthatdawginhim`, a git clone of the repository. The old `~/mn_ws_p3` is no longer used.
- **`ROS_DOMAIN_ID=9`** everywhere: the robot, the laptop, any workstation.
- **One operator.** Only one person starts or stops the stacks in a session. Two navigation stacks would fight over the arena frame and `/cmd_vel`. If Anton and you are both logged in, agree who runs `bringup.sh`.
- Commands marked **(laptop)** run in WSL on the laptop. Commands marked **(robot)** run in an ssh session on the robot.
- **UNVERIFIED** marks steps that have never run on the robot.

---

## Stopping the robot

Read this to the spotter before anything moves.

| Situation | Do this |
|---|---|
| Anything unsafe on flat floor | Remote: stand/sit button. It works even while our software runs |
| Anything unsafe on the stairs | `rr stop` first: the robot stops and stays standing, still in the AI gait. What stand/sit does on a step in the AI state is UNVERIFIED; the spotter decides |
| Stop and hold still | `rr stop` |
| You want to drive it yourself | `rr manual-mode` (our output off, then manual mode), then the remote. Fallback: `rr manual`, then `lite3_manual` |
| The ssh session has dropped (common on Wi-Fi) | Use the remote. Both stacks keep running on the robot; reconnect and type `rr status` |

While the network link is down you cannot type `rr stop`: **the remote is then the only stop.**

---

## Part 1. Laptop: update the code

**(laptop)**, with internet:

```bash
cd ~/hegotthatdawginhim
git fetch --prune origin
git checkout main
git pull --ff-only
git log --oneline -1                      # note the hash: f22e8af or later
echo "stagger: '${LITE3_START_STAGGER_S:-}'"
```

- Expect `stagger: ''`. If not: `unset LITE3_START_STAGGER_S`, and remove it from the laptop's `~/.bashrc`. It is a desktop-only test setting.

---

## Part 2. Connect to the robot

Power the robot on, robot first and the NUC about a minute later (this helps the side cameras come up). Wait about one minute until ssh answers.

**After a power cycle, until `bringup.sh up` has started (Part 6), do not type `lite3_auto`, `lite3_manual` or any `ros2 topic pub` line** (`rr auto-mode` and `rr manual-mode` refuse until then). The lab's domain bridge takes its message settings from the first program that publishes after boot. If one of those goes first, our commands are rejected (`requesting incompatible QoS`) and the robot ignores them. The only fix is another power cycle.

Use one way to connect per session, and the same address `R` in every terminal.

### Way 1: Wi-Fi (RI_network)

The laptop's built-in `Wi-Fi` joins `RI_network` (it gets a `192.168.20.x` address). The robot then also reaches GitHub and the course servers. **(laptop):**

```bash
R=192.168.10.79
ping -c 2 $R
```

The first ping after the robot boots can fail; try again before changing anything. If it keeps failing, in PowerShell:

```powershell
netsh wlan show interfaces
```

- **`Wi-Fi` is not on `RI_network`** (Windows moves it to `SUTD_Wifi` when the lab router drops):

  ```powershell
  netsh wlan connect name="RI_network" interface="Wi-Fi"
  netsh wlan set profileparameter name="SUTD_Wifi" interface="Wi-Fi" connectionmode=manual
  ```

- **`Wi-Fi` is on `RI_network` and `ping 192.168.20.1` answers, but the robot does not:** Windows has forgotten the route to the robot's subnet. In an **administrator PowerShell**:

  ```powershell
  New-NetRoute -DestinationPrefix 192.168.10.0/24 -InterfaceAlias "Wi-Fi" -NextHop 192.168.20.1 -RouteMetric 1
  ```

- **`RI_network` is not in the list** (`netsh wlan show networks interface="Wi-Fi"`): the lab router is down. Wait, or use the cable.

Expect drops on Wi-Fi (three on 21 Nov). A drop does not stop the robot.

### Way 2: Ethernet cable

1. Cable from the robot's switch to the laptop's USB Ethernet adapter (Windows name `Ethernet 3`).
2. The adapter needs the fixed address `192.168.1.200/24`, and the VirtualBox Host-Only adapter must be off.
3. **(laptop):**

   ```bash
   R=192.168.1.79
   ping -c 2 $R
   ```

If the ping fails: check the cable; in PowerShell, `ipconfig` must show `192.168.1.200` on `Ethernet 3`. If Windows renamed the adapter (a different USB port), in an **administrator PowerShell**:

```powershell
Disable-NetAdapter -Name "VirtualBox Host-Only Network" -Confirm:$false
Set-NetIPInterface -InterfaceAlias "<adapter name>" -AddressFamily IPv4 -Dhcp Disabled
New-NetIPAddress -InterfaceAlias "<adapter name>" -IPAddress 192.168.1.200 -PrefixLength 24
```

On the cable alone the robot may have no route to GitHub (Part 3 handles that) or to the course servers (Part 6 warns).

### Who else is on the robot

**(laptop):**

```bash
ssh user@$R 'who; pgrep -af "ros2 launch|colcon" | grep -v pgrep'
```

- `who` lists every ssh session. A session from `192.168.1.230` was Anton's on 25 Nov.
- If `colcon` is running, someone is building: wait until it finishes.
- If `ros2 launch` is running, a stack is already up: agree with the other person before going on.

---

## Part 3. Deploy `main` to the robot

**(laptop)**, in the repository:

```bash
cd ~/hegotthatdawginhim
ROBOT=user@$R bash src/mission_nav/tools/deploy_robot.sh
```

Five steps, `1/5` to `5/5`:

1. Names the commit it deploys; it must match Part 1.
2. Gets the code onto the robot: `the robot fetched from GitHub`, or `sending a bundle` if the robot has no route to GitHub.
3. Moves the robot's `~/hegotthatdawginhim` to that commit on `main`.
4. Builds mission_nav and perception there.
5. Runs the robot checks.

**Pass:** `Result: ALL PASS` above the `5/5` line. The script shows only the last lines, so the list of topics hides the check table. To see every check **(laptop)**:

```bash
ssh user@$R 'grep -v "^/" ~/session_$(date +%Y%m%d)/checks/checks.txt'
```

Expect PASS for: ROS_DISTRO, ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY, the topics `/livox/points`, `/livox/imu`, `/imu/data`, `/leg_odom2`, `/tf_static`, `/joint_states`, the packages, perception's Python modules, Nav2, the MotionSimpleCMD fields and free disk. `/cmd_vel` and `/simple_cmd` show INFO `absent`: normal before we publish.

| The script stops with | Do this |
|---|---|
| `no clone at ~/hegotthatdawginhim` | Once, on the robot, with internet: `git clone https://github.com/antonkarve/hegotthatdawginhim.git ~/hegotthatdawginhim`, then deploy again |
| `STOP: tracked files changed on the robot` | Someone edited files on the robot. Do not discard them: send the list to the owner (Anton for `src/perception`, Luke for `src/mission_nav`) |
| `COPY FAILED` | The network: Part 2 |
| A FAIL for `perception Python modules` | Ask Anton before installing anything |
| A FAIL for a topic (`/livox/points`, `/imu/data`, `/leg_odom2`) | The robot's own drivers are not up yet: wait one more minute and deploy again |
| An error about a message type in the build | Clean build: Part 10 |

If the robot is already at the commit (someone deployed it), the script only rebuilds what changed and runs the checks: a few seconds.

**Step 6, the dashboard (since 26 Nov):** after `ALL PASS` the script opens perception's operator dashboard on the laptop, connected to the robot at the address it deployed to (`6/6 dashboard opened, connected to user@...`). It replaces the three terminals of Part 4 for watching and for the `rr` and `bringup.sh` commands: status, arena map with hints, tasks, alerts, camera previews, and buttons that run the same commands over ssh, with **Stop** always visible. It publishes nothing on ROS itself. `DASHBOARD=0` skips the step; if one is already open it is left as it is; if the laptop has not built it, the script prints the build line. Keep one terminal open as the fallback (Part 4). The dashboard's own description is perception's `plans/PLAN_DASHBOARD_PERCEPTION.md`.

**Before opening the dashboard any other way (owner, 26 Nov):** check that the newest `origin/main` is deployed on **both** the robot and the workstation (the detector there must be on the robot's commit): `git fetch origin && git log -1 --format=%h origin/main` on the laptop against `git -C ~/hegotthatdawginhim log -1 --format=%h` on `user@192.168.10.79` and `user@192.168.10.109`. If they differ, deploy both first (not while the other group is using the robot). The dashboard's buttons call `rr` commands of the laptop's version, which an older robot does not have.

**The dashboard's live views need ROS traffic from the robot to reach WSL.** With WSL's default NAT networking (WSL on `172.27.x`) it does not (confirmed 26 Nov: buttons work, map and state empty). Once per laptop:

1. `C:\Users\<you>\.wslconfig` contains `[wsl2]` and `networkingMode=mirrored` (created on this laptop 26 Nov).
2. Administrator PowerShell: `Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow` (inbound traffic into WSL).
3. PowerShell: `wsl --shutdown`, then reopen WSL. `ip -4 addr` must now show the laptop's own addresses, not `172.27.x`.

- **Cable** (`192.168.1.x`, one subnet with the robot): nothing more; plain multicast discovery works.
- **Wi-Fi** (laptop `192.168.20.x`, robot and workstation `192.168.10.x`): multicast does not cross the lab router. `src/mission_nav/tools/fastdds_wifi_peers.xml` lists the robot and the workstation as unicast peers; step 6 sets it for the dashboard when it deploys to `192.168.10.x`. For any other ROS command on the laptop over Wi-Fi: `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/mission_nav/tools/fastdds_wifi_peers.xml`. Only over Wi-Fi can the dashboard show the workstation detector's camera previews.
- Local tests on the laptop then need the shared-memory profile (`src/mission_nav/CLAUDE.md`).

Verified 26 Nov over Wi-Fi with the peers profile: our stack's and perception's topics and the workstation detector arrive; the robot drivers' own topics (`/imu/data`, `/livox/points`, from the lab's System Computer `.65`) do not, which the dashboard does not need. UNVERIFIED: the cable with mirrored networking.

---

## Part 4. Robot terminals

Open **three** terminals on the laptop. In each, set `R` as in Part 2 and log in. Paste the ssh line alone and wait for the prompt `user@group9`:

```bash
R=192.168.10.79          # or 192.168.1.79 on the cable
ssh -o ServerAliveInterval=5 -o ServerAliveCountMax=12 user@$R
```

Then, in each **(robot)**:

```bash
cd ~/hegotthatdawginhim && export ROS_DOMAIN_ID=9 && source /opt/ros/humble/setup.bash && source install/setup.bash
alias rr='bash src/mission_nav/tools/run_robot.sh'
rr status
```

- **Expect:** `stack NOT running`. Older log lines may follow; they are from the last run.

Once per robot, check `~/.bashrc` **(robot)**:

```bash
grep -n "source\|ROS_DOMAIN_ID\|LITE3_START_STAGGER_S" ~/.bashrc
```

- **Keep** these lines (as on 25 Nov): `/opt/ros/humble/setup.bash`, `~/lite3_ws/install/local_setup.bash` and `~/ros2_ws/install/local_setup.bash` (the lab's drivers), `~/hegotthatdawginhim/install/setup.bash` (ours, last), `export ROS_DOMAIN_ID=9`.
- **Comment out** (`nano ~/.bashrc`, `#` in front) any line that sources `~/mn_ws_p3/install/setup.bash` or `~/install/setup.bash`, and remove `LITE3_START_STAGGER_S`. Then log in again.

Terminal roles:

1. The stacks (`bringup.sh`, `rr up/go/stop/down`, `rr rec`).
2. The robot's mode commands (`rr auto-mode`, `rr manual-mode`; the bare aliases as a fallback).
3. Watching (`rr status`, `rr perception status`, `rr cpu`, `ros2 topic hz`).

---

## Part 5. Side cameras: with or without

Terminal 3 **(robot)**:

```bash
ls -l /dev/camera1 /dev/camera2
lsusb | grep -c 0bda:5883
```

| You see | Meaning | Start with |
|---|---|---|
| Both `crw-rw-rw-`, and `2` | Both side cameras up | `bringup.sh up` (Part 6) |
| `----------` (an empty file) or `c---------` (mode 000), or fewer than `2` | A side camera is missing or its device has died | Fix it (below), or `bringup.sh up --no-side-cameras` |

To fix the side cameras: turn off the whole robot, not just the NUC; check both camera cables at the NUC and the cameras; turn the robot on, then the NUC about a minute later; check again. On 25 Nov this failed three times: the cameras disconnected from the NUC by themselves, minutes after boot, with nothing running (mission_nav history, 2026-11-25). If they do not come up after one try, run without them.

**Without side cameras:** the front camera (Orbbec) does all the detection. Perception asks the robot to look again at the sides it could not see (attention requests), so expect more detours and fewer scenes and survivors resolved.

---

## Part 6. Bring up both stacks

1. With the remote (manual mode), put the robot **on the start cell, facing the opening of that cell, square to the walls, standing up and still**. Where it stands now becomes cell (0, 0) and the arena frame.
2. Terminal 1 **(robot)**, one of:

   ```bash
   bash src/perception/lite3_perception/tools/bringup.sh up                     # both side cameras up
   bash src/perception/lite3_perception/tools/bringup.sh up --no-side-cameras   # side cameras missing
   ```

   Perception starts in **dry run**: nothing is sent to the scoring server. To score for real, add `-- dry_run:=false` at the end, and only when Anton and you agree.

`bringup.sh` runs, in order:

1. **Preflight:** `ROS_DOMAIN_ID 9`, only this workspace sourced, the new hint kinds built, the side cameras. With `--no-side-cameras` a missing camera is a WARN, not a FAIL. Any FAIL: nothing is started.
2. **Course servers:** the VLM server (`192.168.10.141:8000`), the scoring server (`:8001`), the cloud VLM key. These are WARNs only. On the cable alone the servers are expected to be unreachable; perception then runs without scene queries.
3. **Navigation** (`rr up`). **Expect** `READY after N s` with `robot output ENABLED`, `arena frame published` and `Nav2 active`.
4. **Perception.** With `--no-side-cameras`, only the side cameras' frames are published, no drivers.
5. **Output checks:** `/perception/located` publishing, `arena -> base_link` available, `/perception/hints` has our subscriber.

**Pass:** `ALL UP` (with `--no-side-cameras`, also `NOTE: front camera only`).

### Detector on the workstation (`compute:=workstation`)

On 25 Nov the load average reached 18 with both stacks on the NUC, and perception's detector alone took about 120% of a core. To move only the detector to a workstation on RI_network (perception spec 6.8; Anton's section):

1. **Workstation** (on RI_network, the same commit as the robot, built), in its own terminal, **before** step 2 below:

   ```bash
   cd ~/hegotthatdawginhim && export ROS_DOMAIN_ID=9 && source /opt/ros/humble/setup.bash && source install/setup.bash
   git log --oneline -1          # must match the robot (Part 3)
   ros2 launch lite3_perception perception_workstation.launch.py
   ```

2. **Robot**, terminal 1, instead of the commands above:

   ```bash
   bash src/perception/lite3_perception/tools/bringup.sh up --no-side-cameras -- compute:=workstation
   ```

   (Without `--no-side-cameras` if both side cameras are up.) The NUC then runs `image_relay` in place of the detector, which sends the workstation compressed frames.

- `/perception/located` publishes only while the workstation detector runs; if `bringup.sh` reports it silent, check the workstation terminal.
- A commit mismatch between the two machines raises an alert on `/perception/alerts`.
- If the link drops, detections stop (no hints, no survivor votes); the robot keeps exploring. QR codes and scene queries continue on the NUC.
- Hints arrive later by the network delay. mission_nav acts on a curtain hint only while it is under about 1 s old (`docs/SPEC.md` 7.3), so a slow link can cost curtain hints.

| You see | Do this |
|---|---|
| `NOT READY` or `STOP: navigation not ready` | The robot moved or sat during start-up. Terminal 1: `bash src/perception/lite3_perception/tools/bringup.sh down`; stand the robot up, keep it completely still, `up` again |
| `STOP: N preflight check(s) failed` | Read the FAIL lines. For the cameras: Part 5 |
| `UP WITH N FAILURE(S)` | Read the FAIL lines before the run. `/perception/located silent`: `rr perception status`, send the newest `~/mn_logs/perception_*.log` to Anton |

Bringing up navigation is the first command publishing after the power cycle, so the domain bridge is now set up right for `lite3_auto` too.

**Robot Fast DDS profile (from 26 Nov, on `main`):** `rr up`, `rr perception up` and `rr rec` (and so `bringup.sh up`) start our stacks with `src/mission_nav/tools/fastdds_robot.xml` (`Fast DDS profile: ...` in the output). Its UDP sends never block, so a slow reader on the laptop (the dashboard over Wi-Fi) cannot stall our nodes; in run6 and run7 (26 Nov) `odom -> base_footprint` was 7-14 s old and Nav2 failed every goal. `ROBOT_DDS_PROFILE=none rr up` starts without it. Exception: `bringup.sh up --no-side-cameras` starts perception itself, without the profile (proposal sent to Anton).

**Until morning test H1 has passed** (the profile checked on the robot with `tools/tf_age.py`), during runs over Wi-Fi **close the dashboard or start it with `--no-ros`** (`ros2 run lite3_dashboard dashboard --no-ros`): its buttons still work over ssh; its map, state and camera views stay empty.

---

## Part 7. Checks before the run

Terminal 3 **(robot)**:

```bash
rr status
rr perception status
timeout 8 ros2 topic hz /camera/color/image_raw/compressed     # front camera: about 30 Hz
timeout 10 ros2 topic hz /perception/located                   # perception output: a rate
ros2 topic info /perception/hints                              # Subscription count: 1 or more
ros2 topic info /perception/attention                          # Subscription count: 1 or more
```

- `rr status`: `stack running`, `state: PAUSED` (the state until `rr go`), no `ERROR`.
- Transform ages (terminal 3, robot, 20 s): `python3 src/mission_nav/tools/tf_age.py --for 20`. `odom->base_footprint` about 16/s with an age under 0.1 s every second. An age of seconds or a rate of a few per second: a slow reader is stalling the stack; close the dashboard on the laptop (or restart it with `--no-ros`) and check again before `rr go`.
- `rr perception status`: `perception running`; a `static_frames: 4 transforms` line. Without side cameras there is no `side cameras running` line, and no `/cam_left` or `/cam_right` images: expected.
- The course VLM server, if the preflight warned **(robot)**:

  ```bash
  curl -s -m 5 http://192.168.10.141:8000/health; echo
  ```

  An empty answer means scene queries fail; perception carries on without scenes.

**The link between the stacks** (UNVERIFIED on the robot): hold something perception knows in front of the front camera (a survivor print, a QR code, the curtain or the stairs) and watch terminal 3:

```bash
timeout 15 ros2 topic echo /perception/hints | grep -E "^kind|near_cell|confidence"
rr status
```

- `rr status` shows lines like `hint 3 kind 2 at cell (2, 1)` once a feature is seen. Kinds: 1 curtain, 2 stairs, 3 uneven terrain, 4 slots, 5 final-cell tape.
- **None is acted on below confidence 0.6.** `ignored: unknown kind` must not appear.

---

## Part 8. The run

1. Terminal 2 **(robot)**, auto mode. Check the App shows auto:

   ```bash
   rr auto-mode
   ```

   It sends the pub line with the auto code (6 messages at 2 Hz), then runs `lite3_auto`; it refuses if our stack has not started since boot. If the App does not show auto, run it again. By hand, the same: `ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"`, then `lite3_auto`.

   **Manual mode** the same way: `rr manual-mode` turns our output off (`rr manual`), sends the pub line with the **manual** code 553716738 (`0x21010C02`), then runs `lite3_manual`. Never send the auto line before `lite3_manual`.

2. Terminal 1 **(robot)**, record, then start:

   ```bash
   rr rec run1
   rr go
   ```

   - Use a new name for each run (`run2`, ...).
   - The bag holds our topics and perception's hints, attention requests, alerts, scene results, QR texts and task submissions.
   - **Expect** `success=True` (or a blank line) from `rr go`. The robot stands about 3 s in the REG low-speed gait, then explores at **0.3 m/s**. That speed has not run on the robot before (UNVERIFIED): stand closer with the remote.

3. Terminal 3 **(robot)**, watching:

   ```bash
   rr status
   rr perception status
   rr cpu                   # once on the flat, mid-run; saved to ~/mn_logs/cpu_*.txt
   ```

   - **CPU:** both stacks on the NUC at once is the biggest unknown (UNVERIFIED). The load average reached 9 with our stack alone on 25 Nov, and timing warnings followed (`Transform data too old`). If `rr cpu` shows the CPU saturated, tell Anton: perception can move its detector to a workstation (`compute:=workstation`).
   - **Attention requests:** `rr status` shows `attention N ...: accept`, then `detour_accepted`. At most 20 s each, 100 s in all. Expect more without side cameras.
   - **Hints:** a stairs, terrain or slots hint closes that cell to normal driving. A curtain hint lets the robot push through that side once nothing else is left. A final-cell tape hint names the final cell; the run then ends 0.51 m short of the tape, facing it.
   - **False hints:** in simulation, plain walls were taken for curtains. A false curtain costs one failed push (the robot backs off). A false terrain cell is crossed slowly in the high-step gait.

4. Optional: RViz on the laptop **(laptop)**: `export ROS_DOMAIN_ID=9`, then `rviz2`. Fixed Frame `arena`; Map `/map` with Durability Transient Local; Markers `/mission_nav/exploration/markers` and `/reports/markers`; TF.

What the robot does at the stairs, terrain and curtains is in `SESSION_GUIDE_STAIRS.md` (Part C2) and `SESSION_GUIDE_V63.md`. Their stop rules apply.

**A new attempt** in the same session (robot back on the start cell, standing, still): terminal 1, `rr recstop`, then `bash src/perception/lite3_perception/tools/bringup.sh down`, then `up` (with `--no-side-cameras` if used before). `rr restart` restarts navigation only, so do not use it while perception runs.

---

## Part 9. After the run

Terminal 1 **(robot)**:

```bash
rr stop                                                        # if still moving
rr status                                                      # note the last lines
rr recstop
bash src/perception/lite3_perception/tools/bringup.sh down     # perception, then navigation
```

Terminal 2 **(robot)**: `rr manual-mode`, so the robot ends in manual mode (the `rr manual` part reports an error once the stack is down: expected).

Copy the logs and bags to the laptop **(laptop)**, with the same `R`:

```bash
mkdir -p ~/robot_logs/$(date +%Y%m%d)
rsync -a --info=progress2 user@$R:~/mn_logs/ ~/robot_logs/$(date +%Y%m%d)/mn_logs/
```

The bags are zstd-compressed. Over Wi-Fi, 1 GB took about 6 minutes on 25 Nov.

Tell us afterwards:

- the commit (Part 1), the way you connected, with or without side cameras;
- `rr status` at the end;
- what `rr cpu` showed;
- which hints appeared (`rr status` lines with `hint`);
- anything the robot did that surprised you.

---

## Part 10. If something goes wrong

**During a run** (emergency stop, a camera lost, manual teleoperation, navigation stalls, exploration ended short): the playbook is [`CONTINGENCIES.md`](CONTINGENCIES.md), one section per case, with the dashboard button and the terminal command for each step.

| Symptom | Do this |
|---|---|
| The build or `rr up` complains about a message type (`Hint`, `CrossTerrain`, `NextGoal`, "type support", "has no attribute"), or `Hint lacks KIND_FINAL_BOUNDARY` | Clean build. On the robot, with both stacks down (`bringup.sh down`): `cd ~/hegotthatdawginhim && rm -rf build install log`. Then deploy again from the laptop (Part 3), and `source install/setup.bash` again in every robot terminal |
| `an old workspace is sourced` | Fix `~/.bashrc` (Part 4), log in again |
| `/dev/cameraN does not open read-write` | Part 5: fix the cameras, or `--no-side-cameras` |
| `NOT READY` | The robot moved or sat during start-up: `bringup.sh down`, stand it up, keep it still, `bringup.sh up` again |
| Our commands do nothing in auto mode; `requesting incompatible QoS` in a log | Something published before navigation started: `bringup.sh down`, power-cycle, start again from Part 2 |
| `rr status` shows `detected collision ahead` again and again, with the robot standing still | Nav2 refuses to move from where the robot stands (seen beside the stairs on 25 Nov). Note where it stands (distance to each wall), `rr stop`, and tell us |
| `perception NOT running`, or `/perception/located silent` | `rr perception status` shows the last errors; the full log is the newest `~/mn_logs/perception_*.log`. Send it to Anton |
| A stairs, terrain or curtain hint never appears, though the feature is in view | Perception may not see it, or its confidence is under 0.6. For practice only (not allowed in competition): `rr stairs <i> <j>`, `rr terrain <i> <j>`, `rr curtain <i> <j> <k> <l>` |
| The robot heads for a dead end and cannot turn round | Should not happen from 25 Nov: goals in a dead-end cell stop 0.15 m short of its centre. `rr stop`, drive it out (`rr manual-mode`, remote), `rr auto-mode`, `rr go`, and tell us where it was |
| The ssh session dropped | The stacks keep running. Reconnect (Part 4) and `rr status`. Until then, the remote is the only stop |

---

## Not verified

| Item | Status |
|---|---|
| Both stacks together on the NUC: start-up, CPU and memory | Never run on the robot |
| `bringup.sh up --no-side-cameras` on the robot | Merged 25 Nov (`bea1ec9`), not yet run on the robot |
| Side cameras staying connected | Dropped out by themselves on 25 Nov; cause not found (cable, port or power suspected) |
| The deploy script's bundle fallback | Not yet run (the GitHub pull worked on 25 Nov over Wi-Fi) |
| Course VLM server reachable from the robot on the cable alone | Unknown; reachable over Wi-Fi on 25 Nov |
| Final-cell tape hints from a real tape reaching the robot | Perception has them on walks A and B; our side tested with sent messages only |
| Exploration at 0.3 m/s | Not simulated, not run on the robot |
| Rail centring at the stairs (sidestep to the middle between the rails) | Simulated only |
