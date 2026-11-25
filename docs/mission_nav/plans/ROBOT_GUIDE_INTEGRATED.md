# Running the full stack on the robot (mission_nav and perception)

Step by step, from a powered-off robot to an autonomous run with both stacks, and back. Connection by Ethernet cable or by Wi-Fi.

- Code: branch `main` (both sections merged, 2026-11-25).
- Robot computer (NUC): one workspace for everything, `~/hegotthatdawginhim`, a git clone of the repository. The old `~/mn_ws_p3` is no longer used.
- `ROS_DOMAIN_ID=9` everywhere: the robot, the laptop, any workstation.
- Nothing here has run as a whole on the robot yet. Steps marked **UNVERIFIED** are the first time.

---

## Stopping the robot

Read this to the spotter before anything moves.

| Situation | Do this |
|---|---|
| Anything unsafe on flat floor | Remote: stand/sit button. It works even while our software runs |
| Anything unsafe on the stairs | `rr stop` first: the robot stops and stays standing, still in the AI gait. What stand/sit does on a step in the AI state is UNVERIFIED; the spotter decides |
| Stop and hold still | `rr stop` |
| You want to drive it yourself | `rr manual`, then `lite3_manual` (terminal 2), then the remote |
| The ssh session has dropped (common on Wi-Fi) | Use the remote. Both stacks keep running on the robot; reconnect and type `rr status` |

While the network link is down you cannot type `rr stop`: **the remote is then the only stop.**

---

## Part 1. Before you go (laptop, with internet)

In WSL on the laptop:

```bash
cd ~/hegotthatdawginhim
git fetch origin
git checkout main
git pull --ff-only
git log --oneline -1
```

Note the commit hash. Also check that the desktop-only test setting is not set:

```bash
echo "stagger: '${LITE3_START_STAGGER_S:-}'"
```

Expect `stagger: ''`. If not: `unset LITE3_START_STAGGER_S`, and remove it from `~/.bashrc`.

---

## Part 2. Connect to the robot

Power-cycle the robot and wait one minute.

**Until our software has started once (Part 5), do not type `lite3_auto`, `lite3_manual` or any `ros2 topic pub` line.** The lab's domain bridge takes its message settings from the first program that publishes after boot and keeps them. If an alias goes first, our commands are rejected (`requesting incompatible QoS`) and the robot ignores them. If that happens: power-cycle again.

Use one way per session. With both connected, check which address answers and use that one in every terminal.

### Way 1: Ethernet cable (steadier; use it if you can)

1. Cable from the robot's switch to the laptop's USB Ethernet adapter.
2. The adapter (Windows name `Ethernet 3`) needs the fixed address `192.168.1.200/24`, and the VirtualBox Host-Only adapter must be off.
3. In WSL:

   ```bash
   R=192.168.1.79
   ping -c 2 $R
   ```

If the ping fails:

1. Check the cable.
2. In PowerShell, run `ipconfig` and check that `Ethernet 3` still has `192.168.1.200`.
3. If Windows renamed the adapter (a different USB port), set the address on the new name in an **administrator PowerShell**:

   ```powershell
   Disable-NetAdapter -Name "VirtualBox Host-Only Network" -Confirm:$false
   Set-NetIPInterface -InterfaceAlias "<adapter name>" -AddressFamily IPv4 -Dhcp Disabled
   New-NetIPAddress -InterfaceAlias "<adapter name>" -IPAddress 192.168.1.200 -PrefixLength 24
   ```

On the cable alone, the robot may have no route to the course servers (VLM `192.168.10.141:8000`, scoring `:8001`) or to GitHub. Part 3 handles GitHub by itself. For the servers, see Part 6, step 3.

### Way 2: Wi-Fi (RI_network)

The laptop's built-in `Wi-Fi` joins `RI_network` (it gets a `192.168.20.x` address) and reaches the robot through the lab router. In WSL:

```bash
R=192.168.10.79
ping -c 2 $R
```

If the ping fails, run this in PowerShell:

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

---

## Part 3. Deploy `main` to the robot (one command)

From the laptop, in the repository:

```bash
cd ~/hegotthatdawginhim
ROBOT=user@$R bash src/mission_nav/tools/deploy_robot.sh
```

The script does five steps, numbered `1/5` to `5/5`:

1. Names the commit it deploys (it must match Part 1).
2. Gets the code onto the robot. The robot pulls from GitHub if it can; otherwise the laptop sends it over ssh. Either way, the line says which.
3. Moves the robot's `~/hegotthatdawginhim` to that commit on `main`.
4. Builds mission_nav and perception there.
5. Runs the robot checks.

**Pass:** `ALL PASS` above the `5/5` line.

| The script stops with | Do this |
|---|---|
| `no clone at ~/hegotthatdawginhim` | Once, on the robot, with internet: `git clone https://github.com/antonkarve/hegotthatdawginhim.git ~/hegotthatdawginhim`, then deploy again |
| `STOP: tracked files changed on the robot` | Someone edited files on the robot. Do not discard them: send the list to the owner of those files (Anton for `src/perception`, Luke for `src/mission_nav`) |
| `COPY FAILED` | The network: Part 2 |
| A FAIL for `perception Python modules` | On the robot: `python3 -m pip install --user -r ~/hegotthatdawginhim/src/perception/lite3_perception/requirements.txt` (needs internet; ask Anton first if numpy or cv2 is the problem, not openvino or zxingcpp) |
| A FAIL for a topic (`/livox/points`, `/imu/data`, `/leg_odom2`) | The robot's own drivers are not up: wait one more minute after the power cycle and deploy again |
| An error about a message type in the build | Clean build: Part 9 |

The first deploy after this guide builds everything from scratch in the new folder: allow several minutes.

---

## Part 4. Robot terminals

Open **three** terminals on the laptop. In each, log in to the robot. Paste the ssh line alone and wait for the prompt `user@group9`:

```bash
ssh -o ServerAliveInterval=5 -o ServerAliveCountMax=12 user@$R
```

Then, in each:

```bash
export ROS_DOMAIN_ID=9
cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
alias rr='bash src/mission_nav/tools/run_robot.sh'
grep -n "mn_ws_p3\|install/setup" ~/.bashrc
rr status
```

- **Expect:** `stack NOT running`.
- If the `grep` shows a line that sources `~/mn_ws_p3/install/setup.bash` or `~/install/setup.bash`, comment it out (`nano ~/.bashrc`, put `#` in front) and open the terminal again. An old overlay quietly supplies stale packages.
- Perception's own guide adds a `lite3` shell function to `~/.bashrc`. On the robot it does the same as the lines above, so you can type `lite3` instead of the first two lines (the alias is still needed).

Terminal roles:
1. Our stack (`rr`).
2. The robot's mode commands (`lite3_auto`, `lite3_manual`).
3. Watching (`rr status`, `rr perception status`, `rr cpu`).

---

## Part 5. Start the navigation stack

1. With the remote (manual mode), put the robot **on the start cell, facing the opening of that cell, square to the walls, standing up and still**. Where it stands now becomes cell (0, 0) and the arena frame.
2. Terminal 1:

   ```bash
   rr up
   ```

   **Expect** `READY after N s` with:
   - `robot output ENABLED`
   - `arena frame published`
   - `Nav2 active`

   If you see `NOT READY`, the robot moved: keep it completely still and run `rr restart`.

This is the first program publishing commands after the power cycle, so the bridge is now set right for the aliases too.

---

## Part 6. Start perception

**UNVERIFIED:** both stacks together on the robot have not run before.

1. Terminal 3:

   ```bash
   rr perception up
   ```

   This starts perception's side cameras, with the camera frames from its calibration, and `perception.launch.py` with **`dry_run:=true`**, so nothing is sent to the scoring server. It deliberately does **not** start the robot's own SLAM (`lite3_launcher ... slam:=True`) or perception's `tools/arena_frame.py`, which perception's recording guide uses. Our stack already publishes `/map` and the arena frame, and two of either would fight.

2. After about 25 s it prints `perception status`. **Expect:**
   - `perception running`;
   - `side cameras running`;
   - a `static_frames: 4 transforms ... measured: left, right` line;
   - no `process has died`.

   If a side camera fails to open (`/dev/camera1` or `/dev/camera2`), turn off the whole robot, not just the NUC, and start again from Part 2 (perception note `2026-11-17_side_camera_integration.md`).

3. **Check that the course VLM server is reachable** (terminal 3):

   ```bash
   curl -s -m 5 http://192.168.10.141:8000/health; echo
   ```

   An empty answer means perception's scene queries fail (it carries on without scenes). On the cable alone this is expected. Tell Anton whether you want the robot on RI_network as well.

4. **Check the link between the stacks** (terminal 3), with something perception can see in front of the robot: a survivor print, a QR code, the curtain or the stairs.

   ```bash
   timeout 10 ros2 topic hz /perception/located
   rr status
   ```

   **Expect:**
   - a rate from `ros2 topic hz`;
   - lines such as `hint 3 kind 2 at cell (2, 1)` in `rr status` once a feature is seen (kinds: 1 curtain, 2 stairs, 3 uneven terrain, 4 slots, 5 final-cell tape).

   **None of these is acted on below confidence 0.6.** `ignored: unknown kind` must not appear.

5. To score for real later: `rr perception down`, then `rr perception up dry_run:=false`. Only when Anton and you agree.

---

## Part 7. The run

1. Terminal 2, auto mode. Check the App shows auto.

   ```bash
   ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"
   lite3_auto
   ```

2. Terminal 1, record:

   ```bash
   rr rec run1
   ```

   The bag holds our topics and perception's hints, attention requests, task submissions, alerts, scene results and QR texts.

3. Optional: RViz on the laptop.
   - Run `export ROS_DOMAIN_ID=9` first.
   - Fixed Frame `arena`.
   - Map `/map`, with Durability Transient Local.
   - Markers `/mission_nav/exploration/markers` and `/reports/markers`.
   - TF.

4. Start, in terminal 1:

   ```bash
   rr go
   ```

   **Expect** `success=True` (or a blank line). The robot stands about 3 s in REG low speed, then explores at **0.3 m/s**. That speed is new on 25 Nov and not yet run on the robot, so stand closer with the remote.

5. Watch from terminal 3: `rr status` and `rr perception status`. Once in the run, on the flat: `rr cpu`. Both stacks on the NUC at once are the biggest unknown: the load average reached 9 with our stack alone on 25 Nov, and timing warnings followed (`Transform data too old`). If `rr cpu` shows the CPU saturated, tell Anton: perception can move its detector to a workstation (`compute:=workstation`, its plan P7).

What to expect from perception's side, from the simulation of 25 Nov (not yet seen on the robot):
- **Attention requests.** Perception asks the robot to look at a cell again. `rr status` shows `attention N ...: accept`, then `detour_accepted`. At most 20 s each, 100 s in all.
- **Hints.**
  - A stairs, terrain or slots hint closes that cell to normal driving.
  - A curtain hint lets the robot push through that side, once nothing else is left.
  - A final-cell tape hint names the final cell. The run then ends 0.51 m short of the tape, facing it.
- **False hints.** In simulation, plain walls were taken for curtains. A false curtain costs one failed push (the robot backs off). A false terrain cell is crossed slowly in the high-step gait.

What the robot does at the stairs, terrain and curtains is in the stairs session guide (`SESSION_GUIDE_STAIRS.md`, Part C2) and the competition guide (`SESSION_GUIDE_V63.md`). The stop rules there apply.

---

## Part 8. After the run

Terminal 1, then terminal 3:

```bash
rr recstop
rr status
```

```bash
rr perception down
```

Terminal 1, when you are done with the robot:

```bash
rr down
```

Copy the logs to the laptop (in WSL; use the same `R` as before):

```bash
mkdir -p ~/robot_logs/$(date +%Y%m%d)
rsync -a --info=progress2 user@$R:~/mn_logs/ ~/robot_logs/$(date +%Y%m%d)/mn_logs/
```

The bags are in `~/mn_logs/` on the robot too (zstd-compressed). Over Wi-Fi, 1 GB took about 6 minutes on 25 Nov.

Tell us afterwards:
- the commit (Part 3);
- the way you connected;
- `rr status` at the end;
- what `rr cpu` showed;
- which hints appeared (`rr status` lines with `hint`);
- anything the robot did that surprised you.

---

## Part 9. If something goes wrong

| Symptom | Do this |
|---|---|
| The build or `rr up` complains about a message type (`Hint`, `CrossTerrain`, `NextGoal`, "type support", "has no attribute") | Clean build. On the robot, with both stacks down (`rr perception down`, `rr down`): `cd ~/hegotthatdawginhim && rm -rf build install log`. Then deploy again from the laptop (Part 3) and `source install/setup.bash` again in every robot terminal |
| `rr up` prints `NOT READY` | The robot moved or sat during start-up: stand it up, keep it still, `rr restart` |
| Our commands do nothing in auto mode; `requesting incompatible QoS` in a log | An alias went first after boot: `rr down`, power-cycle, start again from Part 2 |
| `rr status` shows `detected collision ahead` again and again, with the robot standing still | Nav2 refuses to move from where the robot stands (seen in the cells next to the stairs on 25 Nov). Note where it stands (distance to each wall), `rr stop`, and tell us |
| `perception NOT running` after `rr perception up` | `rr perception status` shows the last errors; the full log is `~/mn_logs/perception_<time>.log`. Send it to Anton |
| A stairs, terrain or curtain hint never appears, though the feature is in view | Perception may not see it, or its confidence may be under 0.6. For practice only (not allowed in competition): `rr stairs <i> <j>`, `rr terrain <i> <j>`, `rr curtain <i> <j> <k> <l>` |
| The robot heads for a dead end and cannot turn round | Should not happen from 25 Nov: goals in a dead-end cell stop 0.15 m short of its centre. `rr stop`, drive it out with the remote (`rr manual`, `lite3_manual`), and tell us where it was |

---

## Not verified

| Item | Status |
|---|---|
| Both stacks together on the NUC: start-up order, CPU and memory | Never run on the robot |
| The deploy script's GitHub pull and bundle fallback | Written 25 Nov, not yet run against the robot |
| Course VLM server reachable from the robot on the cable alone | Unknown; probably not |
| Final-cell tape hints from a real tape reaching the robot | Perception has them on walks A and B; our side tested with sent messages only |
| Exploration at 0.3 m/s | Not simulated, not run on the robot |
| Rail centring at the stairs (sidestep to the middle between the rails) | Simulated only |
