# Robot bring-up with the detector on the workstation, from the dashboard

How to start both stacks with perception's detector on the workstation (`compute:=workstation`, perception spec 6.8) and run them from the operator dashboard on the laptop. Use this for competition runs: on 25 Nov the NUC reached load average 18 with both stacks, and the detector alone took about 120% of a core.

The terminal procedure without the dashboard is `BRINGUP_QUICK.md` and mission_nav's `ROBOT_GUIDE_INTEGRATED.md` (Part 6, "Detector on the workstation"). Those stay the fallback at every step.

**Stop:** the remote's stand/sit button always works. In the dashboard, **STOP (rr stop)** is always enabled and needs no confirmation. If the status bar shows `NUC LINK DOWN: use the remote`, the dashboard cannot stop the robot: use the remote.

## 1. Who runs what

| Machine | Network | Runs |
|---|---|---|
| NUC (robot), `192.168.10.79` | RI_network (the workstation and the course servers are there) | Navigation, perception without the detector, `image_relay` |
| Workstation, `192.168.10.109` | RI_network | The detector, in a terminal (the dashboard cannot reach it) |
| Laptop (WSL) | RI_network Wi-Fi (mission_nav guide Part 2, Way 1). On 26 Nov the cable address did not answer | The dashboard |

The NUC and the workstation must run the **same commit**: `bringup.sh up --workstation` refuses to start otherwise.

**What the dashboard can show depends on the laptop's WSL networking** (verified 26 Nov):

- Its **ssh side** always works: link, stacks, NUC CPU, commit, course servers, every command button and the console.
- Its **ROS views** (mission state, run clock, map, Tasks, Hints / attention, Alerts / log, Scenes, QR, Health, cameras) need the robot's ROS topics on the laptop. With WSL's default NAT networking they do not arrive, and these views stay empty. The fix is WSL mirrored networking (`networkingMode=mirrored` in `%UserProfile%\.wslconfig`, then `wsl --shutdown`), a Windows setting outside the workspace.

Each check below gives the ROS view and, after "or", the ssh command that works without it.

## 2. Once per new commit

1. **Laptop:** update and build the dashboard.

   ```bash
   cd ~/hegotthatdawginhim && git checkout main && git pull --ff-only
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --packages-up-to lite3_dashboard && source install/setup.bash
   ```

2. **NUC:** deploy from the laptop. After `ALL PASS`, the script opens the dashboard connected to the address it deployed to (`6/6 dashboard opened, connected to user@...`):

   ```bash
   ROBOT=user@192.168.10.79 bash src/mission_nav/tools/deploy_robot.sh
   ```

3. **Workstation:** the same commit, built.

   ```bash
   cd ~/hegotthatdawginhim && git fetch origin && git checkout main && git pull --ff-only
   source /opt/ros/humble/setup.bash && colcon build --symlink-install
   git log --oneline -1        # must match the dashboard's "robot <commit>" field
   ```

The laptop needs key login to the NUC once: `ssh-copy-id user@192.168.10.79`, then `ssh -o BatchMode=yes user@192.168.10.79 true` must print nothing. Without it every dashboard probe fails and the link field stays red.

## 3. The dashboard (laptop)

Normally the deploy (section 2, step 2) has opened it. To open it by hand without a deploy: the packaged config has the cable address `192.168.1.79`, so start it with a copy that has the Wi-Fi address.

```bash
cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=9
cp install/lite3_dashboard/share/lite3_dashboard/config/dashboard.yaml ~/dashboard_wifi.yaml
sed -i 's/address: 192.168.1.79/address: 192.168.10.79/' ~/dashboard_wifi.yaml
ros2 run lite3_dashboard dashboard --config ~/dashboard_wifi.yaml
```

**Expect** in the status bar within about 10 s:

- `NUC link ok`.
- `nav off`, `perception off`, `rec off`.
- `robot <commit>` with no `/ laptop ...` after it. An amber field means the laptop and the robot differ: deploy first (section 2).
- `VLM 200` and `scoring srv 200`, checked from the robot (polled every 30 s). If both are `?` or red, the NUC is probably not on RI_network, and then the workstation cannot reach it either.

After a power cycle, start nothing else before step 5. The **Robot mode** buttons refuse with "our stack has not started since boot" until then: that is the domain bridge's QoS trap (`BRINGUP_QUICK.md` step 4), not a fault.

## 4. Start the detector (workstation terminal)

```bash
cd ~/hegotthatdawginhim && export ROS_DOMAIN_ID=9 && unset ROS_LOCALHOST_ONLY
source /opt/ros/humble/setup.bash && source install/setup.bash
bash src/perception/lite3_perception/tools/bringup.sh workstation
```

**Expect:** `== workstation detector, commit <commit>`, `PASS ROS_DOMAIN_ID 9`, then the detector's start-up lines. No `WARN` line: a WARN about the domain or `ROS_LOCALHOST_ONLY` means the robot will not see this detector.

Leave this terminal open for the whole run. Ctrl-C stops the detector.

## 5. Bring up both stacks (dashboard)

Robot on the start cell, facing the cell's opening, square to the walls, standing and **completely still**.

1. In **Bring-up**, press:
   - **bringup.sh up --workstation (dry run)** if both side cameras work, or
   - **bringup.sh up --no-side-cameras --workstation** if a side camera is missing (`bringup.sh check` or the preflight shows `/dev/cameraN does not open read-write`).
2. Confirm the dialog. The console shows the same output as a terminal, in this order:
   1. `== preflight`: all `PASS` (with `--no-side-cameras`, a `WARN` per missing camera).
   2. `== course servers`.
   3. `== workstation detector (up to 20 s)`: `PASS workstation detector up, commit <commit>`. On `FAIL`, nothing is started: see section 8.
   4. `== navigation (rr up)`: `READY after N s`.
   5. `== perception`.
   6. `== perception output`: `PASS /perception/located at N Hz`, `PASS arena -> base_link available`, `PASS /perception/hints has a subscriber`, and **`PASS workstation detector: /perception/detections/front at N Hz`**.
3. **Pass:** `ALL UP`, then `NOTE: detector on the workstation; keep "bringup.sh workstation" running there for the whole run`. Within 10 s the status bar shows `nav on` and `perception on`, and within 30 s `scoring DRY RUN`.

On `NOT READY` (the robot moved during start-up): **bringup.sh down**, keep the robot still, press the same up button again.

Scoring for real: **Live scoring > bringup.sh up --workstation -- dry_run:=false (LIVE scoring)**, type `LIVE`, and only when Anton and Luke agree. There is no live-scoring button with `--no-side-cameras`; use a terminal for that combination: `bash src/perception/lite3_perception/tools/bringup.sh up --no-side-cameras --workstation -- dry_run:=false`.

### 5a. Reset in the start cell (after carrying the robot in)

If the stacks were brought up outside the arena: carry the robot onto the start cell, face the cell's opening, square to the walls, stand it up with the remote and keep it still. Then **Bring-up > RESET (start cell)**. The console shows `== perception nodes stop`, `== navigation (rr restart ...)`, `READY after N s`, `== perception nodes start`, the perception output checks and `RESET DONE`. The map, trail, tasks, scenes, QR and survivors are cleared, and the status bar shows `reporting waiting for GO`. Drivers, side cameras and the workstation detector keep running. A LIVE bring-up stays LIVE on the same arena. The button is refused after GO (new attempt: `bringup.sh reset --after-run` in a terminal).

## 6. Checks before the run (dashboard)

1. **Read > rr cpu**. Record the load average and the CPU of the top processes. Expect no `detector_node` among the NUC's processes, and an `image_relay` process instead (`top` cuts names at 15 characters). Compare with 25 Nov: load 18, detector about 120%.
2. Perception output and the workstation detector: **Health** tab, `/perception/located` has a rate; or **Read > bringup.sh check**: all `PASS`, including `workstation detector: /perception/detections/front`.
3. Robot and map: the **map** shows the robot on the start cell; or **Read > rr status**: `stack running`, `state: PAUSED`.
4. Alerts: **Alerts / log** tab, no `commit mismatch` from `image_relay` and no `no detections from front`; or **Read > rr perception status**, whose last log lines show the same alerts.

Then start the run as usual:

1. **Robot mode > Auto mode**: confirm, then check that the App shows auto.
2. **Bring-up > rr rec &lt;name&gt;**: name the bag, for example `run5`.
3. **Run > GO (rr go)**: type `GO`.

Perception reports nothing until GO; then the status bar shows `reporting on`. Before carrying the robot by hand during the run, press **Robot mode > Reporter OFF (carrying)**, and **Reporter ON** once it is down and the carriers are out of view (status `reporting off (operator)` in between).

In the final cell the robot stops, turns to the opening and waits (state FINISHING). If it is in the final cell but has not stopped by itself, press **FINISHED (submit, stop)**: perception submits everything, then the robot stops where it stands. When the team has set up, press **Robot mode > LAUNCH ALIGN (rr launch-align)**; if the robot was driven with the remote, press **Auto mode** first (the button notes it). The status bar's `launch ...` field shows the alignment; launch the drone at `launch ALIGNED`.

During the run, with the ROS views: watch the map, **Hints / attention**, **Tasks** and **Alerts / log**. Without them: **Read > rr status** and **rr perception status** from time to time. Hints now cross Wi-Fi twice (frames to the workstation, detections back), so they arrive later than with the onboard detector. Curtain hints older than about 1 s are ignored by mission_nav (`docs/SPEC.md` 7.3).

The **camera view** shows the detector's debug images, and with `--workstation` the detector runs on the workstation. So the camera view needs the laptop to receive ROS topics from the workstation as well as the NUC. UNVERIFIED, even with mirrored networking.

## 7. After the run

1. **STOP (rr stop)** if the robot is still moving.
2. **Bring-up > rr recstop**.
3. **Bring-up > bringup.sh down**.
4. Workstation terminal: Ctrl-C.
5. **Read > copy robot logs to the laptop**: the files land in `~/robot_logs/<date>/mn_logs/`. The workstation detector's log is in the workstation's `~/.ros/log/` (newest folder).

## 8. Troubleshooting

| You see | Do this |
|---|---|
| `FAIL no /detector on the network` | The workstation detector is not running, or the NUC cannot reach it. Check the workstation terminal (section 4), its `ROS_DOMAIN_ID` (9) and that it is on RI_network. Then press the up button again. Or bring up without `--workstation` (onboard detector) |
| `FAIL workstation detector on commit X, this machine on Y` | Bring the workstation to the robot's commit (section 2, step 3), restart the detector, press up again |
| `FAIL no detections from the workstation detector` (after `ALL UP` fails) | The detector stopped or Wi-Fi dropped. Restart `bringup.sh workstation` on the workstation; **Read > bringup.sh check** until it passes |
| During the run: `/perception/located` stops in **Health**, or `no detections from front` in **Alerts / log** or in **rr perception status** | Wi-Fi or the workstation dropped. The robot keeps exploring, but there are no hints and no survivor votes, while QR codes and scene queries continue on the NUC. Restart the detector on the workstation; detections resume without restarting anything on the robot |
| `commit mismatch` alert from `image_relay` | The two machines differ: after the run, update the workstation (section 2) |
| Map, state, tasks and hints empty, but the link field is green and the buttons work | WSL NAT networking (section 1). Use the ssh checks (section 6), or switch WSL to mirrored networking between runs |
| Link field red: `NUC LINK DOWN: use the remote` | Stop with the remote if needed. Check the laptop's Wi-Fi (mission_nav guide Part 2, Way 1) |
| A **Robot mode** button refuses: our stack has not started since boot | Expected before step 5. After it, the button works |
| Dashboard unusable | Continue in terminals: the same commands as typed in `BRINGUP_QUICK.md`, with `bringup.sh up --workstation` |

## 9. Verified and not yet verified

Verified 26 Nov:

- The dashboard's ssh side on the robot, over Wi-Fi: bring-up and Auto mode were run from its buttons (Anton).
- The robot's ROS topics do not reach the laptop with WSL NAT networking (mission_nav history, 26 Nov).

Not yet verified:

- The ROS views with WSL mirrored networking.
- The camera view in workstation mode (section 6).
- The whole workstation path on the robot: relay bandwidth, detection latency over Wi-Fi, and the NUC's CPU saving. Record them on the first run (section 6, step 1; lidar_fusion's stats line in the newest `~/mn_logs/perception_*.log` gives the detection latency).
