# Robot bring-up with the detector on the workstation, from the dashboard

How to start both stacks with perception's detector on the workstation (`compute:=workstation`, perception spec 6.8) and run them from the operator dashboard on the laptop. Use this for competition runs: on 25 Nov the NUC reached load average 18 with both stacks, and the detector alone took about 120% of a core.

The terminal procedure without the dashboard is `BRINGUP_QUICK.md` and mission_nav's `ROBOT_GUIDE_INTEGRATED.md` (Part 6, "Detector on the workstation"). Those stay the fallback at every step.

**Stop:** the remote's stand/sit button always works. In the dashboard, **STOP (rr stop)** is always enabled and needs no confirmation. If the status bar shows `NUC LINK DOWN: use the remote`, the dashboard cannot stop the robot: use the remote.

## 1. Who runs what

| Machine | Network | Runs |
|---|---|---|
| NUC (robot), `user@192.168.1.79` on the cable, `192.168.10.79` on RI_network | RI_network (needed: the workstation and the course servers are there), plus the cable to the laptop | Navigation, perception without the detector, `image_relay` |
| Workstation, `192.168.10.109` | RI_network | The detector, in a terminal (the dashboard cannot reach it) |
| Laptop (WSL) | Cable to the NUC (recommended, see 7) | The dashboard |

The NUC and the workstation must run the **same commit**: `bringup.sh up --workstation` refuses to start otherwise.

## 2. Once per new commit

1. **Laptop:** update and build the dashboard.

   ```bash
   cd ~/hegotthatdawginhim && git checkout main && git pull --ff-only
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install --packages-up-to lite3_dashboard && source install/setup.bash
   ```

2. **NUC:** in the dashboard (section 3), **Bring-up > deploy main to the robot (laptop)**, and wait for `ALL PASS`. Or by hand: `BRINGUP_QUICK.md` step 1.
3. **Workstation:** the same commit, built.

   ```bash
   cd ~/hegotthatdawginhim && git fetch origin && git checkout main && git pull --ff-only
   source /opt/ros/humble/setup.bash && colcon build --symlink-install
   git log --oneline -1        # must match the dashboard's "robot <commit>" field
   ```

The laptop needs key login to the NUC once: `ssh-copy-id user@192.168.1.79`, then `ssh -o BatchMode=yes user@192.168.1.79 true` must print nothing. Without it every dashboard probe fails and the link field stays red.

## 3. Start the dashboard (laptop)

```bash
cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=9
ros2 run lite3_dashboard dashboard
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
   3. `== workstation detector (up to 20 s)`: `PASS workstation detector up, commit <commit>`. On `FAIL`, nothing is started: see section 9.
   4. `== navigation (rr up)`: `READY after N s`.
   5. `== perception`.
   6. `== perception output`: `PASS /perception/located at N Hz`, `PASS arena -> base_link available`, `PASS /perception/hints has a subscriber`, and **`PASS workstation detector: /perception/detections/front at N Hz`**.
3. **Pass:** `ALL UP`, then `NOTE: detector on the workstation; keep "bringup.sh workstation" running there for the whole run`. Within 10 s the status bar shows `nav on` and `perception on`, and within 30 s `scoring DRY RUN`.

On `NOT READY` (the robot moved during start-up): **bringup.sh down**, keep the robot still, press the same up button again.

Scoring for real: **Live scoring > bringup.sh up --workstation -- dry_run:=false (LIVE scoring)**, type `LIVE`, and only when Anton and Luke agree. There is no live-scoring button with `--no-side-cameras`; use a terminal for that combination: `bash src/perception/lite3_perception/tools/bringup.sh up --no-side-cameras --workstation -- dry_run:=false`.

## 6. Checks before the run (dashboard)

1. **Read > rr cpu**. Record the load average and the CPU of the top processes. Expect no `detector_node` among the NUC's processes, and an `image_relay` process instead (`top` cuts names at 15 characters). Compare with 25 Nov: load 18, detector about 120%.
2. **Health** tab: `/perception/located` has a rate.
3. **Map:** the robot appears on the start cell, and the arena map fills in.
4. **Alerts / log** tab: no `commit mismatch` alert from `image_relay`, no `no detections from front`.

Then start the run as usual:

1. **Robot mode > Auto mode**: confirm, then check that the App shows auto.
2. **Bring-up > rr rec &lt;name&gt;**: name the bag, for example `run5`.
3. **Run > GO (rr go)**: type `GO`.

During the run, watch the map, **Hints / attention**, **Tasks** and **Alerts / log**. Hints now cross Wi-Fi twice (frames to the workstation, detections back), so they arrive later than with the onboard detector. Curtain hints older than about 1 s are ignored by mission_nav (`docs/SPEC.md` 7.3).

## 7. The camera view in workstation mode

The camera panel shows the detector's debug images, and with `--workstation` the detector runs on the workstation. With the laptop on the cable, the laptop cannot reach the workstation, so **the camera view stays empty: expected**. Everything else in the dashboard comes from the NUC and works.

To see camera images in this mode, the laptop must be on RI_network with the NUC (mission_nav guide Part 2, Way 1). The dashboard's configured address is the cable one, so start it with a copy of the config whose `hosts.nuc.address` is `192.168.10.79`:

```bash
cp install/lite3_dashboard/share/lite3_dashboard/config/dashboard.yaml ~/dashboard_wifi.yaml
sed -i 's/address: 192.168.1.79/address: 192.168.10.79/' ~/dashboard_wifi.yaml
ros2 run lite3_dashboard dashboard --config ~/dashboard_wifi.yaml
```

UNVERIFIED: whether ROS discovery reaches the laptop over RI_network (the laptop is on `192.168.20.x`, the robot and the workstation on `192.168.10.x`).

## 8. After the run

1. **STOP (rr stop)** if the robot is still moving.
2. **Bring-up > rr recstop**.
3. **Bring-up > bringup.sh down**.
4. Workstation terminal: Ctrl-C.
5. **Read > copy robot logs to the laptop**: the files land in `~/robot_logs/<date>/mn_logs/`. The workstation detector's log is in the workstation's `~/.ros/log/` (newest folder).

## 9. Troubleshooting

| You see | Do this |
|---|---|
| `FAIL no /detector on the network` | The workstation detector is not running, or the NUC cannot reach it. Check the workstation terminal (section 4), its `ROS_DOMAIN_ID` (9) and that it is on RI_network. Then press the up button again. Or bring up without `--workstation` (onboard detector) |
| `FAIL workstation detector on commit X, this machine on Y` | Bring the workstation to the robot's commit (section 2, step 3), restart the detector, press up again |
| `FAIL no detections from the workstation detector` (after `ALL UP` fails) | The detector stopped or Wi-Fi dropped. Restart `bringup.sh workstation` on the workstation; **Read > bringup.sh check** until it passes |
| During the run: `/perception/located` stops in **Health**, `no detections from front` in **Alerts / log** | Wi-Fi or the workstation dropped. The robot keeps exploring, but there are no hints and no survivor votes, while QR codes and scene queries continue on the NUC. Restart the detector on the workstation; detections resume without restarting anything on the robot |
| `commit mismatch` alert from `image_relay` | The two machines differ: after the run, update the workstation (section 2) |
| Link field red: `NUC LINK DOWN: use the remote` | Stop with the remote if needed. Check the cable (mission_nav guide Part 2, Way 2) |
| A **Robot mode** button refuses: our stack has not started since boot | Expected before step 5. After it, the button works |
| Dashboard unusable | Continue in terminals: the same commands as typed in `BRINGUP_QUICK.md`, with `bringup.sh up --workstation` |

## 10. Not yet verified

- The whole workstation path on the robot: relay bandwidth, detection latency over Wi-Fi, and the NUC's CPU saving. Record them on the first run (section 6, step 1; lidar_fusion's stats line in the newest `~/mn_logs/perception_*.log` gives the detection latency).
- The dashboard on the live robot (its test D-H2) has not been run yet; the bag replay (D-H1) has.
- ROS discovery from the laptop over RI_network (section 7).
- The NUC on RI_network while the laptop uses the cable (section 1). On 25 Nov the robot was on RI_network at `192.168.10.79`; whether it stays there with the cable plugged in has not been checked. The `VLM` field (section 3) shows it.
