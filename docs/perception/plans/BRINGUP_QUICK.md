# Robot bring-up: quick commands

Both stacks on the NUC from `~/hegotthatdawginhim` (`main`). The full procedure, including connecting, stop rules and troubleshooting, is mission_nav's `docs/mission_nav/plans/ROBOT_GUIDE_INTEGRATED.md`.

**Stop:** the remote's stand/sit button always works. `rr stop` holds the robot still.

## 1. Update and build (NUC, once per new commit)

```bash
cd ~/hegotthatdawginhim
git status --short                 # only "??" lines; stop if any " M"
git fetch --prune origin && git checkout main && git pull --ff-only
git log --oneline -1
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
python3 -c "from lite3_interfaces.msg import Hint; print(Hint.KIND_SLOTS, Hint.KIND_FINAL_BOUNDARY)"   # 4 5
```

No internet on the NUC: from the laptop instead, `ROBOT=user@$R bash src/mission_nav/tools/deploy_robot.sh` (guide, Part 3).

## 2. Check `~/.bashrc` (once)

```bash
grep -n "install/setup\|ROS_DOMAIN_ID\|PYTHONPATH\|LITE3_START_STAGGER_S\|mn_ws_p3" ~/.bashrc
```

- Comment out any line sourcing `~/mn_ws_p3/install/setup.bash` or `~/install/setup.bash`.
- `ROS_DOMAIN_ID` must be 9.
- Remove `LITE3_START_STAGGER_S`.

Then open a new terminal.

## 3. Every robot terminal (three ssh sessions)

```bash
cd ~/hegotthatdawginhim && export ROS_DOMAIN_ID=9 && source /opt/ros/humble/setup.bash && source install/setup.bash
alias rr='bash src/mission_nav/tools/run_robot.sh'
```

After a power cycle, start nothing else (no `lite3_auto`, `lite3_manual` or `ros2 topic pub`) before step 4.

## 4. Bring up both stacks (terminal 1)

Robot on the start cell, facing the cell's opening, square to the walls, standing and completely still:

```bash
bash src/perception/lite3_perception/tools/bringup.sh up                    # perception in dry run
# bash src/perception/lite3_perception/tools/bringup.sh up -- dry_run:=false arena:=A   # scoring for real
```

`arena:=A` (left arena, facing the canteen) or `arena:=B` (right) picks the scoring endpoint; without it, `scoring.arena` in `competition.yaml` (A). In competition either endpoint is evaluated. The dashboard's LIVE buttons pass the arena picked in its "LIVE scoring arena" selector.

Expect `ALL UP`. On `NOT READY` (the robot moved): run `bringup.sh down`, keep the robot still, then `up` again.

Side cameras missing (`/dev/cameraN does not open read-write`) and no time to fix them:

```bash
bash src/perception/lite3_perception/tools/bringup.sh up --no-side-cameras
```

The front camera takes over the side cameras' detector time. Expect fewer scenes and survivors resolved.

**Detector on the workstation** (the default for competition runs; it frees about 1.2 cores on the NUC). First, on the workstation, on RI_network and the same commit as the robot:

```bash
cd ~/hegotthatdawginhim && export ROS_DOMAIN_ID=9 && unset ROS_LOCALHOST_ONLY && source /opt/ros/humble/setup.bash && source install/setup.bash
bash src/perception/lite3_perception/tools/bringup.sh workstation      # foreground; keep it running for the whole run
```

Then on the robot (add `--no-side-cameras` if needed):

```bash
bash src/perception/lite3_perception/tools/bringup.sh up --workstation
```

It stops before starting anything if `/detector` is not on the network or runs another commit.

The same from the operator dashboard, step by step: `BRINGUP_WORKSTATION_DASHBOARD.md`.

## 5. Reset in the start cell (after carrying the robot in)

Bring-up (step 4) can be done just outside the arena. Then carry the robot onto the start cell, face the cell's opening, square to the walls, stand it up with the remote and keep it still:

```bash
bash src/perception/lite3_perception/tools/bringup.sh reset
```

Drivers and side cameras stay up. Navigation restarts (new map, the start cell is where the robot stands now), perception's nodes restart with the same arguments as the last `up` (LIVE stays LIVE). Expect `RESET DONE`. It is refused after `rr go`. For a new attempt with the robot back on the start cell, use `bringup.sh reset --after-run`. Dashboard: RESET (start cell).

Perception reports nothing until `rr go` (`bringup.sh reporting status` says `waiting for GO`).

## 6. Run

```bash
# terminal 2: auto mode (check the App shows auto)
ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"
lite3_auto

# terminal 1
rr rec run1
rr go

# terminal 3, watching
rr status
rr perception status
rr cpu
```

Carrying the robot by hand during the run (the carriers would be reported as survivors):

```bash
bash src/perception/lite3_perception/tools/bringup.sh reporting off   # before picking it up
bash src/perception/lite3_perception/tools/bringup.sh reporting on    # once it is down and the carriers are away
```

Dashboard: Reporter OFF (carrying) / Reporter ON; the status bar shows `reporting ...`.

In the final cell the robot stops, turns to the opening and waits in FINISHING (`docs/SPEC.md` 7.3). If it is in the final cell but has not stopped by itself (or was driven there with the remote), end the run where it stands: `bash src/perception/lite3_perception/tools/bringup.sh finish` (perception's final submissions, then `rr finish`; dashboard: FINISHED). When the team has set up for the launch:

```bash
rr auto-mode          # only if the robot was driven with the remote: it ignores our output in manual mode
rr launch-align       # launch_seq turns the robot; launch the drone at ALIGNED
```

Dashboard: LAUNCH ALIGN (rr launch-align); the status bar shows `launch ...`.

## 7. After the run

```bash
rr stop                                                   # if still moving
rr recstop
bash src/perception/lite3_perception/tools/bringup.sh down
```

Logs and bags are in `~/mn_logs/`. Copy them to the laptop (WSL, same `R` as for ssh):

```bash
rsync -a user@$R:~/mn_logs/ ~/robot_logs/$(date +%Y%m%d)/mn_logs/
```

## Quick fixes

| Problem | Do |
|---|---|
| `/dev/cameraN does not open read-write` | Power-cycle the whole robot (robot first, wait 1 min, then the NUC); check `lsusb` lists both side cameras. Or `bringup.sh up --no-side-cameras` |
| `an old workspace is sourced` | Fix `~/.bashrc` (step 2), open a new terminal |
| `Hint lacks KIND_FINAL_BOUNDARY` | Clean build (step 1) |
| Commands do nothing in auto mode; `incompatible QoS` in a log | Something published before `rr up`: `bringup.sh down`, power-cycle, start again |
| `no /detector on the network` or `workstation detector on commit ...` | Start `bringup.sh workstation` on the workstation (same `main` commit, `ROS_DOMAIN_ID=9`, on RI_network); or run without `--workstation` |
| `no detections from the workstation detector` | The workstation detector stopped or Wi-Fi dropped: restart it there; `bringup.sh status` |
| `/perception/located silent` | `rr perception status`; send `~/mn_logs/perception_*.log` to Anton |
