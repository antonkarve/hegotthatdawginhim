# Plan: operator dashboard (perception tooling)

Branch `perception/dashboard`, from `origin/main` at `2dbc839`. Status: **approved by Anton, 2026-11-25** (all of section 8 as recommended; workstation ssh deferred, section 3.7). Nothing is implemented yet.

## 1. Goal and scope

Today a run is watched through three ssh terminals (`rr status`, `rr perception status`, `rr cpu`), `ros2 topic echo`, RViz and `rqt_image_view`. The dashboard replaces that with one window on the laptop that:

1. shows the state of both stacks, the robot and the run on one screen, from ROS topics over RI_network or the cable;
2. runs the operator commands we already type over ssh (`rr ...`, `bringup.sh ...`, the lab aliases `lite3_auto`, `lite3_manual`, `lite3_eai`, `lite3_xai`) from buttons, with their output in the window.

It is a debugging and operating aid, not part of the competition software:

- **Read-only on ROS.** The dashboard publishes nothing and calls no ROS service. Every action goes through ssh to the same scripts an operator types. This avoids the domain bridge's first-publisher QoS trap (`HISTORY_MISSION_NAV.md`, "the domain bridge takes the durability of the first `/simple_cmd` publisher after boot"), keeps the interface contract untouched, and means the dashboard can never be the thing that moves the robot by itself.
- **Laptop only.** Nothing new runs on the NUC. It loads the NUC only through the topics it subscribes to (section 4.3).
- **Perception section only.** New package under `src/perception/`; no change to shared paths or to mission_nav. Changes that would help on the mission_nav side are proposals (section 9).

Not in scope: 3D views (RViz stays for those), editing parameters, sending Nav2 goals, any teleoperation.

Timing: today is 25 Nov, practice ends and the freeze is 26 Nov, the competition is 27 Nov. The dashboard runs only on the laptop, so the freeze does not block it, but it is built in stages (section 6) so that stage 1 alone is useful tomorrow morning, and the terminals remain the fallback at all times.

## 2. Recommended screen

One window, about 1920 x 1080, laid out as a status bar, a centre map, and tabs on the right and bottom. Sketch:

```
+--------------------------------------------------------------------------------------+
| LINK wifi .10.79 rtt 12ms | STATE EXPLORING 01:42 | AI off | dry run | NUC cpu 71% |  |
| commit robot 2dbc839 = laptop | VLM ok 3.1s | scoring ok | launch IDLE | rec run1 (*)  |
+-------------------------------------+------------------------------------------------+
|                                     | [Tasks] [Hints/Attention] [Scenes] [Health]    |
|        ARENA MAP (top-down)         |  M01 object  medical_kit kitchen (2,1) ACCEPTED |
|   /map + cell grid + robot + trail  |  M02 hazard  ...                     PENDING    |
|   hints, task markers, scene labels |  M03 survivor ...                    NONE       |
|   keepout cells, final tape, goal   |  ...                                            |
|                                     |------------------------------------------------|
|                                     |  [Front] [Left] [Right]  camera + boxes        |
+-------------------------------------+------------------------------------------------+
| [Commands]  [Console]  [Alerts/Log]                                                  |
|  STOP (rr stop)  | Manual takeover | Auto mode | GO ... | Enter AI | Exit AI | ...     |
+--------------------------------------------------------------------------------------+
```

### 2.1 Status bar (always visible)

| Element | Source | Notes |
|---|---|---|
| Link to the NUC (`192.168.1.79`, the same on the Ethernet cable and on the robot's Wi-Fi hotspot; Anton, 2026-11-25), ssh round-trip, ROS "last message" age | ssh `true` every 5 s over the shared connection; age of the newest message on any subscribed topic | Turns red on loss. Red link means the remote is the only stop (guide, "Stopping the robot") and is shown in those words |
| Mission state, big and coloured | `/mission/state` (`MissionState`) | PAUSED and MANUAL in amber, LAUNCH_ALIGN in blue |
| Run timer | `/mission/start` (`std_msgs/Header`, latched; mission_nav spec, "Mission start") | Counts from the stamp; shows the 6 min budget |
| AI state | ssh `cat /tmp/mn_ai_state` (`run_robot.sh`) | "As last commanded by rr", not measured; see 3.4 |
| Scoring mode: dry run or live | perception log line or `bringup.sh status` | Live shown in red so it is never on by accident |
| Stacks: navigation, perception, side cameras, recording | ssh `rr status` (pid files), parsed | Polled every 10 s and after every command |
| Robot commit vs laptop commit | ssh `git -C ~/hegotthatdawginhim log --oneline -1` vs local | Mismatch in amber |
| Course VLM and scoring server reachable **from the robot** | ssh `curl -s -m 3 .../health` every 30 s | The laptop's own reachability is not what matters |
| NUC CPU and memory | ssh `top -bn1` header every 10 s (cheap); `rr cpu` on demand | The biggest unknown of the integrated run (guide, Part 7.5) |
| Launch status | `/launch_seq/status` (`LaunchStatus`): status, `error_px`, confidence, reason | ALIGNED in green and large: it is the team's signal to launch the drone (SPEC 7.3) |

### 2.2 Arena map (centre)

A 2D top-down view in the `arena` frame, drawn with Qt (no RViz):

- `/map` occupancy grid (transient local, so it arrives on connect), placed with TF `arena -> map`.
- Cell grid from `src/lite3_bringup/config/arena.yaml` (`cell_pitch_m`), cell indices on hover.
- Robot pose and heading from TF `arena -> base_footprint`, with a trail of the last few minutes.
- Hints from `/perception/hints`, drawn per kind (curtain as a bar on the cell edge, stairs, terrain and slots as hatched cells, final tape as a red line), labelled with `hint_id`, confidence and age; faded once older than 2 s.
- What mission_nav made of them: `/mission_nav/stairs_cells`, `/mission_nav/terrain_cells`, `/mission_nav/curtain_sides`, `/mission_nav/final_boundary` (latched, `Int32MultiArray` / `Float64MultiArray`). Shows at a glance whether a hint was taken.
- Task markers: `/reports` drawn at their cells, coloured by status as in perception spec 11.5.
- Scenes: resolved scene and labels per cell from `/perception/debug/cell_map`.
- Attention requests from `/perception/attention`: target cell and point, with time to expiry; cancelled ones removed.
- Exploration markers `/mission_nav/exploration/markers` and the Nav2 plan, if present (topic names to be checked live, section 7).
- Lidar covered flag `/mission_nav/lidar_covered` as an overlay.

Click a cell: a side panel lists everything known about it (scene votes, results per backend, detections located there, hints, tasks).

### 2.3 Right-hand tabs

| Tab | Content | Source |
|---|---|---|
| Tasks | M01-M05: type, label, scene, cell, score, status, detail, attempts, last payload; time since last change | `/reports`, `/perception/task_status` |
| Hints / Attention | Table of hints by `hint_id` (kind, near/far cells, confidence, age, count); attention requests (type, cell, priority, expiry, reason, cancelled) | `/perception/hints`, `/perception/attention` |
| Scenes | Last scene request mosaic as an image, then each backend's answer (scene, objects, hazards, person, QR, confidence, latency, error) | `/perception/scene_requests` (one compressed mosaic per query, a few per minute), `/perception/scene_results` |
| QR | Decoded texts with camera and time; the stray "J" code flagged | `/perception/qr` |
| Health | Message rates and ages of the topics the dashboard receives; for heavy robot topics, the rates printed by `bringup.sh status` on request | local counters; ssh |

### 2.4 Cameras (below the tabs)

One camera at a time (front, left, right, or off), with detection boxes and class names drawn on it.

- Source, in order of preference: `/perception/debug/<camera>/image/compressed` (downscaled, detector rate, already annotated, but only if enabled in `perception.yaml`), else `<image_topic>/compressed` from `cameras.yaml` plus boxes from `/perception/detections/<camera>` matched by stamp.
- **Off by default on Wi-Fi.** A side camera's compressed stream is about 150 KB per frame (perception spec 6.7); the NUC sends every frame to every subscriber, and a subscriber cannot throttle the publisher. The tab shows the measured bandwidth while on.

### 2.5 Bottom: commands, console, alerts

- **Commands**: buttons, grouped by risk (section 3).
- **Console**: the output of each command, streamed, with the command line, exit code and duration. Every command and its output is also appended to `~/robot_logs/<date>/dashboard_<time>.log` on the laptop, so a session can be reconstructed afterwards.
- **Alerts / log**: `/perception/alerts`, plus `/rosout` filtered to WARN and above from our nodes (nodes of both stacks), newest on top, filterable by node.

## 3. Commands

All commands run on the robot through ssh, from `~/hegotthatdawginhim` with the environment of the guide's Part 4 (`ROS_DOMAIN_ID=9`, Humble and workspace sourced), except the laptop-side ones in 3.6. The command table is YAML (`config/dashboard.yaml`), so a command is added or corrected without code changes.

### 3.1 Risk tiers

| Tier | Behaviour | Commands |
|---|---|---|
| Stop | Always enabled, one click, no confirmation, largest button, keyboard shortcut | `rr stop` |
| Read | One click | `rr status`, `rr perception status`, `bringup.sh status`, `bringup.sh check`, `rr cpu`, health checks, `git log -1` on the robot, show the alias definitions |
| Stack | Confirmation dialog naming the effect | `bringup.sh up` (with `--no-side-cameras` option), `bringup.sh down`, `rr up`, `rr restart`, `rr down`, `rr perception up`, `rr perception down`, `rr rec <name>`, `rr recstop` |
| Mode | Confirmation, plus the preconditions in 3.3 | Auto mode, Manual takeover, `lite3_manual`, `lite3_eai`, `lite3_xai` |
| Motion | Typed confirmation ("GO") and the preconditions in 3.3 | `rr go` |
| Live scoring | Typed confirmation | `bringup.sh up -- dry_run:=false` (or `rr perception up dry_run:=false`) |
| Practice | Hidden behind a "practice" switch, labelled "not allowed in competition" | `rr stairs i j`, `rr terrain i j`, `rr curtain i j k l [s]` |

A command that is still running blocks a second command of the same tier (except Stop, which is never blocked and runs on its own ssh connection if the shared one is busy).

### 3.2 Composite buttons

They replay the sequences the guides prescribe, step by step, stopping at the first failure:

- **Auto mode** (guide Part 7.1): `ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716739, size: 0, type: 0}"` (553716739 is `0x21010C03`, autonomous mode), then `lite3_auto`. Ends with "check the App shows auto": the robot's mode is not reported through ROS (mission_nav spec, "Mission start").
- **Manual takeover** (guide, "Stopping the robot"): `rr manual`, then `lite3_manual`, then "use the remote".
- **Full bring-up**: `bringup.sh up [--no-side-cameras]`, waiting for `ALL UP` or `NOT READY`, and showing the guide's next step on `NOT READY` (`bringup.sh down`, keep still, `up` again).
- **After the run**: `rr stop` if moving, `rr recstop`, `bringup.sh down`, then the log copy (3.6).

### 3.3 Preconditions (checked before the confirmation dialog, overridable with a reason that goes to the log)

- No `lite3_*` alias, auto-mode line or other publisher is offered until the navigation stack has started once since the robot's last boot (stack pid start time later than `uptime -s` on the robot). This is the QoS trap of BRINGUP_QUICK.md step 3 and the guide's Part 2.
- `rr go`: navigation stack running and READY seen, mission state PAUSED or UNKNOWN, link green, recording running (warning only).
- `lite3_eai`: auto mode requested in this session (the robot cannot enter autonomous mode while in AI, mission_nav spec 2.7); a reminder that the organiser rule allows AI only from the cell before the stairs to the cell after.
- `lite3_xai`: reminder that a normal gait must follow (`rr go` does it when its AI state file says AI).

### 3.4 The lab aliases

- The four aliases are in the robot's `~/.bashrc`, not in this repository. Each publishes one `MotionSimpleCMD` on `/simple_cmd` with `type: 0` and `--once` (verified 2026-11-26, the owner pasted the robot's `~/.bashrc`; the codes match mission_nav spec 2.7):

  | Alias | `cmd_code` | Meaning |
  |---|---|---|
  | `lite3_auto` | `0x21010C03` | autonomous mode |
  | `lite3_manual` | `0x21010C02` | manual mode |
  | `lite3_eai` | `0x21010528` | enter AI state |
  | `lite3_xai` | `0x2101052B` | exit AI state |

  Each line has the form `ros2 topic pub /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 0x21010528, type: 0}" --once`.
- Aliases are not expanded in a non-interactive ssh command, and a stock `~/.bashrc` returns early in one. The dashboard therefore runs them with `bash -ic '<alias>'`, and on connecting runs `bash -ic 'alias'` once to show the definitions in the console, so the operator sees exactly what will be sent.
- The aliases bypass `run_robot.sh`, so its AI state file (`/tmp/mn_ai_state`) does not change when `lite3_eai` or `lite3_xai` is used. The dashboard says so next to the AI indicator. A fix belongs to mission_nav (section 9).

### 3.5 ssh mechanics

- OpenSSH through `QProcess`, never blocking the UI: `ssh -o ControlMaster=auto -o ControlPath=~/.ssh/cm-%r@%h:%p -o ControlPersist=120 -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3 user@$R`. One shared connection makes each command start in about the round-trip time, and polling costs almost nothing.
- Login: if the robot accepts only a password, the operator opens the master connection once in a terminal (`ssh -M ...`, password typed there) and the dashboard reuses it; key login (`ssh-copy-id`) is better but changes the robot's `authorized_keys` (owner decision, section 8).
- Each command has a timeout from the YAML (`rr up` 150 s, matching `READY_TIMEOUT_S` 120 s; `rr status` 15 s). On timeout the local ssh is killed; the remote stack itself is detached (`setsid nohup` in `run_robot.sh`) and keeps running, as with a dropped terminal.
- Arguments typed by the operator (bag name, cells) are validated (`[A-Za-z0-9_-]+`, integers) and quoted with `shlex.quote`.

### 3.6 Laptop-side commands

- Deploy: `ROBOT=user@$R bash src/mission_nav/tools/deploy_robot.sh`, output streamed, `ALL PASS` highlighted.
- Copy logs: `rsync -a user@$R:~/mn_logs/ ~/robot_logs/<date>/mn_logs/`, with progress.
- Open RViz with the guide's settings (fixed frame `arena`, `/map` transient local, the two marker topics, TF) from a saved `.rviz` file in the package.
- No address choice: the NUC is always `192.168.1.79` (cable or hotspot).

### 3.7 Workstation (deferred)

The workstation (`192.168.10.109`, on RI_network) runs the detector when perception offloads compute (`compute:=workstation`, perception spec 6.8). Reaching both from one laptop needs two Wi-Fi links (NUC hotspot and RI_network). In the dashboard this would be small: a `host` field per command in the YAML, a second ssh master connection, a second link field, and workstation commands (`perception_workstation.launch.py` up/down, its log, `top`). The cost is outside the code: Windows routing for two Wi-Fi adapters into WSL, and DDS discovering over both interfaces, neither tested. Decision (Anton, 2026-11-25): not supported now; the workstation is operated from a separate laptop. The command table keeps a `host` field (only `nuc` defined), so adding it later is a configuration change.

## 4. How it is built

### 4.1 Technology: PyQt5 desktop app with rclpy (recommended)

PyQt5 5.15.6 (with `python_qt_binding`), OpenCV 4.5.4, numpy, rclpy and tf2_ros are already on the laptop, and WSLg displays Qt windows. **No new dependency**: nothing to install outside the workspace (AGENTS.md 5).

Rejected:

| Option | Why not |
|---|---|
| Foxglove Studio + `foxglove_bridge` | Good generic panels, but needs an apt install (bridge) and an app install; no ssh commands; our custom messages need the bridge built against the workspace; layouts are less suited to our task tables. Worth a look after the competition |
| Web page (rosbridge or a small HTTP server) | New dependencies (rosbridge or an async web server); more code for the same result on one laptop |
| An rqt perspective (several rqt plugins) | Still scattered panels; custom tables and the ssh console would be custom rqt plugins anyway |
| Publishing robot commands from the dashboard over DDS | QoS trap of the domain bridge; adds a publisher to the contract topics; the ssh route keeps the dashboard read-only |

### 4.2 Structure

New `ament_python` package `src/perception/lite3_dashboard/` (kept out of `lite3_perception` so nothing in the robot's runtime changes):

```
lite3_dashboard/
  package.xml, setup.py, setup.cfg, resource/
  config/dashboard.yaml        hosts, workspace path, topics, QoS, poll periods, command table
  config/arena.rviz            RViz layout of the guide's Part 7.3
  lite3_dashboard/
    core/                      pure Python, no ROS, no Qt: unit-tested
      commands.py              command table, tiers, argument validation, quoting
      preconditions.py         rules of 3.3 from a status snapshot
      ssh.py                   ssh command-line builder (ControlMaster, timeouts)
      parse.py                 parsers for rr status, bringup.sh status, top, curl health
      model.py                 run model: latest message per topic, tables, ages, rates
      geometry.py              arena <-> pixel, cell index, hint drawing geometry
    ros_bridge.py              rclpy node in a background thread; subscriptions -> model
    ui/                        Qt widgets: status bar, map view, tabs, camera, console
    app.py                     entry point: ros2 run lite3_dashboard dashboard
  test/                        pytest, flake8, pep257
```

- **Threads.** rclpy spins in a background thread (`MultiThreadedExecutor`); callbacks only update the model under a lock. A Qt timer redraws at 5 Hz. ssh runs in `QProcess`, which is asynchronous. Nothing blocks the UI or the executor (AGENTS.md 9).
- **QoS.** Contract topics with their contract QoS (SPEC 7.1), so transient-local topics (`/reports`, `/mission/state`, `/launch_seq/status`, `/perception/attention`, `/map`, the mission_nav cell lists) arrive on connect. Images best effort, keep last 1.
- **TF.** `tf2_ros.Buffer` and `TransformListener` for `arena -> map` and `arena -> base_footprint`.
- **Message types** from `lite3_interfaces`, `lite3_perception_interfaces` and standard packages. No mission_nav package is a dependency: its cell lists are standard messages.

### 4.3 Load on the NUC and the link

Each subscription from the laptop makes the NUC send that topic over the network. The dashboard therefore never subscribes to `/livox/points`, raw images, `/mission_nav/scan` or `/imu/data`. Estimated steady load without a camera: small messages at a few kB/s, `/tf` at about 60 Hz, `/map` on change. With one camera on: up to about 1.5 MB/s. The Health tab shows the dashboard's own received bytes per second, so its cost is visible. If even that proves too much on Wi-Fi, the camera tab stays off during runs.

## 5. Gate tests

This work is not one of the spec's phases (section 8, question 1), so these are proposed acceptance tests.

| ID | Test | Type |
|---|---|---|
| D-A1 | `colcon test --packages-select lite3_dashboard`: flake8, pep257 and unit tests pass | AUTO |
| D-A2 | Unit tests: every command in the YAML builds the expected ssh line; operator arguments are validated and quoted (injection attempts rejected); tiers and preconditions give the expected enable/confirm result for a table of status snapshots (including "no stack since boot" blocking all aliases, and Stop never blocked) | AUTO |
| D-A3 | Parsers: recorded outputs of `rr status`, `rr perception status`, `bringup.sh status`, `top -bn1` and the health `curl`s (captured as fixtures from the guides and logs) give the expected status snapshot; unknown output gives "unknown", not a crash | AUTO |
| D-A4 | Headless run (`QT_QPA_PLATFORM=offscreen`, isolated `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY=1`): perception's contract samples (`samples/contract/`) and a fake `/mission/state`, `/launch_seq/status`, `/map` and TF are published; after 5 s the model holds the expected task rows, hint table, mission state and robot pose, and the dashboard has published no topic (`ros2 topic info` shows no publisher from its node) | AUTO |
| D-A5 | Command runner against a local stand-in: the ssh builder is pointed at `bash -c` with a fake `run_robot.sh` that prints canned output; streaming, exit codes, timeouts (a sleeping command is killed at its timeout) and the log file work | AUTO |
| D-H1 | Bag replay on the laptop: walk A or B bag played with the arena frame; map, robot trail, hints, QR and cell scenes appear where RViz and the history entries put them | HUMAN |
| D-H2 | Live, robot standing still in `lite3_manual`, both stacks up in dry run: every status bar field is correct against the terminals (`rr status`, App, `top`); the Read commands match the same commands typed in a terminal; the dashboard's received bandwidth with camera off and on is recorded | HUMAN |
| D-H3 | Live, owner at the remote: Stack, Mode and Stop buttons each do what the same typed command does (Auto mode shows auto on the App, Manual takeover hands over to the remote, Stop holds the robot, AI enter/exit if unlocked), and a pulled Wi-Fi link turns the status bar red within 10 s | HUMAN |

The agent runs D-A1 to D-A5. D-H1 to D-H3 are run by the owner; procedures will be written here before they are needed (AGENTS.md 4.3). The agent never runs a Mode, Motion or Stop command against the real robot.

## 6. Tasks, in order

Stage 1 is the minimum useful dashboard; each stage ends usable.

**Stage 1: status and commands (target: 26 Nov morning)**

1. Package skeleton, config YAML, entry point, lint tests. D-A1.
2. `core/commands.py`, `core/ssh.py`, `core/preconditions.py` with unit tests. D-A2.
3. Command panel and console with `QProcess`, log file, Stop button and shortcut. D-A5.
4. `core/parse.py` and the status bar's ssh-polled fields (stacks, AI file, commit, CPU, server health). D-A3.
5. ROS bridge for `/mission/state`, `/mission/start`, `/launch_seq/status`, `/reports`, `/perception/task_status`, `/perception/alerts`, `/rosout`; Tasks tab and Alerts tab. D-A4 (first part).

**Stage 2: map**

6. `core/geometry.py`; map view with `/map`, cell grid, TF pose and trail.
7. Hints, attention requests, task markers, cell scenes, mission_nav cell lists, final tape; cell detail panel. D-A4 complete; D-H1.

**Stage 3: cameras, scenes, health**

8. Camera tab (debug or compressed images, boxes by stamp, bandwidth readout).
9. Scenes tab (mosaic and backend answers) and QR tab.
10. Health tab (local rates and ages; `bringup.sh status` rates on request); laptop-side commands (deploy, rsync, RViz, address pick).

Then D-H2 and D-H3 with the owner. A history entry after each stage.

## 7. Facts to verify before relying on them

| Fact | How | Status |
|---|---|---|
| Definitions of `lite3_auto`, `lite3_manual`, `lite3_eai`, `lite3_xai` | `bash -ic 'alias'` on the robot (or the owner pastes them) | Verified 2026-11-26 (owner pasted the robot's `~/.bashrc`; section 3.4) |
| `bash -ic '<alias>'` over ssh runs the alias correctly (and its `--once` publish matches the bridge, mission_nav history on `-w`) | Owner runs `ssh user@$R "bash -ic 'alias lite3_auto'"` | UNVERIFIED |
| Robot ssh login method (password or key) | Owner | UNVERIFIED |
| `/mission/start`, `/mission_nav/exploration/markers`, Nav2 plan topic: names and types live | `ros2 topic list -t` on the robot with the stack up | names from the mission_nav guide and spec; live check UNVERIFIED |
| `/perception/debug/<camera>/image/compressed` enabled on the robot | `perception.yaml`, `ros2 topic list` | to check |
| Laptop receives `/tf` and `/map` over Wi-Fi at usable rates with both stacks up | D-H2 | UNVERIFIED |
| `uptime -s` and the stack pid start time are comparable on the NUC VM (for the "since boot" check) | Run both on the robot | UNVERIFIED; if not, the check falls back to a warning |

## 8. Open questions for the owner

1. **Naming and gate.** This is tooling outside the spec's phases P0-P9. Keep it as `PLAN_DASHBOARD_PERCEPTION.md` with its own acceptance tests (section 5), or number it as a phase?
2. **Package.** New `src/perception/lite3_dashboard/`, as above? It also builds on the NUC with everything else (pure Python, a few seconds, never started there).
3. **ssh login.** May the laptop's key be added to the robot (`ssh-copy-id`), or should the dashboard use a master connection opened by hand with the password?
4. **`rr go` button.** Include it (typed confirmation), or leave starting the run to the terminal?
5. **Scope for tomorrow.** Stage 1 only before the competition, stages 2-3 if time allows?

## 9. Proposals for mission_nav (not to be done here)

To Luke, for `src/mission_nav/tools/run_robot.sh`; the dashboard works without them:

- `rr ai on|off`: send enter/exit AI through `rr`, so the AI state file stays true when AI is switched by hand.
- `rr status --short`: one `key=value` per line (stack, perception, recording, state, AI, ready), so the dashboard does not depend on the wording of the human-readable output.
- `rr mode auto|manual`: the auto-mode pub line plus the alias in one step, as the guide prescribes.

## 10. Risks

- **A button that moves the robot.** Mitigated by tiers, typed confirmation, preconditions, and the rule that the agent never runs them on the robot. The remote stays the real stop; the dashboard says so whenever the link is red.
- **Competition rules.** During the run the team may only stop, take over manually, or stop in the final cell; no parameters may be changed (SPEC 1). A "run in progress" lock (from `/mission/start` until `rr stop` or manual) disables everything except Stop, Manual takeover and Read.
- **Wi-Fi load** from the dashboard's own subscriptions (4.3). Measured in D-H2; cameras off during runs if needed.
- **Output parsing** of `rr` and `bringup.sh` breaks if their wording changes. Parsers fail to "unknown", and the raw output is always in the console. Proposal `rr status --short` (section 9) removes the risk.
- **Time.** Two days to the competition. Stage 1 first; the terminals remain the documented procedure in every guide.

## 11. Stage 1: how to run, and HUMAN test D-H2 (stage 1 part)

Built 2026-11-25 on `perception/dashboard`. On the laptop (WSL):

```bash
cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_dashboard && source install/setup.bash
export ROS_DOMAIN_ID=9
ros2 run lite3_dashboard dashboard            # robot: ssh user@192.168.1.79
ros2 run lite3_dashboard dashboard --local ~/hegotthatdawginhim --no-ros   # try it without the robot
```

Prerequisite, once: key login to the robot (approved): `ssh-copy-id user@192.168.1.79`, then `ssh -o BatchMode=yes user@192.168.1.79 true` must print nothing and return 0. The dashboard uses `BatchMode`, so without a key every probe fails and the link shows red.

**D-H2, stage 1 part** (owner; robot standing still in `lite3_manual`, no command that moves it):

1. Setup: laptop on the robot hotspot or cable; dashboard started as above; in parallel one ssh terminal as in the guide's Part 4.
2. Before `bringup.sh up`: link green; nav, perception, rec off; the Robot mode buttons refuse with "our stack has not started since the robot booted" (if the robot was power-cycled). Press "show lab aliases": record the four `lite3_*` definitions (this verifies `lite3_eai` / `lite3_xai`).
3. Press `bringup.sh up (dry run)`; confirm. Expect the same output as in a terminal, ending `ALL UP`; within 10 s nav and perception turn on and scoring shows DRY RUN.
4. Compare each status field with the terminal: `rr status`, `top`, `git log -1`, the course server `curl`s. Record any mismatch.
5. Tasks tab: rows M01-M05 from `/reports` (compare `ros2 topic echo /reports --once`). Alerts tab: WARN and ERROR lines of both stacks.
6. Unplug or leave Wi-Fi: within 12 s the link field shows "NUC LINK DOWN: use the remote". Reconnect: it turns green again.
7. Press `bringup.sh down`; confirm; nav and perception turn off.
8. Pass: every field matches the terminal; commands give the same output as typed; link loss shown within 12 s. Record: the alias definitions, mismatches, the console log file (`~/robot_logs/<date>/dashboard_*.log`), the dashboard commit.

## 12. Stage 2: the map, and HUMAN test D-H1

Built 2026-11-25. Layout as section 2: status bar; map (left) and tabs Tasks, Hints / attention, Cell, Alerts / log (right); commands with Stop always visible, and the console (bottom).

- **Map** (`ui/map_view.py`, geometry and storage in `core/arena.py`): `/map` placed by TF `arena -> map`; cell grid from `lite3_bringup/config/arena.yaml`, indices over the mapped area; robot from TF `arena -> base_footprint` (grey once the TF is over 2 s old) and its trail; hints by kind with id and confidence, faded after `hint_fade_s`; mission_nav's stairs cells (solid), terrain cells (hatched), curtain sides and final cell with the tape point; task badges at their cells coloured by status; attention requests as a yellow ring and point with time to expiry; perception's cell-map scene labels; exploration markers (cube lists, lines, text) and the Nav2 `/plan`; a LIDAR COVERED banner. Wheel zooms, drag pans, double-click or Fit fits, "follow robot" keeps it centred.
- **Cell tab**: click a cell for its scene label, mission_nav flags, tasks, hints, attention requests, the last scene results per backend (`/perception/scene_results`) and located detections (`/perception/located`), newest first.
- **Hints / attention tab**: hints by `hint_id` (kind, cells, position, confidence, age, times seen) and open attention requests. Request expiry uses each request's own lifetime (`expires` minus its stamp), so the laptop's clock offset does not matter; a request with no valid `expires` is shown for 60 s.
- New subscriptions (all small): `/map` (on change), `/tf`, `/tf_static`, `/plan`, the hint, attention, cell-list, final-boundary, lidar-covered, marker, scene-result and located topics. Still no images and no point clouds.

**D-H1** (owner, laptop only, no robot):

1. Setup, three terminals, all with `source install/setup.bash` and `export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1`:
   - T1: `ros2 launch lite3_perception perception_bag.launch.py` (VLM backend as for the P6 replays, or none).
   - T2: `ros2 bag play <walk B bag, LITE3_BAG_WALK_CELLS> --clock`. If the bag has no `map -> arena` transform, also run `tools/arena_frame.py` as in the recording guide (UNVERIFIED which walk bags carry it).
   - T3: `ros2 run lite3_dashboard dashboard --local ~/hegotthatdawginhim` (commands and probes run locally; the link field reports the local machine).
2. Watch the whole bag. Expected: the map grows; the robot and its trail follow the walk; stairs, terrain, slots, curtain and final-tape hints appear at the cells and times in the walk B truth and history entries; task badges and cell scene labels appear as the replay resolves them; clicking a scene cell lists its VLM results and detections.
3. Compare with RViz (fixed frame `arena`, `/map`, `/reports/markers`, `/perception/debug/cell_map`) at three moments: positions agree to the grid line.
4. Pass: map, pose, hints and tasks agree with RViz and the truth; no error in T3. Record: the bag name, dashboard commit, screenshots at the three moments, any disagreement.

## 13. Stage 3: cameras, scenes, QR, health, laptop commands

Built 2026-11-25.

- **Camera view** (under the tabs): off by default; one of front, left, right. Source is only the detector's debug image (`/perception/debug/<camera>/image/compressed`), annotated and downscaled, which the detector builds only while subscribed and at most `debug_image_rate_hz` (1 Hz) per camera (perception spec 6.1, history 2026-11-25). This replaces section 2.4's fallback to the camera topics: a subscriber cannot throttle a publisher, and `/cam_*/image_raw/compressed` would start full-rate encoding on the NUC. The dashboard holds a subscription only while a camera is selected (best effort, keep last 1) and shows frames per second, KB/s and the frame age.
- **Scenes tab**: the last 10 scene queries (`/perception/scene_requests`: cell, views, the mosaic sent) with each backend's answer (`/perception/scene_results`: scene, objects, hazards, person, QR, confidence, latency, evidence, or the error). The mosaics are a few per minute, up to 1024 x 768 JPEG.
- **QR tab**: decoded texts with camera and time; `qr.stray_texts` (`J`) flagged as not mission codes.
- **Health tab**: every subscribed topic with message count, rate over 10 s, time since the last message and, for images and maps, KB/s; the dashboard's total received KB/s. Heavy robot topics are not subscribed; `bringup.sh status` gives their rates.
- **Laptop commands** (step kind `local`, run in `laptop.workspace`): deploy (`deploy_robot.sh`, Bring-up tier), copy robot logs (`rsync` to `~/robot_logs/<date>/mn_logs/`), open RViz with `config/arena.rviz` (fixed frame `arena`, map, TF, exploration, report and cell-map markers, plan). `{robot}`, `{date}` and `{rviz}` come from the configuration and are quoted like operator input.

**Added to D-H2** (owner, robot standing still, both stacks up, after deploying the commit with the debug-image change):

9. With the camera view off, `rr cpu`; then the front camera on for 60 s, `rr cpu` again; then left, then right. Pass: the view updates about once a second with boxes drawn, the Health tab shows under about 100 KB/s for the camera, and NUC CPU differs by no more than a few percent between off and on. Record the four `rr cpu` outputs and the KB/s.
10. Scenes tab: with perception querying (walk the robot by remote between two cells), each new query shows its mosaic and both backends' answers within their latency. QR tab: hold a code in front of a camera; its text appears.
11. Press "open RViz (arena preset)": RViz opens on the arena frame with the map and markers. Press "copy robot logs": the files arrive under `~/robot_logs/<date>/mn_logs/`.

## 14. Changes after use (2026-11-26, owner)

- **One click runs every command.** No confirmation dialogs, no typed GO or LIVE, no typed override reason. This replaces the confirmations of section 3.1 and the blocking of section 3.3. Preconditions are still checked: a button whose preconditions fail has an amber border and lists the reasons in its tooltip, and pressing it writes them to the console as `note:` lines. The only things that keep a command from starting are the same command still running (its button is greyed) and a parameter that does not validate (rec name, cell numbers); both are said in the console. The tier lock (one command per tier at a time) is gone, so for example `bringup.sh down` can be pressed while `bringup.sh up` is still waiting.
- **Survivors tab**, beside QR: per cell, the detector's survivor sightings (valid and rejected, best score, last reject reason), VLM scene-box sightings, the VLM scene answers' "person visible" (yes / no), and the survivor task reported for that cell; below, the recent sightings from `/perception/located`, newest first. Classes counted: `survivors.class_markers` (`survivor`, `printed_person`).
- **Command panel without scrolling:** groups side by side (Run and robot mode, Bring-up with the LIVE buttons in red, Read and laptop), filled down their columns, at most 5 rows; each command has a two-line `short` button text in the YAML (full label and steps in the tooltip); Stop, the safety note and the practice switch share one row; the practice group is stacked under Run and robot mode. Checked at 1900 x 1060 and 1600 x 900: no scrolling.
- **Map legend:** a "Legend" drop-down above the map (`ui/legend.py`) explains every colour and shape, replacing the one-line legend on the map.
