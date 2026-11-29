# Operator dashboard

Package `src/perception/lite3_dashboard`. Started on the laptop with `ros2 run lite3_dashboard dashboard`.

## 1. Why

Until 25 Nov a run was watched through three ssh terminals (`rr status`, `rr perception status`, `rr cpu`), `ros2 topic echo`, RViz and `rqt_image_view`, and operated by typing commands, some of them long `ros2 topic pub` lines. With two days left and a six-minute run, the team needed one screen that shows the state of both stacks, the robot and the run, and runs every operator command from a button.

Design rules:

- **Read-only on ROS.** The dashboard publishes nothing and calls no ROS service. Every action is an ssh command to the same scripts an operator would type. This keeps the interface contract untouched, avoids a known QoS trap of the robot's domain bridge (the first publisher of `/simple_cmd` after boot fixes its durability), and means the dashboard can never move the robot by itself.
- **Laptop only.** Nothing new runs on the NUC. Its only cost to the robot is the topics it subscribes to, so it never subscribes to the lidar, raw images or the IMU.
- **The terminals stay the fallback.** Every button runs a command that also works typed, and the remote's stop button always works.

## 2. Screen

![Dashboard during a replay of walk B](media/dashboard_tasks.jpg)

| Area | Shows | Source |
|---|---|---|
| Status bar | Link to the NUC and round-trip time; mission state (large, coloured); run state; AI gait state; scoring mode (live in red); reporting gate; stacks up or down; robot commit against the laptop's; course VLM and scoring server health as seen from the robot; NUC CPU and memory; launch-alignment status | `/mission/state`, `/mission/start`, `/launch_seq/status`, `/perception/reporting`; ssh probes every 5 s and 30 s |
| Arena map | Occupancy grid, cell grid, robot and trail, hints by kind, what navigation made of them, task markers, resolved scenes, attention requests, the planned path | `/map`, TF, `/perception/hints`, `/mission_nav/*`, `/reports`, `/perception/debug/cell_map`, `/perception/attention`, `/plan` |
| Tabs | Tasks; hints and attention; cell details (click a cell); status in full; alerts and log; scenes (last mosaic and each backend's answer); QR decodes (stray codes flagged); survivors per cell; topic health | perception topics, `/rosout` (warnings and above) |
| Camera | One camera at a time, with the detector's boxes, at most 1 frame per second | `/perception/debug/<camera>/image/compressed` |
| Commands | One button per operator command, in three columns: run and robot mode, bring-up (live scoring in red), read and laptop | `config/dashboard.yaml` |
| Console | Each command's output, streamed, with exit code and duration; also written to a log file per session | ssh |

![Scenes tab at the end of the replay: the last cell-query mosaic and each backend's answer](media/dashboard_scenes.jpg)

The camera stream costs bandwidth on Wi-Fi, so the detector builds its annotated debug images only while someone subscribes, at most once a second per camera, downscaled to 640 px. With no viewer they cost nothing, so they stayed enabled in competition runs.

## 3. Commands

The command table is YAML, so a command is added or corrected without code changes. Each entry has a label, a two-line button text, its steps (ssh commands, the run script `rr`, `bringup.sh`, the lab aliases, or laptop-side commands), a timeout and its preconditions.

| Group | Examples |
|---|---|
| Stop | `rr stop`: always enabled, its own ssh connection if the shared one is busy, F12 |
| Run and robot mode | GO, FINISHED (final submissions, then stop), auto mode, manual takeover, AI gait on and off, reporter on and off (for carrying the robot), launch alignment |
| Bring-up | `bringup.sh up` in its variants (dry run, live, without side cameras, with the workstation detector), down, reset in the start cell, reset after a run, recording |
| Read and laptop | status, CPU, health checks, robot commit, copy robot logs, deploy to the robot, open RViz with the arena layout |

- **ssh mechanics.** OpenSSH through `QProcess`, never blocking the UI, over one shared master connection (ControlMaster), so each command starts in about one round-trip. Each command has a timeout; on timeout the local ssh is killed, while the remote stacks are detached and keep running, as with a dropped terminal. Operator arguments (recording names, cells) are validated and shell-quoted.
- **Lab aliases.** The robot's mode commands (`lite3_auto`, `lite3_manual`, `lite3_eai`, `lite3_xai`) are aliases in the robot's `~/.bashrc`, which a non-interactive ssh command does not expand. The dashboard runs them with `bash -ic`, shows their definitions in the console on connect, and stops a step after a timeout so a hanging publisher cannot block the next command.
- **Preconditions, not confirmations.** After the first use on the robot (26 Nov), confirmation dialogs and typed confirmations were removed: in a six-minute run they cost time. Preconditions are still checked (for example "no mode command before the navigation stack has started once since boot", because of the QoS trap). A button whose preconditions fail has an amber border and lists the reasons in its tooltip and the console, but still runs.

## 4. How it is built

- **PyQt5 and rclpy,** both already on the laptop: no new dependency. Foxglove (needs installs, no ssh commands), a web page (new dependencies) and an rqt perspective (still scattered panels) were rejected.
- **Threads.** rclpy spins in a background thread and its callbacks only update a model under a lock. A Qt timer redraws at 5 Hz. ssh runs in `QProcess`, which is asynchronous.
- **QoS.** Latched contract topics are read with their contract QoS so they arrive on connect. `/tf`, `/map` and `/rosout` are read best effort, so the robot's publishers never wait for the laptop's acknowledgements over Wi-Fi (an integration run showed transforms arriving 7-14 s late while a reliable subscriber was connected; the likely cause, not proven). The latched map is fetched once with a reliable subscription that is then dropped.
- **Structure.** As in perception, logic is in a ROS-free, Qt-free `core/` (command table, preconditions, ssh command lines, status-output parsers, the run model, arena geometry), unit-tested; `ros_bridge.py` and `ui/` are thin.
- **New run, clean map.** When the arena frame moves (the robot software was restarted for a new attempt), the dashboard clears the last run's map, trail, hints, tasks and survivors, so an old run is never drawn in the new frame.

## 5. Built in stages

The dashboard was built in three stages so that each was useful on its own, the terminals remaining the fallback:

1. **Status and commands** (25 Nov morning): status bar, command buttons, console, alerts.
2. **Map** (25 Nov): the arena view with everything perception and navigation publish.
3. **Cameras, scenes, QR, health, laptop commands** (25 Nov evening).

Then changes from use on the robot (26-27 Nov): one-click commands, the Survivors and Status tabs, a command panel without scrolling at 1900 x 1060 and 1600 x 900, a map legend, the arena selector for live scoring, the FINISHED and LAUNCH ALIGN buttons, and the reset buttons.

## 6. Testing

| Test | Type | Result |
|---|---|---|
| flake8, pep257, unit tests (`colcon test --packages-select lite3_dashboard`) | AUTO | 93 tests, 0 failures at the last full run (27 Nov); the last change (alias timeouts) re-ran its two test files, 48 passed |
| Every command in the YAML builds the expected ssh line; operator arguments validated and quoted (injection attempts rejected); preconditions for a table of status snapshots | AUTO | pass |
| Parsers on recorded outputs of `rr status`, `bringup.sh status`, `top` and health checks; unknown output gives "unknown", never a crash | AUTO | pass |
| Headless run (`QT_QPA_PLATFORM=offscreen`, isolated domain): contract samples and fake mission state, map and TF in; the model holds the expected rows, and the dashboard has published nothing | AUTO | pass |
| Command runner against a local stand-in: streaming, exit codes, timeouts, log file | AUTO | pass |
| D-H1: walk B replayed through all perception nodes, the real dashboard offscreen on the same domain, screenshots every 30 s compared with `truth.yaml` | HUMAN (run by the agent, judged by the owner) | robot cell right at 27 of 30 truth stops (the 3 others: map drift of 3 cm past a boundary, and the curtain push itself); all four scenes, all five tasks, the QR text and the hints at their true features |
| D-H2 and D-H3: on the robot, status fields against the terminals; each button against the same typed command | HUMAN | used on the robot from 26 Nov; ssh side confirmed on the robot |

The D-H1 replay also found two bugs, both fixed before the competition. The robot pose was missing when navigation was down, because `base_footprint` comes from navigation; it now falls back to `base_link`. And Fit zoomed out to the whole 37 x 37 m SLAM map; it now frames the robot, trail, hints, tasks and requests.

## 7. Capture for the report

`tools/capture_replay.py` in the package runs the real window offscreen during a bag replay and writes an H.264 video and stills (see [MEDIA.md](MEDIA.md)). In a replay the command target is the local machine, not the robot, so the ssh fields of the status bar (link, NUC CPU, robot commit, stacks) show the dev machine's values or "off"; everything drawn from ROS topics is the replay's.
