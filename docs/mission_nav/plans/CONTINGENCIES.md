# Contingencies during a run (operator playbook)

For the operator and the spotter on competition day. One section per case: how you notice it, what to press, what the software does, and how the run continues. The dashboard buttons are named as they are on 26 Nov (Anton's dashboard). The desktop agent is renaming them overnight (plan D3), so the new label is given in brackets where it is known. The terminal command always works: type it in terminal 1 on the robot (`rr` = `bash src/mission_nav/tools/run_robot.sh`).

**State of the software:** on `main` since 26 Nov (overnight plan L1-L3 and the launch alignment, merged before the robot tests on Luke's instruction). Simulation results are in `HISTORY_MISSION_NAV.md`, entry "L3". Nothing here has run on the robot yet; morning test H4 checks case 3.

Rules that hold in every case:

- **The remote's stand/sit button is always the first stop.** It works even while our software runs and when the link is down.
- **The robot never reverses in the start cell** (since 26 Nov evening): a backward command there is refused, whoever sends it (`rr status`: `backward command ... refused in the start cell`). If it stands still at the start with that line repeating, Nav2 is asking to back up: `rr stop`, check the transform age (case 4), `rr go`.
- **Use `rr stop` and `rr go`, never `rr restart`, once the run has begun.** `rr restart` throws the map away and takes the pose where the robot stands **as the new start cell (0, 0)**. Away from the start cell, every cell after that is wrong (run3, 25 Nov). It is only for a new attempt with the robot back on the start cell, and only with perception down (guide Part 8). Once a run has begun, `rr restart` prints a warning and, at a terminal, waits 10 s so you can press Ctrl-C.
- Every `rr go` asks again for the run's ordinary gait and gives it about 3 s to settle before the first goal. The map, the cells already passed and the hints are kept across `rr stop` / `rr go` and across manual driving: SLAM keeps running the whole time.

---

## 1. Emergency stop during a run

**You notice:** something unsafe (a person, a fall, a wrong turn towards the stairs edge). Spotter's call.

**Press:**

1. Remote: **stand/sit**. The robot sits.
2. At once: dashboard **STOP (rr stop)** [Stop], or `rr stop`. Our stack pauses: mission state `PAUSED`, the pause lock on, the Nav2 goal cancelled. If the robot was on the stairs, on a terrain tile or pushing a curtain, that sequence is abandoned too. Without this step, Nav2 keeps trying to drive a sitting robot and its goals fail. A failed goal counts against that cell: after two, exploration writes the cell off.
3. Clear the hazard. Remote: **stand/sit** again, so the robot stands. Wait until it is still.
4. If the App does not show auto mode any more: **Auto mode** [Robot mode: Auto], or `rr auto-mode`.
5. Dashboard **GO (rr go)** [Continue], or `rr go`.

**What the software does:** exploration carries on from where the robot stands, with the map, the cells passed and the hints kept. The robot is not sent back to an abandoned stairs, terrain or curtain sequence as if nothing had happened. Exploration chooses again from the current pose (it may well choose the same crossing again).

**On the stairs:** `rr stop` first, before stand/sit. The robot stops and stays standing, still in the AI gait. What stand/sit does on a step in the AI state is UNVERIFIED; the spotter decides. After a stop on the stairs, `rr go` exits the AI state before the ordinary gait (the AI state file).

**Check afterwards:** `rr status` shows `stop service`, then `start service` and `ordinary gait requested at the start`.

**Tested (simulation, arena_a):** the robot sat down for 10 s after three cells, `rr stop` 2 s later, stood up, `rr go`: exploration completed, every required cell passed, no collision (`test_l3_sim_estop.py`). A stop during a terrain crossing: `PAUSED`, the crossing's late result ignored, `rr go` explores on with the gait asked again (`test_mission_flow_p5.py` test 8).

---

## 2. One or more cameras not working

**Before the run** (the bring-up preflight fails on `/dev/camera1` or `/dev/camera2`): power-cycle the whole robot (guide Part 5). If that does not fix it, or there is no time: dashboard **bringup.sh up --no-side-cameras**, or `bash src/perception/lite3_perception/tools/bringup.sh up --no-side-cameras`. The front camera then does all the detection. Expect more detours (attention requests for the sides it could not see) and fewer scenes.

**During the run, a side camera stops:** nothing to press. The dashboard's Alerts tab shows a `side_cameras: ...` line and a detection-loss alert. Perception's supervisor restarts the driver, and the front camera takes over the lost side's share. Navigation is not affected.

**During the run, the front camera stops:** nothing to press. The Alerts tab shows a detection-loss alert for `front`. No new hints, survivors or QR codes come from the front. Exploration goes on exactly as before: navigation runs on the lidar alone and never needs the cameras. Hints already received are kept. After the run, tell Anton (`rr perception status`, newest `~/mn_logs/perception_*.log`).

**Do not** restart perception mid-run (`rr perception down` / `up`). It is possible, but perception's state is lost (tasks, votes) and navigation does not need it.

**Tested:** nothing new on our side. Perception's camera-loss handling is perception's (their spec 6.1, 10.7; their HUMAN test of 23 Nov).

---

## 3. Manual teleoperation

**When:** the robot is stuck where the escape step does not get it out, needs carrying past a hazard, or the spotter wants it somewhere else. Moving the robot by hand during a run is a declared manual intervention (booklet rules). Say it out loud to the marshal.

**Press:**

1. Dashboard **Manual takeover (rr manual + lite3_manual)** [Robot mode: Manual], or `rr manual-mode`. It (a) turns our output off (`rr manual`: state `MANUAL`, lock on, goal cancelled), (b) sends the 2 Hz pub line with the **manual** code 553716738, (c) runs `lite3_manual`. Check that the App shows manual mode; if not, run it again.
2. Drive with the remote. Cells the robot passes now **count as passed**: exploration watches the pose the whole time, and SLAM keeps mapping.
3. Leave the robot standing still, facing open floor if you can.
4. Dashboard **Auto mode** [Robot mode: Auto], or `rr auto-mode`. Check the App shows auto.
5. Dashboard **GO (rr go)** [Continue], or `rr go`.

**What the software does:** exploration resumes from where the remote left the robot. It chooses its next goal from the current pose and the cells still left. Nothing from before the takeover is carried over: no old goal, no stairs or curtain line-up, no failure reported for the goal that was cancelled.

**Fallback, by hand (terminal 2):** `rr manual`, then `ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD "{cmd_code: 553716738, size: 0, type: 0}"`, then `lite3_manual`. Never send the auto line (553716739) before `lite3_manual`.

**Do not** type `lite3_manual` / `lite3_auto` or any pub line after a power cycle before our stack has started: the domain bridge then rejects our commands until the next power cycle. `rr manual-mode` and `rr auto-mode` refuse in that case.

**Tested (simulation, arena_a):** after three cells, `MANUAL`, the remote drove the robot through open sides to the farthest cell not yet passed. The `MANUAL` state lasted at least 20 s. Then `rr go`: the cells driven through counted as passed, exploration completed, no collision (`test_l3_sim_manual.py`). `rr manual-mode` / `rr auto-mode` command forms: `test_run_robot_sh.py`. On the robot: morning test H4.

---

## 4. Navigation stalls

**You notice:** the robot stands or rocks on the spot for a long time, `rr status` shows `goal failed`, `no progress`, `Controller patience exceeded` or `detected collision ahead`, or the state is `PAUSED` with `exploration ended short: N cells seen but not reached`.

**Automatic first:** the escape step (since 25 Nov). After a blocked turn, repeated turns without moving, or 20 s without progress, the robot steps 0.2 m forward, left or right (or back) to free space, then Nav2 tries again. Give it about 30 s.

**If it is still stuck:**

1. Dashboard **STOP (rr stop)** [Pause], or `rr stop`.
2. Drive it out: case 3 (`rr manual-mode`, the remote, `rr auto-mode`), to open floor near the cells it has not reached.
3. Dashboard **GO (rr go)** [Continue], or `rr go`.

**Launch box (27 Nov):** `rr up` now starts launch_seq by itself once the stack is ready (`rr status` shows `launch_seq running`; `rr launch-seq up` by hand if not, never while the state is `LAUNCH_ALIGN`). On arriving in the final cell the robot turns to the opening and enters `LAUNCH_ALIGN` by itself; the ball must be on and in clear view by then. `rr launch-align` is still there for an arrival by hand. `rr stop` or the remote ends the alignment at once. `rr manual-mode` and `rr auto-mode` no longer hang in a terminal (the alias runs without one).

**Gaits (27 Nov):** the run's default gait is RUG general obstacle, terrain cells are walked in RUG high step, the stairs in the AI gait. To walk the whole run in high step: `rr hi-step on` (off: `rr hi-step off`; `rr hi-step status`). It is remembered for the next `rr up` and restart until a power cycle, and switches a running stack at its next goal or `rr go`; it is slower (0.15 m/s throughout). A curtain is pushed as soon as the cell on one side is explored, on a hint received at any time in the run. **Robot driven by hand to a cell beside the curtain:** `rr go` there sends it through the curtain first, provided the curtain hint has been received in this stack (`rr status` or the launch log: `curtain between cells ...`) and the map shows the curtain as a wall.

**A stop of about 4 s by itself near a terrain cell is a gait switch, not a fault** (since 26 Nov night): terrain cells are driven through by Nav2 like any other cell, and mission control cancels the goal, stands, asks for the terrain gait (in the cell before) or the ordinary gait (off the tile, level, in a cell without props), and sends the same goal again. The state stays `EXPLORING`. Log: `terrain gait: terrain cell (i, j) ahead; standing for the switch`, `terrain gait kept: <why>`, `ordinary gait: off the terrain, level, no props in this cell; standing for the switch`. To go back to the scripted crossing: `terrain_drive_through: false` for exploration and mission control and `terrain_keepout: true` for the stairs registry (`mission_nav.yaml`), then `rr restart` on the start cell.

**If exploration ended short** (cells left): since 26 Nov evening the software retries by itself, three times, 5 s apart (`rr status`: `exploration ended short ...: retrying by itself`); a terrain crossing that fails no longer pauses either, the robot explores on in the terrain gait. Only after the three retries is the state `PAUSED`. Then: **`rr go` once more.** It asks exploration to retry the cells it wrote off: their failure counts are cleared and exploration resumes (owner's decision, 26 Nov). If they are really blocked, it ends short again after two more tries per cell. Then decide yourself: drive the robot nearer (case 3) and `rr go`, or accept.

- Both halves are on `main` (26 Nov): mission control sends the retry request on that `rr go`, and exploration clears the write-offs. On a robot running code without them, that `rr go` ends short again at once.
- If the robot instead **stopped in the final cell** (state `FINISHING`, lock on) with cells left, the run has ended. `rr go` is refused there, and nothing is retried (owner's decision, 26 Nov).
- **A way blocked by something that has since moved** (a person, a fallen prop) stays blocked in the map for a while. SLAM adds a scan only after 0.1 m or 0.2 rad of motion, and a spot seen as occupied many times needs many new views to clear. In simulation, `rr go` with the robot standing still, or after a 23-degree turn, still ended short. Drive the robot through the cleared spot with the remote (case 3). The cells it passes count, and the map along the way updates. Then `rr go`.

**Before suspecting the map,** check the transform age: `python3 src/mission_nav/tools/tf_age.py --for 10` (terminal 3). An `odom->base_footprint` age of seconds means a slow reader is stalling the stack (run6, run7). Close the dashboard on the laptop, or restart it with `--no-ros`, then `rr go`.

**Tested:** the retry request on `rr go` after an ended-short exploration, and only then (`test_mission_flow_p5.py` test 9). The exploration half: written-off cells become goals again, with two new tries each (`test_explore.py`). Not tested end to end in simulation. A blocked corridor does not give written-off cells (it gives "no safe path", from the map). In arena_a, a run with written-off cells ends in the final cell, not `PAUSED`. See the overnight summary.

---

## 5. Ending the run in the final cell; launch alignment

**After an autonomous arrival (the normal case):** the robot stops in the final cell, turns to face the opening (or skips the turn if the opening is not known) and sets the lock: `rr status` shows `final cell reached: stopped (...)`, state `FINISHING`. It then **waits**: do the setup for the drone, then dashboard LAUNCH ALIGN, or `rr launch-align`. State `LAUNCH_ALIGN`; launch_seq turns the robot (owner, 26 Nov: alignment only on the separate command).

**The robot is in the final cell but has not stopped by itself** (still driving towards its middle, or reached by teleop, or the run ended short there):

1. Robot standing still in the final cell (rule 3: "manually stop the robot in the final cell"; say it to the marshal).
2. `rr finish`. Mission control cancels its goal, drops any detour or line-up, and enters `FINISHING` with the lock set; perception flushes its submissions. Refused during a stairs, terrain or curtain crossing: use STOP or Manual first.
3. **After teleop only:** `rr auto-mode`, and check the App shows auto. In manual mode the robot ignores our output, so launch_seq's turn would not reach it.
4. `rr launch-align`. State `LAUNCH_ALIGN`. Also accepted straight from `MANUAL` or `PAUSED`, so step 2 can be skipped: perception flushes on `LAUNCH_ALIGN` as on `FINISHING`.

**Leaving `LAUNCH_ALIGN`:** `rr stop` (paused) or `rr manual-mode` (teleop). `rr go` is refused there.

**launch_seq's turn:** in `LAUNCH_ALIGN` only, launch_seq's yaw command reaches the robot (at most 0.3 rad/s, turn on the spot). It stops within 0.5 s if launch_seq stops, and at once on `rr stop` or `rr manual-mode`. The remote still overrides everything. Not yet tried on the robot (launch_seq in progress).

**Tested:** `test_state_machine.py` (every allowed and refused case); `test_mission_flow_v63.py` scenarios 1, 6, 7 (FINISHING with the lock after the turn, no LAUNCH_ALIGN until the command; 6: `launch_align` then enters it), 9b (`finish` during a goal: cancelled, no outcome, lock; then `launch_align`) and 9c (`launch_align` from `PAUSED` and `MANUAL`, refused while exploring; `finish` refused on the stairs); `test_run_robot_sh.py` (the two commands); `test_launch_gate.py` (launch_seq's command passes only in `LAUNCH_ALIGN`, yaw only, clamped; stops when launch_seq stops or the state ends; teleop and the lock win). Not on the robot.
