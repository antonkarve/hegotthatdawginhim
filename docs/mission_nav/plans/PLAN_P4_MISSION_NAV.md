# Plan P4: ToF sensor and stairs crossing

Branch: `mission_nav/p4-tof-stairs`, from `mission_nav/p3-exploration` (P3 is not merged yet; the branch is rebased onto `main` once P3 is merged).

Status: **started without plan approval** under Luke's overnight instruction of 2026-11-22 ("You may proceed with the base plan without my approval for now ... laying framework for future gates like P4 onwards"). Logged as an owner override (AGENTS.md 4.3.5). Every decision below is the agent's default, applied so the work can proceed, and is open to change at Luke's review. No hardware is available tonight, so only AUTO tasks are done; HUMAN tests are written as procedures.

**Approved by Luke, 2026-11-23** ("C1 and C2: Proceed but mark that further testing with actual ToF sensor is required"): decisions P4-D1 to P4-D9 stand. **Further testing with the real ToF sensor is required** before any of the ToF-dependent parts count as proven: the frame format and status codes on the real ESP32 and VL53L7CX (D2, D3), the zone order and mount (D4), the rise, line-up and exit thresholds, and the lidar step-or-wall check on the real stairs (D9). Everything so far is tested against stand-ins and the simulated geometry only. These are covered by HUMAN gates G3, G4, G6 and G7.

**No ToF sensor, 2026-11-25 (Luke):** the breakout is faulty and will not be replaced; "the ToF sensor will no longer be a part of the project"; "Remove the ToF related parts from the tests and requirements." Decisions P4-D1 to D4 and D9, D10, D12 concern a sensor that is not there; P4-D14 is the crossing in use. Gates G2, G3 and G4 and the ToF parts of the others are dropped (spec 2.13 and section 7).

## Goal and scope

From `SPEC_MISSION_NAV.md` section 7, P4 ("ToF and stairs"), with sections 2.7 (stairs), 5.9 (stairs_behaviour) and 5.11 (tof_node).

In scope tonight (software, AUTO):
- the ESP32 serial frame format, its parser, and `tof_node` reading it, with a fake serial port test;
- ToF geometry: zone directions, a floor-height profile from the 8 x 8 distances and the mount;
- the stairs checks in `core/`: line-up (left versus right columns), stepped-profile confirmation, exit (level floor and pitch), abort (heading, pitch, timeout);
- `GAIT_STAIRS` in the locomotion manager: AI enter and basic gait under the cell rule; `GAIT_NORMAL` from the AI state sends exit AI first;
- the firmware sketch for the ESP32 (not compiled or flashed tonight unless a toolchain is available);
- `stairs_behaviour` as an action server built on the checks (motion only in simulation).

Out of scope: anything on the robot; the URDF `tof_link` (shared file, proposal only); P5.

## Decisions (approved 2026-11-23; real-ToF testing still required)

| # | Decision | Reason | Alternative |
|---|---|---|---|
| P4-D1 | **Custom `tof_node`**, not `tof_imager_ros` | `tof_imager_ros` drives the sensor over I2C from the host; our sensor sits behind an ESP32 on USB serial (D4) | Port `tof_imager_ros` to serial |
| P4-D2 | **Binary frame**, little-endian: magic `0x54 0x46` ("TF"), version `1`, sequence `uint16`, zone count `uint8` (16 or 64), then `n` distances `uint16` in mm (0 = no target), then `n` target-status bytes, then CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over everything after the magic. 115200 baud | Resynchronises on the magic after any loss; the CRC drops corrupt frames; 64 zones is 203 bytes, about 3 kB/s at 15 Hz, well inside 115200 | ASCII lines (larger, slower to parse) |
| P4-D3 | **Valid zone**: target status 5 or 9 (ST's "range valid" codes for the VL53L7CX ULD driver) and distance in `[min_range_m, max_range_m]`; otherwise NaN in the published image | Spec 5.11 (invalid zones as NaN); status codes UNVERIFIED until the sensor is read | Publish all |
| P4-D4 | **Zone geometry**: 8 x 8 zones evenly spaced over the 60 x 60 degree field of view (7.5 degrees per zone), row 0 the top of the field; mount as parameters (`mount_xyz_m`, `mount_pitch_rad`) | Simple, tunable; the true zone map and orientation are checked in the HUMAN distance test | Per-zone calibration table |
| P4-D5 | **Abort on the stairs**: stop, stay in the AI state, report PAUSED; no gait change on the steps | Changing gait while standing on a step is the riskier action; the rule allows AI anywhere from the cell before to the cell after | Exit AI first |
| P4-D6 | **The cell rule**: `GAIT_STAIRS` is allowed only when the robot's cell (arena frame) is the stairs cell or one of its 4-neighbours; `GAIT_NORMAL` from AI is always allowed (it is the way out) | Matches "earliest in the cell before, back by the cell after" without knowing the crossing direction in the gait code | Pass the crossing direction to the gait code |
| P4-D7 | **Crossing speed** 0.1 m/s (`climb_speed_mps`), heading held from the IMU yaw | Spec 5.9 default | |
| P4-D8 | **Odometry on the stairs**: the AI gait's leg odometry reports false translation in turns (history 2026-11-22); the crossing walks straight and holds heading from the IMU, so only forward distance from leg odometry is used, and only as a timeout aid | Turns are where the AI odometry fails; the exit decision uses the ToF and pitch, not distance | Use leg-odometry distance for the exit |
| P4-D9 | **Step or wall, by the lidar slice** (added 2026-11-23): after the ToF sees a rise, the crossing reads the height slice straight ahead (`/mission_nav/scan`, corridor 0.15 m either side). Returns nearer than the rise plus `min_tread_m` (0.12 m) mean a wall: abort before any gait request. No returns there mean a step (the slice, 0.20-0.40 m, passes over a first step of 0.15 m and shows the next riser a tread farther on). Three consecutive "step" verdicts are needed; no scan, or a rise nearer than the slice's `range_min` (0.45 m) plus 0.05 m, does not confirm and ends in an abort after `confirm_timeout_s` | The ToF alone cannot tell a step from a wall (spec 5.9); a wall taken for stairs would be walked into in the AI gait. Checked on the lab world geometry at 0.55-0.90 m | Front depth camera (heavier; perception owns the camera pipeline) |
| P4-D10 | **Step or wall when the rise is near** (2026-11-23): a rise under 0.50 m, where the slice cannot show a wall, is judged by the ToF alone: its face seen higher than `step_max_height_m` (0.19 m) by two zones is a wall. If the rise is under `min_confirm_m` (0.45 m) the robot first backs off at 0.05 m/s for at most 4 s | A 1.02 m cell leaves the robot about 0.5 m from the first riser, so P4-D9 alone refused every crossing in simulation. Checked on the lab world geometry from 0.42 m | Lower the slice's minimum range (hides the robot's own legs) |
| P4-D11 | **The behaviour does the turning and centring** (2026-11-23): given the crossing direction and line-up point with the goal, it turns to the direction, sidesteps onto the line through the point (to 0.03 m), then squares up on the ToF (to 0.01 m between the column pairs, about 1.7 deg) | Nav2 arrives with up to 0.15 m of sideways error and its Spin failed near the cell's back wall; 5 deg of heading error is 0.2 m over the crossing, and the cell after the stairs leaves about 0.16 m of room to turn | Nav2 Spin before the crossing (tried: fails near walls) |
| P4-D12 | **The end of the stairs** (2026-11-23): level floor in the ToF zones within `exit_near_m` (0.65 m), level body, five frames, and only after the body has tilted by `climb_min_pitch_rad` (0.15). Then the robot walks on `exit_clear_m` (0.20 m), unless something rises within 0.42 m ahead, and stops | With every zone judged, the far wall of the 1 m cell after the stairs kept the exit from ever being seen (the simulated robot walked into that wall); stopping at the last step leaves the rear inside Nav2's keepout | Use leg-odometry distance (unreliable in the AI gait, P4-D8) |
| P4-D13 | **Gait requests from a standstill, and time for the sequence** (2026-11-23): the behaviour stands still `stop_hold_s` (1.5 s) before each gait request and waits `gait_settle_s` (2.5 s) after the reply before moving. `abort_max_pitch_rad` is 0.8 (was 0.6) | The manager refuses a gait change unless stopped for 0.5 s (C4), and sends the second code of a sequence 1 s after the first, dropping it if the robot is already commanded to move: in simulation the AI basic gait code was never sent and the normal gait was refused. The robot pitched 33-38 deg on these stairs (part B), over the old 34 deg limit | |
| P4-D14 | **Crossing without the ToF** (2026-11-25, Luke: "Cross the stairs using only the lidar and the tilt sensor. The AI gait is very reliable"): `tof_enabled: false`. TURN also moves along the line onto the line-up point; LINEUP squares up on the map heading to 0.03 rad; CONFIRM needs three ticks with no lidar-slice wall nearer than `notof_wall_max_m` (0.63 m = line-up distance 0.51 + tread 0.12); CLIMB ends on pitch relative to the climb start: tilt one way (up), then the other (down), then level for five ticks; CLEAR walks 0.20 m with no front check. The ToF path is kept behind the switch | The only ToF breakout is faulty and no replacement can be had before 27 Nov (history 2026-11-25); the platform between the flights is level, so level pitch alone would end the crossing on the platform | Skip the stairs cells (owner chose to cross) |
| P4-D15 | **Three safeguards for the ToF-free crossing** (2026-11-25, Luke: "fix the three issues you found, with tests"): (1) exploration never offers a stairs side with a wall in the map on the cell's near or far side (`stairs_walled_sides: false`) and gives up at once a side where the crossing was refused at the line-up point (`stairs_refused_within_m` 0.25); (2) CLIMB aborts with "no level floor after the descent" when `notof_descent_max_m` (1.2 m commanded) has passed since the body first tilted down; (3) `locomotion_manager` keeps the AI state as last commanded in `ai_state_file` (set by `run_robot.sh`), so a restart after an abort still sends exit AI before the normal gait | The wall check cannot see a wall nearer than 0.45 m and a refusal sent the robot on to other sides; nothing looks ahead after the descent; a restarted manager forgot the AI state | Pause on every refusal (gate test `test_mission_flow_v63` scenario 4 expects exploring on); a new outcome value in `NextGoal.srv`; lowering `crossing_timeout_s` (would also cut a slow climb short); exit AI at shutdown (on the steps) |
| P4-D16 | **Pause on any refusal; stand 0.05 m back for the wall check** (2026-11-25, Luke, both chosen from two options each): (1) a stairs crossing refused before the gait switch ends PAUSED like an abort on the steps; the refusal is reported to exploration when the run is started again, which then gives that side up; (2) without the ToF the robot stands `notof_lineup_back_m` (0.05) behind the line-up point for the check and the climb, and `notof_wall_max_m` is 0.68 (0.51 + 0.05 + 0.12) | A wall on the cell side read 0.46-0.48 m from the line-up point, 1 to 3 cm from the scan's 0.45 m minimum and inside the 3 cm line-up tolerance; after a refusal the robot went on by itself | Exploring on after a refusal (P4-D15 alone); moving the Nav2 line-up goal back (the cell centre is the one place with room to turn); more than 0.05 m (the rear legs reach 0.435 m of the 0.51 m behind the centre) |

## Tasks

1. `lite3_tof/core/serial_protocol.py`: frame encoder (for tests and the fake port), CRC, streaming parser (resync, CRC check, length check). pytest.
2. `lite3_tof/nodes/tof_node.py`: open the port (pyserial), read and parse in a timer without blocking the executor, publish `32FC1` 8 x 8 in metres with NaN for invalid zones, reconnect every `reconnect_period_s`. Launch test with a pty fake port: frames at the configured rate published; port closed and reopened, publishing resumes.
3. `firmware/esp32_tof/esp32_tof.ino`: VL53L7CX via the SparkFun or stm32duino library, 8 x 8 at 15 Hz, frames per P4-D2. README with wiring and build steps.
4. `lite3_locomotion/core/tof_geometry.py`: zone directions; points in `base_link` from distances and the mount; floor height per zone. pytest with synthetic floors, a step and a wall.
5. `lite3_locomotion/core/stairs.py`: `lineup_error` (left versus right column mean), `stepped_profile` (rise ahead within a band), `level_floor` (exit), `abort_reason` (heading, pitch, timeout). pytest.
6. `lite3_locomotion/core/gait.py`: `GAIT_STAIRS` codes and the cell rule (P4-D6); `GAIT_NORMAL` from AI sends exit AI first. Extends P2's `test_gait.py` with the AUTO test added to P4 on 2026-11-17.
7. `stairs_behaviour_node.py`: the action per spec 2.7 steps 2-6 on top of tasks 4-6 (line-up, gait, SLAM pause by parameter read and toggle, walk, exit or abort). Launch test with stand-ins for the ToF, IMU, `set_gait` and slam_toolbox's pause service.
8. Spec and history.

## Gate tests

From the spec (P4), plus additions.

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | pytest: serial frame parsing, line-up, exit and abort checks | All pass |
| G2 | AUTO | tof_node against a fake serial port (pty) | Publishes 8 x 8 `32FC1` at the configured rate; recovers after disconnect |
| G3 | HUMAN | ToF on the robot, objects at known distances | Distance error < 5 cm at 0.2-1.5 m (target); mount angle recorded for the URDF |
| G4 | HUMAN | ToF versus Orbbec depth, on and off | No visible depth degradation, or recorded |
| G5 | AUTO | pytest for the AI-state codes and the cell rule | As in the spec |
| G6 | HUMAN | Stair gait selection, robot lifted then on a single step | As in the spec |
| G7 | HUMAN | Full stairs crossing, at least three attempts, spotter present | As in the spec |
| G8 | AUTO (added) | `stairs_behaviour` launch test with stand-ins | Line-up, gait request, SLAM pause and resume, exit on level floor; abort on pitch stops, stays in AI and reports failure |

HUMAN procedures are written once the AUTO part is done and the hardware (ToF, ESP32) is mounted.

## Facts to verify

- VL53L7CX target-status codes 5 and 9 as "valid" (ST ULD driver documentation): UNVERIFIED.
- Zone order and orientation in the 8 x 8 output (row 0 top or bottom, column 0 left or right as seen by the sensor): UNVERIFIED; set in G3.
- ESP32 USB serial device name on the NUC (`/dev/ttyUSB0` or `/dev/ttyACM0`): UNVERIFIED.
- Whether `/cmd_vel` is obeyed in the AI state with the robot in auto mode: UNVERIFIED (auto mode never engaged, 2026-11-21).

## Risks

- The auto-mode problem (history 2026-11-21) blocks every motion test of the crossing.
- AI-gait leg odometry is unreliable in turns (P4-D8).
- The step heights (15 cm bottom, 12 cm others) are near the AI gait's demonstrated range; the RUG high-step gait rolled the robot over on a descent (2026-11-20).
