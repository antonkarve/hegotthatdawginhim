# Proposed changes to docs/SPEC.md from mission\_nav

Nov 12, 2026 · @Luke

## Summary

Mission\_nav proposed nine changes to `docs/SPEC.md`: one message change, four hardware facts, two behaviour rules, one set of confirmations and one new open question. **Anton agreed to all nine items without changes on 14 Nov 2026**, so they can now be applied to the shared files.

Each item below is written to stand on its own. It quotes the current SPEC text, gives the proposed text, explains the reason in plain terms, and says what it means for perception.

| # | Item | SPEC section | Kind | What perception needs to do |
| --- | --- | --- | --- | --- |
| 1 | Add PAUSED and MANUAL to `MissionState` | 7.2 | Contract change | Agree; optionally react to the two new states |
| 2 | Name the lidar model and its field of view | 3 | Hardware fact | Note the lidar's blind zone near the floor |
| 3 | Add the ToF sensor (VL53L7CX via ESP32) | 3 | Hardware fact | Check it does not interfere with the front camera |
| 4 | Record the motion command path and stair gait | 3 | Hardware fact | None; for information |
| 5 | Add a ToF frame to the shared URDF | 6 | Shared file | Agree to the addition |
| 6 | Mission\_nav finds rooms from its own map | 7.3 | Behaviour rule | None; room types stay with perception |
| 7 | Add a rule for stairs hints | 7.3 | Behaviour rule | Agree; expect unusual frames while on stairs |
| 8 | Confirm `AttentionRequest` and the remaining 7.3 rows | 7.2, 7.3 | Confirmation | None; closes two TODOs |
| 9 | Add an open question on finding the Drone Launch Area | 10 | Open question | Help choose an option later |

## Background: how mission\_nav will work

The proposals follow from five mission\_nav design decisions. These decisions are internal to mission\_nav and are not up for agreement here. They are summarised so each proposal makes sense without reading the mission\_nav spec.

1. **A 2D map, not a 3D or 2.5D map.** The lidar's 3D points are cut to a horizontal slice between two configurable heights, measured from the robot's starting position, and turned into a 2D map for SLAM and Nav2. The arena is a grid of rooms with walls about 0.5 m tall, so a 2D map describes it well. A 2D map also costs far less CPU and memory than a 3D one, which matters on the 6 GB robot computer we share.
2. **One velocity switch in front of the robot.** Nav2, the scripted behaviours (stairs, curtains) and manual teleoperation each publish velocity commands on their own topic. A standard ROS package, `twist_mux`, passes through exactly one of them by priority, and a pause signal can block all of them. A locomotion manager then applies speed limits and a watchdog and is the only node that sends commands to the Lite 3.
3. **Stairs are crossed by a scripted behaviour, not by Nav2.** The stair obstacle is three steps up, a narrow platform, and three steps down. Once mission\_nav has confirmed the stairs, it marks them as a no-go zone so Nav2 never plans across them. To cross, Nav2 drives to a line-up point, then a stairs behaviour squares up using the ToF sensor, switches to the Lite 3's built-in stair gait from a stop, walks across, and hands back to Nav2 on level floor. SLAM mapping is paused during the crossing, because a tilting lidar would distort a 2D map.
4. **Rooms are found from the map.** Mission\_nav splits its own map into rooms using the grid layout, enters each room and turns on the spot so the cameras can cover it. Perception still decides what type each room is.
5. **Sensors used by mission\_nav near the floor.** The lidar sees only 7 degrees below horizontal, so low things close to the robot (step edges, low obstacles) are often invisible to it. A downward-angled ToF sensor on the front of the robot, plus the front depth camera, covers that gap.

&#91;embedded content: velocity command path · 3 sources, 1 switch\]

The velocity switch passes one source at a time, and the locomotion manager is the only node that commands the Lite 3.

## Proposals

### 1. Add PAUSED and MANUAL states to `MissionState`

**Current text** (SPEC 7.2, `MissionState.msg`): the last state is `uint8 STATE_FINISHING=6`.

**Proposed change** (append two values; existing numbers stay the same):

```diff
 uint8 STATE_FINISHING=6
+uint8 STATE_PAUSED=7       # stopped: waiting to start, marshal stop (rule 12), or safety stop
+uint8 STATE_MANUAL=8       # under manual teleoperation (rule 3)
 uint8 state
```

**Why.** The competition rules create two situations that the current states cannot describe. Rule 3 allows a team to teleoperate the robot past an obstacle, and rules 11 and 12 require the robot to stop immediately when the marshal says so. The robot also sits still before the start signal. Today mission\_nav would have to report these as UNKNOWN or as a wrong state.

Only two states are added because the message exists so perception can adapt, and perception only behaves differently in these two cases. Other internal steps, such as backing off after a failed move, are reported as the state the robot was already in. Appending the values keeps any code that already uses 0 to 6 working.

**What it means for perception.** No change is required. Two optional uses: while PAUSED the robot is still, so frames are sharp and a good moment for a VLM query; while MANUAL, perception may want to tag or hold back reports, since findings made while a person drives may be questioned under rule 13. The change also edits `src/lite3_interfaces/msg/MissionState.msg`, so both sections rebuild after it merges.

### 2. Name the lidar model and its field of view

**Current text** (SPEC 3, Lidar row): "Livox, via `livox_ros_driver2`: `/livox/lidar`, `/livox/points`, `/livox/imu` | Model and field of view UNVERIFIED".

**Proposed change** (Notes column): "Livox Mid-360, per the team architecture deck; confirm on the robot (UNVERIFIED). Published field of view: 360 degrees horizontal, -7 to +52 degrees vertical ([Livox spec](https://www.livoxtech.com/mid-360s/specs))."

**Why.** The architecture deck already names the Mid-360, and its field of view affects both sections. The sensor sees only 7 degrees below horizontal, so most of its points go sideways and upward. Near the robot, the floor and anything low on it get few or no lidar points.

**What it means for perception.** When perception places a detection on the map using lidar depth, a small object on the floor close to the robot (for example a toy survivor) may have no lidar points behind it. Perception may need a fallback, such as the front camera's depth image, for close, low objects.

### 3. Add the ToF sensor to the hardware list

**Current text** (SPEC 3, Robot and compute): no ToF row. The robot topics list ends with an ultrasound sensor, `/us_publisher/ultrasound_distance`.

**Proposed change** (new row):

| Item | Detail | Notes |
| --- | --- | --- |
| ToF sensor | ST VL53L7CX: 8 x 8 distance zones, 60 x 60 degree field of view, range up to 3.5 m. Mounted on the front of the robot, angled downward. Read by an ESP32 dev kit over I2C; the ESP32 connects to the onboard computer by USB | Planned. Owner: mission\_nav. Driver node, topic name and exact mount TODO(mission\_nav) |

**Why.** SPEC 3 is the team's single list of sensors, and this sensor is missing. Mission\_nav uses it to line up with and confirm the stairs, to detect the end of the stairs, and to spot drop-offs and low obstacles the lidar cannot see. It reads 64 distances per frame, so it costs almost nothing in processing. The ESP32 is needed because the onboard computer has no exposed I2C bus (UNVERIFIED). Figures are from [ST's product page](https://www.st.com/en/product/vl53l7cx.html) and the [Pololu carrier page](https://www.pololu.com/product/3418).

**What it means for perception.** Two checks, both on hardware: the sensor and its bracket must not block the front camera's view, and the sensor emits infrared light that could in principle disturb the Orbbec camera's depth image (UNVERIFIED). A simple test is to compare the depth image with the ToF on and off. The ESP32 also takes one USB port on the onboard computer.

### 4. Record the motion command path and the stair gait assumption

**Current text** (SPEC 3): "Motion command interface | TODO(mission\_nav)".

**Proposed change**: "DEEP Robotics Lite 3 ROS bridge over UDP, per the team architecture deck. Assumed to provide a built-in stair-climbing gait that can be selected by command. Both UNVERIFIED; mission\_nav checks them on the robot."

**Why.** Crossing the stairs autonomously is worth 20 points, the largest single mission\_nav score. The stairs plan in the background section relies on the robot having its own stair gait. If that turns out to be false, the stairs plan changes substantially, so the assumption is recorded where both owners can see it.

**What it means for perception.** Nothing; for information.

### 5. Add a ToF frame to the shared robot description

**Current text** (SPEC 6): "One source of static TF: a single URDF/xacro in `lite3_bringup`. Perception supplies the camera mounts (from CAD, refined by calibration); mission\_nav supplies the rest."

**Proposed change** (new row in the frames table):

| Frame | Meaning | Published by |
| --- | --- | --- |
| `tof_link` (name to be confirmed) | ToF sensor, front of the robot, angled down | URDF in `lite3_bringup`; mount supplied by mission\_nav |

**Why.** The rule already says mission\_nav supplies the non-camera mounts. Listing the frame makes the plan visible. Because `lite3_bringup` is a shared path, adding the frame is a shared-file change, so it is raised here rather than done quietly.

**What it means for perception.** Agree to the addition. The URDF commit will need the shared-path override (`ALLOW_SHARED=1`), set by a person, as `AGENTS.md` section 3 describes.

### 6. Mission\_nav finds rooms from its own map

**Current text** (SPEC 7.3, Room coverage): "A room counts as explored only once the robot has entered it and the cameras have covered it (e.g. a turn on the spot inside)".

**Proposed change** (append): "Mission\_nav finds rooms itself by splitting its 2D map along the grid of walls. Perception does not need to send room boundaries for this."

**Why.** This rule makes mission\_nav responsible for entering and covering each room, but exploration on its own only knows explored and unexplored space, not where one room ends. Two ways were considered: mission\_nav splits the map into rooms itself, or perception tells mission\_nav when the robot enters a new room. The first was chosen because the grid layout with walls about 0.5 m tall makes splitting practical, and it needs no new message between the sections.

**What it means for perception.** Nothing. Room-type reports stay entirely with perception.

### 7. Add a rule for stairs hints

**Current text** (SPEC 7.3): only curtains have a rule: "Mission\_nav acts only on a hint under about 1 s old and only after its own geometric check".

**Proposed change** (new row):

| Item | Agreement |
| --- | --- |
| Stairs hints | Mission\_nav stores each stairs hint as a candidate location, whatever its age, since stairs do not move. It approaches the candidate and starts crossing only after its own check with the ToF sensor and depth camera. While crossing, the mission state is ON\_STAIRS: the robot tilts and shakes and SLAM mapping is paused, so camera frames and map positions are less reliable |

**Why.** Stairs hints are handled like curtain hints: they trigger action, but mission\_nav confirms before committing the robot. A false climb attempt wastes time and risks a fall. The age limit differs from curtains because stairs stay in one place, so an old hint is still a good place to look. The last sentence tells perception what to expect during the crossing.

**What it means for perception.** Keep publishing `KIND_STAIRS` hints, with the position near the bottom step if possible. Consider pausing detection and VLM queries while the state is ON\_STAIRS. The existing rule of no detours on stairs or terrain still applies.

### 8. Confirm `AttentionRequest` and the remaining 7.3 rows

**Current text**: "TODO(mission\_nav): confirm `AttentionRequest` and `MissionState`, which encode mission\_nav behaviour, and add any states or fields needed" (7.2) and "TODO(mission\_nav): confirm or amend each row" (7.3).

**Proposed change**: confirm the items below and delete both TODO lines.

| Item | Mission\_nav position |
| --- | --- |
| `AttentionRequest` message | Confirmed as written. The fields cover what mission\_nav needs to accept, decline or schedule a request |
| `MissionState` message | Confirmed, with the two states from proposal 1 |
| Request priority | Confirmed: APPROACH above SECOND\_VIEW, either may be declined |
| Request lifetime | Confirmed: 30 to 60 s; perception cancels requests it no longer needs |
| Detour budget | Confirmed as a starting value: about 20 s per detour, about a quarter of the run in total, none on stairs or terrain |
| Room coverage | Confirmed, with the addition in proposal 6 |
| Curtain hints | Confirmed: mission\_nav checks the curtain itself with lidar and the ToF sensor before pushing through |
| Mission state | Confirmed: published on every state change |
| Stairs hints | New row from proposal 7 |

**Why.** These were left for mission\_nav to confirm. The values are starting points to tune in the practice arena (23 to 26 Nov), as SPEC 7.3 already says.

**What it means for perception.** Nothing new.

### 9. Add an open question on finding the Drone Launch Area

**Current text** (SPEC 10): no row on how mission\_nav finds the finish.

**Proposed change** (new row): "How does mission\_nav learn where the Drone Launch Area is? Options: (a) perception recognises it and sends a new hint kind; (b) the organisers give its location and it goes in `mission.yaml`; (c) mission\_nav detects it itself. | TODO(both)"

**Why.** A run is complete only when the robot reaches the Drone Launch Area and launches the drone (SPEC 1). Nothing in the contract tells mission\_nav where that area is, so exploration has no defined end. The completion bonus (up to +20) and the drone points (20, TBC) depend on it. No option is chosen yet because the organisers have not released enough detail.

**What it means for perception.** Nothing yet. Option (a) would need a new `Hint` kind later, so it would come back as a contract change.

## Deliberately left open

Two items stay as `TODO(both)` because the details are not yet known. Neither blocks the proposals above.

- **How the Drone Launch Area is found.** Recorded as an open question by proposal 9; the choice waits for more detail from the organisers.
- **Who handles the drone launch, and how it is triggered.** Already listed in SPEC 5 and SPEC 10. It decides what mission\_nav's FINISHING state does, so it should be settled before first integration on 21 Nov.

## How to apply once agreed

1. Anton replies agree, change or reject for each item; changed items are rewritten until both owners agree.
2. One owner makes the agreed edits to `docs/SPEC.md` (and `MissionState.msg` and the URDF for items 1 and 5) in a commit that touches only shared files. A person sets `ALLOW_SHARED=1` for that commit, as `AGENTS.md` section 3 requires.
3. Add one line per contract change to SPEC 11 (Contract changelog): date, change, agreed by. Items 1, 6, 7 and 8 change section 7.
4. After the merge, both sections do a clean build (remove `build/`, `install/` and `log/`), because `lite3_interfaces` changed (`AGENTS.md` section 8.2).
