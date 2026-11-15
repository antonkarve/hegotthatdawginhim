# mission_nav handover (2026-11-15)

For continuing mission_nav work on another machine, by Luke or a coding agent. Read with `AGENTS.md` and the latest entries of `HISTORY_MISSION_NAV.md`; this file only says where things are and what to do next. Delete or update it at the next handover.

## Where the work is

All work is pushed to `origin`. Nothing is merged to `main` beyond P0 (`main` = `99b3cb2`).

| Branch | Head | Contains | Status |
|---|---|---|---|
| `mission_nav/p1-slam` | `e64a030` | P1: odometry bridge, height slice, slam_toolbox, bag tests, G3 script | All AUTO gate tests pass on `5e2ff00` (55 tests); G2 passed (Luke); waiting for G3 and G4 on the robot |
| `mission_nav/navsim-research` | `8a8ca0a` | Everything in `p1-slam` plus the navigation simulator (`src/mission_nav/tools/navsim/`), research findings, analysis scripts, results | Research only, no gate; the branch to check out to see everything |
| `mission_nav/p2-locomotion` | `214558c` | P2 plan only (`plans/PLAN_P2_MISSION_NAV.md`), stacked on an older `p1-slam` head | Plan awaiting Luke's approval; rebase onto `main` after P1 merges (it will need a force push of this branch or a new branch name) |

Order for merging (AGENTS.md 8.3, only on Luke's instruction): `p1-slam` first, then rebase `p2-locomotion` and `navsim-research` onto the new `main`. All three branches append to `HISTORY_MISSION_NAV.md`, so expect simple conflicts at its end; keep every entry, in date order.

## What is waiting

Ranked, from the summary doc's outstanding list:

1. **Luke, on the robot:** run G3 on the NUC with `python3 src/mission_nav/tools/g3_compute.py --floor-bag` (about 7 min, procedure in `plans/PLAN_P1_MISSION_NAV.md`), and tape-measure the lidar's height above the floor (expect 0.40-0.45 m).
2. **Luke:** record G4 (odometry choice) from the G3 result, then tell the agent to log the P1 gate and merge.
3. **Luke:** approve the P2 plan.
4. **Luke with Anton:** measure image reading distance and detection rate with the real cameras; agree how rooms count (SPEC 7.3 says "entered and turned"; the course rooms are cells under 1 m); proposed `base_footprint` row for SPEC 6 (text in the history).
5. **On the robot (P2 lifted test):** gait / stair command, App auto/manual takeover, App status topic names; ToF mount height and angle; whether the front RGB camera is rolling shutter.
6. **Agent, after P1 merges:** implement P2 AUTO work; fix the low review findings (hard-coded `IMU_BUFFER_S`/`WARN_THROTTLE_S`, topic remaps in the launch file, stale UNVERIFIED comment on `/imu/data`, `tools/` in spec 3, shared test helpers); add a run-time TF freshness check; write the P3 plan from `research/NAVSIM_FINDINGS.md`.

## Setting up the other machine

```bash
git clone <repo-url> ~/lite3_ws && cd ~/lite3_ws
git config core.hooksPath .githooks
git config lite3.owner mission_nav
git fetch origin
git checkout mission_nav/navsim-research        # or p1-slam for gate work only
```

ROS 2 Humble packages used by mission_nav (install with the owner's approval, `sudo apt install`):

```bash
ros-humble-desktop ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
ros-humble-nav2-msgs ros-humble-navigation2 ros-humble-nav2-bringup \
ros-humble-twist-mux ros-humble-vision-msgs
```

The simulator needs only numpy, scipy, OpenCV, matplotlib and Pillow (all in Ubuntu 22.04's ROS desktop install).

Build and test (launch tests isolated from other ROS traffic):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion lite3_tof
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77
colcon test --packages-select lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common
colcon test-result --verbose
```

### Not in git: copy by hand

| Item | Where on the old machine | Needed for |
|---|---|---|
| Bag `lite3_20261111_113315` (6.1 GB, `lab_walk`) | `~/bags/lite3_20261111_113315.zip` (also on Luke's laptop) | G1 and G9 bag tests, analysis scripts. Unzip to `~/bags/lite3_20261111_113315/` or set `LITE3_LAB_WALK_BAG`. Without it the bag tests skip, and a skip is not a pass |
| Local agent permissions | `.claude/settings.local.json` (gitignored) | Fewer approval prompts; recreate with the content below |

`.claude/settings.local.json` as approved by Luke on 2026-11-15:

```json
{
  "permissions": {
    "allow": [
      "Bash(colcon *)", "Bash(ros2 *)", "Bash(launch_test *)", "Bash(pytest *)",
      "Bash(python3 *)", "Bash(ament_flake8 *)", "Bash(ament_pep257 *)",
      "Bash(source /opt/ros/humble/setup.bash)", "Bash(source install/setup.bash)",
      "Bash(export ROS_*)", "Bash(git status *)", "Bash(git diff *)", "Bash(git log *)",
      "Bash(git add *)", "Bash(git commit *)", "Bash(git fetch *)",
      "Bash(git rebase origin/main)", "Bash(git checkout *)", "Bash(git branch *)",
      "Bash(git push origin mission_nav/*)", "Bash(git push -u origin mission_nav/*)"
    ],
    "deny": [
      "Bash(sudo *)", "Bash(git push --force*)", "Bash(git push -f*)",
      "Bash(git push * --force*)", "Bash(git push * -f*)",
      "Bash(git commit --no-verify*)", "Bash(git commit * --no-verify*)"
    ],
    "ask": ["Bash(git push origin main*)"]
  }
}
```

## Reference material

- Day summary with images, animations and the ranked outstanding list: Luke's Claude doc "mission_nav work summary, 15 Nov 2026" (in his claude.ai artifacts; open it from the other device while signed in).
- Simulation findings: `docs/mission_nav/research/NAVSIM_FINDINGS.md`; result tables in `docs/mission_nav/research/results/` (`grid_rooms`, `small_booths`, `grid_course_sensors`), P1 maps in `results/p1_maps/`.
- Simulator: `src/mission_nav/tools/navsim/README.md`. Reproduce the latest study with `cd src/mission_nav/tools/navsim && python3 run.py --out /tmp/cells --layout cells --seeds 30 --jobs 8` (about 5 min).
- P1 analysis scripts: `src/mission_nav/tools/analysis/README.md`.

## For a coding agent starting here

Follow `AGENTS.md` section 2 as usual, then tell Luke in two or three lines: P1 waits for G3/G4 on the robot; P2 plan waits for approval; research findings are on `navsim-research`. Do not start P2 implementation before the plan is approved, and do not merge without Luke's instruction. Earlier chat context (the reasoning behind decisions) is captured in the history entries of 2026-11-15; if something is unclear, ask Luke rather than guess.
