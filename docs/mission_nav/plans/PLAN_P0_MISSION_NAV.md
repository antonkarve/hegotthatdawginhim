# Plan P0: Mission_nav skeleton

Branch: `mission_nav/p0-skeleton`, from `origin/main` at `560550b`.

Status: approved as written by Luke on 2026-11-15, including decisions P0-D1 to P0-D8. The owner approves by mobile while away from the dev machine, so this plan settles every design choice up front. An agent can implement and gate P0 without further input; the only stop points are listed in "Execution notes".

## Goal and scope

From `SPEC_MISSION_NAV.md` section 7, P0:

> All four packages build; stub mission control publishes `/mission/state` and subscribes to hints and attention requests; launch files and config files exist.

From `docs/SPEC.md` section 9 (Skeleton milestone): "each section has a stub node exchanging the section 7 topics".

In scope: the four packages from spec section 3 (plus one helper package, decision P0-D1), every node from spec section 5 as a stub with its topics, actions and services, node config files, launch files, tests.

Out of scope: any SLAM, navigation, exploration, behaviour, ToF or robot-interface logic (P1-P7); third-party configs (`slice.yaml`, `slam.yaml`, `nav2.yaml`, `twist_mux.yaml`, decision P0-D3); anything that commands the robot.

## Decisions for approval

| # | Decision | Reason | Alternative |
|---|---|---|---|
| P0-D1 | Add a fifth package, `lite3_mission_nav_common` (ament_python): `contract_qos.py` (SPEC 7.1 profiles), `ros_params.py` (typed parameter declaration), `spin.py` (common `main`). The other three Python packages depend on it | Three packages need the same contract QoS and helpers; one copy avoids drift. Not a contract type, so no shared-path change | Copy the helpers into each package |
| P0-D2 | Parameters are declared typed with no default in code (same as perception), so every value must come from `config/`; a missing value fails at start-up | `AGENTS.md` 9 and `docs/SPEC.md` 8: no magic numbers in node code | Defaults in code, overridden by YAML |
| P0-D3 | P0 creates the node config files only (`mission_nav.yaml`, `locomotion.yaml`, `tof.yaml`). `slice.yaml`, `slam.yaml` (P1), `twist_mux.yaml` (P2) and `nav2.yaml` (P3) are created in the phase that first runs those packages | Those packages are not installed on the dev machine; a config that nothing loads cannot be tested | Empty placeholder files now |
| P0-D4 | No Nav2 types in P0: the `NavigateToPose` client (mission control) is added in P3, the `CostmapFilterInfo` publisher (stairs registry) in P4. `nav2_msgs` is not installed on the dev machine and installing it needs `sudo` (owner) | Lets P0 build and gate without owner action | Install `ros-humble-nav2-msgs` first |
| P0-D5 | The P0 interface test checks the draft fields in spec section 4 as written. When a later phase finalises a type, the spec, the type and the test change in one commit, logged in history | Spec section 4 says the drafts are finalised later; the P0 gate says "fields match section 4". This reads both consistently | Skip the field test in P0 |
| P0-D6 | Stubs never publish velocity: the `/cmd_vel/behaviour` publisher exists but sends nothing; the locomotion manager has no robot output in P0. Added AUTO test G7 checks this | Safety (`AGENTS.md` 5); robot interface is UNVERIFIED (spec 5.8) | none |
| P0-D7 | Mission control starts PAUSED: publishes `STATE_PAUSED` once at start-up (contract QoS, so late subscribers get it) and publishes `true` on `/mission_nav/pause` at `pause_publish_rate_hz` (1 Hz) | Spec 2.5 (start PAUSED, lock set); periodic publishing suits a `twist_mux` lock timeout (behaviour UNVERIFIED, checked in P2) | Publish the lock once |
| P0-D8 | The firmware folder `src/mission_nav/firmware/` gets a `COLCON_IGNORE` file and a README stub in P0, so colcon never scans it once the sketch is added | Spec section 3 | Create it in P4 |

## Tasks

Run the AUTO tests named in each task before committing it. Commit after each task (`mission_nav: <summary>`).

1. **`lite3_mission_nav_interfaces`** (ament_cmake): `action/CrossStairs.action`, `action/PushCurtain.action`, `srv/SetGait.srv`, copied from spec section 4. Depends on `geometry_msgs`. Lint: `ament_cmake_lint_cmake`, `ament_cmake_xmllint`. Check: `ros2 interface show` on all three.
2. **`lite3_mission_nav_common`** (ament_python): `contract_qos.py` with `MISSION_STATE`, `HINTS`, `ATTENTION`, `REPORTS` per SPEC 7.1; `ros_params.py` with `declare_typed(node, specs) -> dict`; `spin.py` with `run(node_factory, args)` (spin, clean shutdown on Ctrl-C). Tests: flake8, pep257, `test_contract_qos.py` (each profile's reliability, durability, history and depth equal the SPEC 7.1 row).
3. **`lite3_mission` scaffold**: `package.xml`, `setup.py`, `setup.cfg`, `resource/`, `lite3_mission/{__init__,nodes/__init__,core/__init__}.py`, flake8 and pep257 tests. `core/states.py`: `ContractState` `IntEnum` with the nine SPEC 7.2 values (no ROS imports). Test `test_states.py`: every `ContractState` value equals the matching `lite3_interfaces/MissionState` constant, and the sets are the same size.
4. **`lite3_mission` stub nodes** (spec 5.1-5.3):
   - `mission_control_node.py` (node name `mission_control`). Publishes `/mission/state` (contract QoS) once at start-up with `STATE_PAUSED` and `header.stamp` = now; publishes `std_msgs/Bool(true)` on `/mission_nav/pause` at `pause_publish_rate_hz`. Subscribes `/perception/hints` (contract QoS), `/perception/attention` (contract QoS), `/reports` (contract QoS), `/map` (`nav_msgs/OccupancyGrid`, reliable, transient local, depth 1); callbacks log at DEBUG only. Clients: action `/mission_nav/cross_stairs`, action `/mission_nav/push_curtain`, service `/mission_nav/set_gait`; never called in P0.
   - `exploration_node.py` (`exploration`). Subscribes `/map`. No outputs (interface to mission control is O4).
   - `stairs_registry_node.py` (`stairs_registry`). Publishes `/mission_nav/stairs/markers` (`visualization_msgs/MarkerArray`, empty, once) and `/mission_nav/keepout_mask` (`nav_msgs/OccupancyGrid`, reliable, transient local, depth 1; nothing published in P0).
   - All topic, action and service names are parameters in `config/mission_nav.yaml`, together with the spec 5.1-5.3 parameters with their spec values (`expected_run_s` placeholder 600, marked TODO).
5. **`lite3_locomotion`** (spec 5.8-5.10): scaffold as task 3, plus stubs:
   - `locomotion_manager_node.py` (`locomotion_manager`). Subscribes `/cmd_vel/mux` (`geometry_msgs/Twist`), `/mission_nav/tof` (`sensor_msgs/Image`, sensor-data QoS), `/imu/data` (`sensor_msgs/Imu`, sensor-data QoS; type UNVERIFIED), `/mission/state` (contract QoS). Serves `/mission_nav/set_gait`, always answering `success=false`, `error="not_implemented"`. No robot output.
   - `stairs_behaviour_node.py` (`stairs_behaviour`). Action server `/mission_nav/cross_stairs`: accepts goals and aborts them with `success=false`, `error="not_implemented"`. Creates the `/cmd_vel/behaviour` publisher, never publishes.
   - `curtain_behaviour_node.py` (`curtain_behaviour`). Same pattern for `/mission_nav/push_curtain`.
   - `config/locomotion.yaml`: topic names and the spec 5.8-5.10 parameters with their spec values; values the spec leaves blank (`max_linear_mps`, `max_angular_rps`, `terrain_max_speed_mps`, `tof_stop_distance_m`, heading and pitch limits) get conservative placeholders, each commented `TODO(mission_nav): tune in P2/P4`.
6. **`lite3_tof`** (spec 5.11): scaffold, `tof_node.py` (`tof_node`) creating the `/mission_nav/tof` publisher (sensor-data QoS); does not open the serial port in P0. `config/tof.yaml`: `port` (`/dev/ttyUSB0`, UNVERIFIED), `baud` (115200, placeholder), `frame_id` (`tof_link`), `reconnect_period_s` (1.0). Plus `src/mission_nav/firmware/COLCON_IGNORE` and `firmware/README.md` (P0-D8).
7. **Launch files** in `lite3_mission/launch/`:
   - `mission_nav.launch.py`: all seven nodes, each loading its package's config; argument `use_sim_time` (default `false`) passed to every node.
   - `mission_nav_bag.launch.py`: includes the above with `use_sim_time:=true`.
   - `lite3_mission` gets `exec_depend` on `lite3_locomotion` and `lite3_tof`.
8. **Launch and contract tests** in `lite3_mission/test/`:
   - `test_interfaces.py` (G4): field names, order and types of the three internal types match spec section 4.
   - `test_launch.py` (G3): seven processes running and seven nodes in the graph after 10 s; clean exit codes after shutdown.
   - `test_contract_topics.py` (G5, G6, G7), `launch_testing` with a probe node:
     - `/mission/state`: exactly one publisher, node `mission_control`, reliable and transient local; a subscriber created after 5 s receives `STATE_PAUSED` (proves transient local).
     - `/perception/hints`: subscriber `mission_control`, reliable, volatile. `/perception/attention`: subscriber `mission_control`, reliable, transient local.
     - Endpoint queries show reliability and durability; depth is not visible through discovery, so depth is covered by `test_contract_qos.py` (task 2).
     - G7: no message on `/cmd_vel/behaviour`, `/cmd_vel/nav`, `/cmd_vel/mux` during 10 s.
9. **Gate run and report** (section "Gate procedure").

## Files

- `src/mission_nav/lite3_mission_nav_interfaces/{CMakeLists.txt,package.xml,action/CrossStairs.action,action/PushCurtain.action,srv/SetGait.srv}`
- `src/mission_nav/lite3_mission_nav_common/{package.xml,setup.py,setup.cfg,resource/,lite3_mission_nav_common/{__init__,contract_qos,ros_params,spin}.py,test/}`
- `src/mission_nav/lite3_mission/{package.xml,setup.py,setup.cfg,resource/,lite3_mission/{nodes,core}/,config/mission_nav.yaml,launch/,test/}`
- `src/mission_nav/lite3_locomotion/{...,config/locomotion.yaml,test/}`
- `src/mission_nav/lite3_tof/{...,config/tof.yaml,test/}`
- `src/mission_nav/firmware/{COLCON_IGNORE,README.md}`
- `docs/mission_nav/SPEC_MISSION_NAV.md`: section 3 tree gains `lite3_mission_nav_common` (if P0-D1 approved); P0 gate list gains G6, G7 and the common package
- `docs/mission_nav/HISTORY_MISSION_NAV.md`

## Gate tests

Spec P0 tests (G1-G5) plus added tests (G6, G7). The P0 build/test commands now cover five packages (P0-D1).

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `colcon build --symlink-install --packages-up-to lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common` | Exit code 0, no warnings from our packages |
| G2 | AUTO | `colcon test --packages-select` the five packages, then `colcon test-result --verbose` | All tests pass (lint included), 0 skipped |
| G3 | AUTO | `launch_testing`: start `mission_nav.launch.py` (`test_launch.py`, run by G2) | All seven stub nodes alive after 10 s; clean exit codes |
| G4 | AUTO | `ros2 interface show` for each internal type, plus `test_interfaces.py` | Fields match section 4 |
| G5 | AUTO | `ros2 topic info -v` on `/mission/state`, `/perception/hints`, `/perception/attention`, plus `test_contract_topics.py` | Publisher / subscribers present with reliability and durability per `docs/SPEC.md` 7.1; depth per `test_contract_qos.py` |
| G6 | AUTO (added) | Late subscriber on `/mission/state` (`test_contract_topics.py`) | Receives `STATE_PAUSED` |
| G7 | AUTO (added) | No velocity output (`test_contract_topics.py`) | No message on `/cmd_vel/behaviour`, `/cmd_vel/nav`, `/cmd_vel/mux` in 10 s |

No HUMAN gate tests in P0.

### Gate procedure

```bash
git fetch origin && git rebase origin/main     # AGENTS.md 8.2
rm -rf build install log                        # clean: shared paths changed since the last local build
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77    # isolate tests from other ROS traffic
colcon build --symlink-install --packages-up-to <G1 packages> 2>&1 | tee /tmp/p0_build.log
source install/setup.bash
colcon test --packages-select <G1 packages> --event-handlers console_direct+
colcon test-result --verbose
ros2 interface show lite3_mission_nav_interfaces/action/CrossStairs   # and PushCurtain, SetGait
ros2 launch lite3_mission mission_nav.launch.py &                     # then:
ros2 topic info -v /mission/state; ros2 topic info -v /perception/hints; ros2 topic info -v /perception/attention
```

Record the commit hash tested and each result in the history gate entry.

## Facts to verify

- `/imu/data` message type: assumed `sensor_msgs/Imu`, UNVERIFIED (`docs/SPEC.md` 3). Used only as a subscription type in P0; confirmed in P1 from a bag.
- `/map` QoS from the SLAM node: assumed reliable, transient local (slam_toolbox default, UNVERIFIED); checked in P1.
- `twist_mux` lock behaviour on timeout: UNVERIFIED; checked in P2 (affects P0-D7 only in rate).
- ToF serial port name and baud: placeholders, set in P4.
- Dev machine state (checked 2026-11-15): Humble desktop installed; `launch_testing_ros`, `ament_flake8`, `ament_pep257`, lint_cmake, xmllint, `nav_msgs`, `visualization_msgs`, `sensor_msgs`, `pyserial` present; `nav2_msgs`, `twist_mux`, `pointcloud_to_laserscan`, `slam_toolbox` absent; `sudo` needs a password.

## Risks and open questions

- Package licence: `TODO`, as in the shared and perception packages; no `ament_copyright` test.
- `rclpy` `get_publishers_info_by_topic` reports QoS of remote endpoints; history depth is not exchanged by DDS, so G5 cannot check depth from the graph (covered by the unit test instead).
- Review items left pending by the owner on 2026-11-15 (not part of P0): lidar near-field wall visibility (D1), `Hint` stamp meaning (contract), perception behaviour for PAUSED/MANUAL, stairs-hint de-duplication, updating UNVERIFIED lidar/camera frames from perception's bag findings, stale proposal pointer in spec line 11.

## Execution notes for unattended work

- The agent stops and asks only when: (a) a commit is rejected by the hook; (b) the spec turns out ambiguous in a way these decisions do not cover; (c) a gate test fails and the fix would change a gate criterion; (d) the gate passes and the branch is ready to merge (merge needs the owner's word, `AGENTS.md` 8.3).
- No `sudo`, no system `pip install`, no robot. Everything above builds with what is installed.
- Push the branch after each commit (`git push -u origin mission_nav/p0-skeleton`) so progress is visible remotely.
- After the P0 gate passes and the owner approves the merge: write `PLAN_P1_MISSION_NAV.md` using the owner's recorded bag (being copied from the owner's laptop to this machine; expected under `~/lite3_ws/bags/`, which git ignores), then stop for approval. Start by reading the bag's metadata (`ros2 bag info`) to verify topics, types and the static TF.
- Owner said on 2026-11-15 they will install `ros-humble-{nav2-msgs,navigation2,slam-toolbox,twist-mux,pointcloud-to-laserscan,vision-msgs}`. Check with `dpkg -l` before relying on them.
