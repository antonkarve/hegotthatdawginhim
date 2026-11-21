# Mission_nav section

Section: mission_nav. Owner: Luke.

- Spec: `docs/mission_nav/SPEC_MISSION_NAV.md` (code layout in section 3, phases and gates in section 7).
- History: `docs/mission_nav/HISTORY_MISSION_NAV.md` (current phase and gate status in the latest entries).
- Phase plans: `docs/mission_nav/plans/`.

Local rules:

- Logic goes in ROS-free `core/` modules, unit-tested with plain `pytest`. Nodes are thin wrappers: convert messages to plain Python types, call `core/`, convert back.
- Contract QoS, typed parameter declaration and the node entry point come from `lite3_mission_nav_common`; do not copy them into other packages.
- Parameters are declared typed with no default in code; every value lives in the package's `config/` YAML.
- Only `locomotion_manager` may ever command the robot (spec C1). Every failure path in locomotion code ends in a zero-velocity command.
- Run launch tests isolated from other ROS traffic: `export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77` before `colcon test`, and add `--executor sequential`: packages tested in parallel share that domain, and one package's launch test can publish on another's topics (seen 2026-11-18 with `/mission_nav/pause`).
- On a WSL machine with `networkingMode=mirrored` (check `ip -4 addr`: a LAN address on `eth*` instead of `172.x`), UDP multicast discovery fails, even with `ROS_LOCALHOST_ONLY=1`. Run tests there with `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/mission_nav/tools/fastdds_shm_only.xml ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=77` (shared memory only). After interrupted runs, `fastdds shm clean` removes stale segments.
- The owner often approves by mobile while away: keep questions short and self-contained, push the branch after each commit.
