# Plan P0: Perception skeleton

Branch: `perception/p0-skeleton`.

## Goal and scope

From `SPEC_PERCEPTION.md` section 12, P0:

> Both packages, all five nodes as stubs, launch files, config files.

Also from `docs/SPEC.md` section 9 (Skeleton milestone, 13 Nov): "each section has a stub node exchanging the section 7 topics".

Out of scope: any detection, fusion, QR, VLM or reporting logic (P1-P5).

## Tasks

1. **`lite3_perception_interfaces`** (ament_cmake): `LocatedDetection`, `LocatedDetectionArray`, `QrDecode`, `SceneQuery.action`, copied from spec section 4. Lint: `ament_lint_auto` with xmllint and lint_cmake.
2. **`lite3_perception` package scaffold** (ament_python): `package.xml`, `setup.py`, `setup.cfg`, `resource/`, `requirements.txt`, `models/.gitkeep`, `tools/.gitkeep`, `core/__init__.py`, flake8 and pep257 tests.
3. **Config files**: `perception.yaml` (node parameters from spec section 6 and all topic names), `cameras.yaml` (spec section 5), `classes.yaml` (spec section 7 COCO mapping), `prompts.yaml` (placeholder; written in P4).
4. **Five stub nodes**: each declares its parameters (typed, no defaults in code, so values come only from `config/`) and creates the publishers, subscriptions and action endpoints from spec sections 4 and 6, with no-op callbacks. Contract topics use the QoS from `docs/SPEC.md` section 7.1. `scene_query` answers every goal with `success=false`, `error="not_implemented"`. `reporter` publishes one fake report and its marker when `publish_fake_report` is true (default false; used only for the HUMAN gate).
5. **Launch files**: `perception.launch.py` (all five nodes, args `use_sim_time`, `publish_fake_report`), `perception_bag.launch.py` (same, `use_sim_time:=true`).
6. **Tests**: `test_interfaces.py` (internal types match spec section 4 field by field), `test_launch.py` (`launch_testing`: all five nodes alive after 10 s).

## Files

- `src/perception/lite3_perception_interfaces/{CMakeLists.txt,package.xml,msg/*.msg,action/SceneQuery.action}`
- `src/perception/lite3_perception/{package.xml,setup.py,setup.cfg,requirements.txt,resource/lite3_perception}`
- `src/perception/lite3_perception/lite3_perception/{__init__.py,contract_qos.py,ros_params.py,core/__init__.py,nodes/*.py}`
- `src/perception/lite3_perception/config/{perception,cameras,classes,prompts}.yaml`
- `src/perception/lite3_perception/launch/{perception,perception_bag}.launch.py`
- `src/perception/lite3_perception/test/{test_flake8,test_pep257,test_interfaces,test_launch}.py`
- `docs/perception/HISTORY_PERCEPTION.md`

## Gate tests

| # | Type | Test | Pass when |
|---|---|---|---|
| G1 | AUTO | `colcon build --packages-up-to lite3_perception` | Exit code 0, no warnings from our packages |
| G2 | AUTO | `colcon test --packages-select lite3_perception lite3_perception_interfaces` | All tests pass (lint included) |
| G3 | AUTO | `launch_testing`: start `perception.launch.py` (`test/test_launch.py`, run by G2) | All five nodes alive after 10 s |
| G4 | AUTO | `ros2 interface show` for each internal type (also checked field by field in `test/test_interfaces.py`) | Fields match section 4 |
| G5 | HUMAN | Stub reporter publishes a fake report | Report and marker visible in RViz on the laptop over RI_network |

### G5 procedure (HUMAN)

- **Setup:** the robot or a dev machine running this branch (commit given in the gate report), and Anton's laptop, both on RI_network with the same `ROS_DOMAIN_ID` (still TODO(both); pick a temporary non-default value and export it in every terminal on both machines). The laptop needs `lite3_interfaces` built, so it can echo `/reports`.
- **Steps:**
  1. On the robot or dev machine:
     `source install/setup.bash && ros2 launch lite3_perception perception.launch.py publish_fake_report:=true`
  2. On the laptop: `ros2 topic echo /reports` (start it after step 1 too, to check transient local).
  3. On the laptop: `rviz2`, Fixed Frame `map`, add MarkerArray on `/reports/markers` with Durability `Transient Local`.
- **Expected:** one `Report` (kind 2 survivor, id 1, label `fake_survivor`, position (1.0, 0.0, 0.3), evidence `P0 fake report`), and in RViz a red sphere at that position with text `1: fake_survivor`. Both still arrive when the laptop subscribes after the report was published.
- **Pass:** report echoed and marker drawn on the laptop over RI_network.
- **Record:** `ROS_DOMAIN_ID` used, a screenshot of RViz, the echoed report, and whether the late subscription received it.
- RViz needs a `map` frame to exist only as Fixed Frame. With no TF publisher RViz still draws markers in its fixed frame, so no TF is needed.

## Facts to verify

- `vision_msgs` is not installed on this dev machine (`ros-humble-vision-msgs` 4.1.1 is available in apt). It is also listed as not installed on the robot (`docs/SPEC.md` section 3). Owner approval is needed to install it.
- `/camera/color/image_raw/compressed` (`sensor_msgs/CompressedImage`) and `/livox/points` (`sensor_msgs/PointCloud2`) exist on the robot: confirmed from bag `lite3_20261111_113754` metadata. The bag has no raw colour image topic, so the stubs subscribe to the compressed topic.
- Side camera topics: still TODO(perception), UNVERIFIED (spec section 5 placeholders used).

## Risks and open questions

- Package licence: `TODO`, matching the shared packages. No `ament_copyright` test until a licence is chosen.
- Python has no `image_transport`; nodes subscribe to `<image_topic>/compressed` directly when `transport: compressed`.
