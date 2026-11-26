# Proposal for mission_nav: asynchronous DDS publishing (2026-11-26)

From: perception (Anton). To: mission_nav (Luke). Needs: Luke's changes in `src/mission_nav/` (launch file, optionally `locomotion_manager_node.py`). No shared path or contract change.

**Status:** parked, not sent (Anton, 2026-11-26). Perception keeps synchronous publishing by default and has a `publication_mode` launch argument to opt in. Send this only if mission_nav's H5 run, with the D3 reader-side fix in place, still shows the tf lag.

## 1. Why

Humble's Fast DDS layer publishes **synchronously** by default. Verified on our install: `rmw_fastrtps_cpp` 6.2.10 logs "Using default SYNCHRONOUS publishing mode" for an unset or unknown `RMW_FASTRTPS_PUBLICATION_MODE`, and accepts `SYNCHRONOUS`, `ASYNCHRONOUS` and `AUTO`.

In synchronous mode, `publish()` sends to every matched reader's address on the caller's own thread before it returns, including readers on the laptop over Wi-Fi. When a send blocks (for example the socket buffer fills because Wi-Fi is slow), the publishing callback or timer stalls.

This fits run6 and run7, where `odom_bridge`'s transform was 7 to 14 s late while the dashboard was connected. The D3 patch (merged, `565d018`) attacks the same symptom from the reader side: the dashboard now reads `/tf`, `/map` and `/rosout` best effort, so the robot no longer resends for the laptop. Asynchronous publishing attacks the writer side, so a slow send cannot hold up the node itself. Neither is proven to be the cause. That is what the test in section 5 is for.

## 2. What asynchronous publishing changes

`publish()` serialises the message, stores it in the writer's history, wakes a Fast DDS sending thread (one per process) and returns at once. That thread does the network sends.

**Gains**
- Callbacks and timers no longer wait on the network. `odom_bridge`'s tf broadcast, the controller loop and `slam_toolbox` keep their rate whatever the laptop's link does.
- If sending falls behind, newer samples replace queued older ones within the history depth, instead of everything arriving late.
- It is a writer-side setting, per process. Readers do not care, so it can be rolled out one node at a time and mixed freely.

**Costs**
- About microseconds to a millisecond of extra latency per message (handover to the sending thread). As we recall, this is why Galactic changed the default from asynchronous to synchronous (from memory, not checked).
- The sending thread is shared by every topic in the process, so one blocked send delays all of that process's output, local deliveries included. This is contained in our stack: `mission_nav.launch.py` starts every node, Nav2 servers included, as its own process (no composable container), so one node's slow send cannot delay another node.
- **Messages published just before a process exits may not be sent.** See section 3: this is the one that matters for safety.
- A little more memory, bounded by the history depths already set.

**Race conditions**
- Changing a message after `publish()` is safe in both modes (it is serialised first).
- Order is kept within one publisher.
- Order across topics was never guaranteed over the network. Locally, synchronous mode usually delivered messages in publish order, so code that relied on it could have worked by luck. If anything in mission_nav expects topic A before topic B (for example a `/mission/state` change before a goal or command published right after it), async can expose it. Running your test suite with the variable set (section 5) is the check.

## 3. Safety: the shutdown zeros in locomotion_manager

`locomotion_manager_node.py` `destroy_node()` publishes `shutdown_zero_count` (5) zero `Twist` messages, `shutdown_zero_period_s` (0.05 s) apart, then calls `super().destroy_node()` straight away. The comment records why: the motion host holds the last velocity it received (0.1 m/s left standing, robot session 2026-11-20).

With asynchronous publishing, the zeros sent during the sleeps go out, but the last one may still be queued when the node is destroyed. The stream would most likely still end with zeros, but "most likely" is not good enough for the motion path. Two options; we recommend (a):

- **(a) Keep `locomotion_manager` synchronous.** Set `additional_env={'RMW_FASTRTPS_PUBLICATION_MODE': 'SYNCHRONOUS'}` on its `Node` in `mission_nav.launch.py`. Its readers are the motion path, not the laptop, so it gains little from async anyway. (Not checked: whether the motion host's reader is on the NUC or across the robot's Ethernet.)
- **(b) Wait for the zeros.** After the loop, call `self._robot_pub.wait_for_all_acked(Duration(seconds=0.5))` before `super().destroy_node()`. Humble's rclpy has this method, and it waits only for reliable publishers. `_robot_pub` is reliable (created with a depth only), so it would wait for the motion host's acknowledgement.

Either way, the GO, STOP and Manual paths are unchanged in function. `rr stop` and `rr manual` call services through the CLI, which does not inherit the launch file's environment.

## 4. Proposed change

Mirror perception's launch files (`src/perception/lite3_perception/launch/perception.launch.py`), where the default is `SYNCHRONOUS` and `ASYNCHRONOUS` is opt-in:

```python
from launch.actions import SetEnvironmentVariable

# rmw_fastrtps_cpp 6.2.10 (Humble) accepts these; its default is SYNCHRONOUS.
PUBLICATION_MODES = ['ASYNCHRONOUS', 'SYNCHRONOUS', 'AUTO']

# First in the LaunchDescription, before any Node:
DeclareLaunchArgument(
    'publication_mode', default_value='ASYNCHRONOUS',
    choices=PUBLICATION_MODES,
    description='RMW_FASTRTPS_PUBLICATION_MODE for these nodes'),
SetEnvironmentVariable('RMW_FASTRTPS_PUBLICATION_MODE',
                       LaunchConfiguration('publication_mode')),
```

plus option (a) or (b) from section 3 for `locomotion_manager`.

We advise against exporting the variable in `run_robot.sh`. It would also reach the CLI tools that `rr` and the dashboard start (`ros2 topic pub -t 6`, `ros2 service call`), which publish and then exit: the case where async can drop the last message.

**Rollback:** `rr up publication_mode:=SYNCHRONOUS` (and `bringup.sh up -- publication_mode:=SYNCHRONOUS` for perception) restores today's behaviour with no code change.

## 5. Tests

**AUTO (mission_nav)**
- `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS colcon test --packages-select lite3_mission lite3_locomotion`: catches ordering assumptions in tests that create nodes in-process.
- A launch test check that every started process has the variable, as perception's `test_launch.py` now does through `proc_info.processes()` and `process_details['env']`. If you take option (a), `locomotion_manager` gets `SYNCHRONOUS`.
- If you take option (b), a unit test that `destroy_node()` calls `wait_for_all_acked` after the zeros.

**HUMAN (with H5, next robot run)**, one run each with `publication_mode:=SYNCHRONOUS` and the default `ASYNCHRONOUS`, the dashboard connected over Wi-Fi both times:
- Age of `odom -> base_footprint` on the NUC during exploration (target under about 0.1 s, as in H5).
- With `compute:=workstation`: detection latency in the lidar_fusion stats, and the image_relay rate.
- `rr down` while standing: the robot stays still, and the log shows "zero velocity sent at shutdown".
- Record the tf ages and latencies for both modes.

## 6. Not in this proposal

- **`non_blocking_send`** on Fast DDS's UDP transport (an XML profile through `FASTRTPS_DEFAULT_PROFILES_FILE`) would make a full socket buffer drop the packet instead of blocking. With async, the block moves to the sending thread; this would remove it. Not yet checked for our Fast DDS 2.6.12, and it affects every reliable stream, so it is a separate, later change.
- Larger kernel UDP buffers (`net.core.rmem_max`, `wmem_max`) on the NUC, workstation and laptop. They need `sudo sysctl` on each machine, so they are for the owners to decide.
- Perception's remaining reader-side changes (the dashboard's scene-request, located and cell-map subscriptions best effort; `/map` and the cell map best effort in `arena.rviz`) are in perception's section and do not need mission_nav.
