# P1 H2: detector load on the NUC with SLAM and Nav2 (`lite3_launcher`)

- **Test:** P1 H2, Part B (B1-B8) (procedure: `../../plans/PLAN_P1_PERCEPTION.md`, "H2"). Part A ran and passed on 2026-11-18 (`../2026-11-18_P1_H2/`).
- **Pass when:** with `t2` (FP32, 2 threads), both standing and walking: front >= 8 Hz, sides >= 2 Hz, perception PSS < 1.5 GB (target); CPU and RAM of perception and of the stack recorded, with any slowdown of the stack against its baseline.
- **Date and run by:** 2026-11-19, Anton, on the NUC over SSH (01:50-02:20 NUC time, UTC).
- **Commit (NUC):** `23d8e53`, inferred. It was recorded on 2026-11-18, and the branch did not change in between; not recorded again on 2026-11-19.
- **Stack:** `lite3_launcher` (`ros2 launch lite3_launcher lite3.launch.py slam:=True`), standing in for mission_nav's stack. Robot in `lite3_manual`, walked with the handheld remote. No Nav2 goal was sent, so the MPPI controller stayed idle.
- **Result:** **pass.**

## Deviations from the procedure

- **Sitting, not standing.** In every "standing" run (`base_still`, `t2`, `t1`, `t4`, `int8_t2`) the robot was **sitting** still, to save battery (Anton). Sensors and software run the same in both postures; only the robot's height differs. So the CPU and rates should be the same.
- **`base_still` ran on an earlier boot.** The launcher PIDs fall from 34xx (`base_still`, about 01:51) to 18xx (from `base_walk` on, launcher started 01:58:52), so the NUC was restarted between B2 and B3. Likely cause (Anton, unconfirmed): low battery and a current surge when the robot stood up. `check_launcher_log.txt` is from the first boot. `lite3_launcher.log` is from the second, and it has the same three start lines and no `ERROR` or `process has died`.
- **`base_still` overlapped an earlier stack block.** That block was started before the launcher was up and was still running. Its output is the first half of `nav_base_still.txt`, where every topic is `not found`. Its `proc_monitor.py` (pid 3206) is counted in `cpu_stack_base_still.txt`: 0.7% CPU and 7.1 MB PSS of the `TOTAL`. Without it, the baseline is 61.2% and 385.6 MB.
- **`launch_t2.log` belongs to the last `t2` launch.** B6 reused `V=t2`, so the walking run and a later relaunch overwrote the standing run's launch log. The standing and walking detector lines are in `terminals/T3_transcript.txt`.
- **Part A was not repeated** on 2026-11-19. Every health topic ran at its usual rate in every run.

## Results

Detector output (`stamp` mean of `/perception/detections/*`, 120 s) and CPU and memory. CPU is in % of one core, PSS is the peak, and "stack" means `lite3_launcher`'s processes:

| Run | Robot | Front | Left | Right | Inference | Detector CPU | Perception CPU | Perception PSS | Stack CPU | Stack PSS |
|---|---|---|---|---|---|---|---|---|---|---|
| `base_still` | sitting | - | - | - | - | - | - | - | 61.2% | 386 MB |
| `base_walk` | walking | - | - | - | - | - | - | - | 64.9% | 410 MB |
| **`t2`** | sitting | **9.82 Hz** | **3.00 Hz** | **3.00 Hz** | 35-36 ms | 146% | 301% | **530 MB** | 107% | 432 MB |
| `t1` | sitting | 9.74 Hz | 3.00 Hz | 3.00 Hz | 53-55 ms | 133% | 289% | 533 MB | 112% | 454 MB |
| `t4` | sitting | 9.86 Hz | 3.00 Hz | 3.00 Hz | 37-39 ms | 205% | 338% | 530 MB | 105% | 479 MB |
| `int8_t2` | sitting | 9.97 Hz | 3.00 Hz | 3.00 Hz | 17-19 ms | 83% | 237% | 528 MB | 103% | 499 MB |
| **`walk_t2`** | walking | **9.99 Hz** | **3.00 Hz** | **3.00 Hz** | 30-34 ms | 133% | 266% | **531 MB** | 107% | 521 MB |

Pass figures for `t2`, standing and walking: front 9.82 and 9.99 Hz (>= 8), sides 3.00 Hz (>= 2), perception PSS 530 and 531 MB (< 1.5 GB).

The detector:

- All variants reach the configured 10 Hz front and 3 Hz sides; the largest gaps are 0.2-0.3 s front and up to 0.77 s on the left. "Frames replaced" rose to 5-44 per run.
- 4 threads are no faster than 2 (37 against 35 ms), but cost 60 points more CPU. 1 thread is slower (54 ms), yet still keeps up.
- INT8 halves both the inference time and the detector CPU (83% against 146%). Its accuracy against FP32 has not been checked.

Perception's other nodes are still stubs, but take 100-130% CPU together:

- `reporter` 44-61%;
- `qr_reader` 32-47%: it subscribes to all three camera images, including both raw 1280 x 720 side streams;
- `lidar_fusion` 22-25%: it subscribes to `/livox/points`;
- the two side-camera drivers about 30% together;
- `scene_query` and `scoring_client` under 1%.

Navigation stack health (`nav_*.txt`):

- **Rates:** unchanged in every run against its baseline. `/fastlio/odometry`, `/odom` and `/scan` at 10.00 Hz with max gaps of 104-105 ms. The one exception is `walk_t2`: `/scan` 9.99 Hz with one 202 ms gap, and one 819 ms local-costmap gap. `/local_costmap/costmap` 1.66-1.67 Hz, `/global_costmap/costmap` 0.55-0.67 Hz and `/map` 0.50 Hz throughout, with perception off too.
- **CPU:** the stack's CPU rises from 61-65% to 103-112% when perception runs, in every variant, although its output does not change. Every stack process rises:
  - near-idle ones (`lifecycle_manager`, `map_saver_server`) from 1.6% to about 4%;
  - `odom_relay` from 6% to 10-11%;
  - the Nav2 container from 15-16% to 32-36%;
  - Fast-LIO from 33-35% to 43-47%.

  The same work seems to cost more CPU time when the cores are busy: shared cores, or scheduling on the hypervisor, since the NUC runs a Proxmox `-pve` kernel. This explanation is UNVERIFIED. Perception plus the stack measure about 410% of one core.
- **CPUs** (from an earlier `lscpu` on the NUC, supplied by Anton on 2026-11-19, not taken during this run):
  - an i5-13420H (4 hyperthreaded P-cores and 4 E-cores, 12 logical CPUs), of which 10 are online (2-11);
  - so the load is about 40% of the online CPUs, but hyperthread siblings and E-cores are slower, so the real headroom is smaller;
  - there is no hypervisor line, and the kernel is Proxmox's, so the NUC is probably a Proxmox LXC container given 10 CPUs (UNVERIFIED). That would also explain why the sensor drivers are absent from its process list.
- **Memory:** Fast-LIO's RSS grows steadily, with the robot sitting as well as walking: 169 MB at `base_still`, 177 MB at `base_walk`, then 203, 225, 247, 267 and 283 MB through `walk_t2`. That is about 7 MB/min over the 15 min of the second boot, so it would add about 300 MB over a 45-minute run.

TF (B7):

- The tree is `map -> odom -> base_link`, with `base_link -> livox_frame`, the Orbbec frames under `base_link -> camera_link`, and `odom -> lidar_init`. The side-camera frames are absent, as expected: their mounts go in the URDF in P2.
- `/tf` is received at 59.5 Hz.
- Publishers on `/tf`: `slam_toolbox`, `odom_relay`, `laser_mapping` (Fast-LIO's node name) and `lite3_domain_bridge_9`. The last one suggests the robot's topics are bridged into domain 9 from another domain (UNVERIFIED).
- `/tf_static` shows n=0 in `tf_rates.txt` because `topic_rate.py` subscribes with volatile durability and misses latched messages. The static transforms are in `tf_frames.gv`.

## Files

`nuc/` (written to `~/perception_logs/2026-11-19_P1_H2` on the NUC):

| File | Content |
|---|---|
| `lite3_launcher.log`, `lite3_launcher_prefix.txt` | Launcher output (second boot), install path |
| `check_launcher_log.txt` | Launcher start lines (first boot) |
| `perception_t1.yaml`, `perception_t2.yaml`, `perception_t4.yaml`, `perception_int8_t2.yaml` | B1 variants |
| `nav_<run>.txt`, `cpu_stack_<run>.txt` | Stack health topics and stack CPU and memory, per run |
| `rates_<run>.txt`, `cpu_perception_<run>.txt` | Detector output rates and perception CPU and memory, per run with perception |
| `top_processes.txt` | Top processes by CPU during `base_still` (first boot) |
| `side_cameras.log` | Side-camera drivers (B4) |
| `launch_t1.log`, `launch_t4.log`, `launch_int8_t2.log` | Perception launch logs |
| `launch_t2.log` | Last `t2` launch, after `walk_t2` (see Deviations) |
| `detector_stats.txt` | Detector log lines from the launch logs |
| `tf_frames.pdf`, `tf_frames.gv`, `tf_rates.txt`, `tf_publishers.txt` | B7 |
| `summary.txt` | B8 summary |

`terminals/`: `T1_transcript.txt` to `T4_transcript.txt`, the four terminals from B3 on.
