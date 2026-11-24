# Walk A (2026-11-23) SLAM failure: what the bag shows

Date: 2026-11-25
Bag: `bags/walk_cells_A_2026-11-23` (296.4 s, recorded on the NUC). Scripts: `docs/perception/logs/2026-11-23_session/imu_starvation_A/`.
Question: why did FAST-LIO, and slam_toolbox after it, lose the pose? Earlier suggestion: an IMU rate dropout combined with fast motion.

Times are bag seconds from the bag start (15:46:17.6 UTC). "Stamp" is the message header time; "receive" is the bag time.

## 1. Summary

- **Direct cause:** FAST-LIO was starved of IMU data. `/livox/imu` delivered 26 samples in 88.5-92.0 s, where about 700 were due. The pose step comes in the first scans after the two longest gaps (0.69 s from 90.13 s, 0.65 s from 91.04 s).
- **Fast motion is not supported.** The robot was nearly standing, shuffling in place (leg odometry 0.32 m/s at most, a few cm of travel). Body rates during the gaps were at most 0.9 rad/s. Earlier in the same walk FAST-LIO handled 6.1 rad/s and 6 g at the full IMU rate. The motion still mattered: the robot was stepping, not still, so the few IMU samples FAST-LIO got were mid-step readings. It then had to bridge gaps of 0.65 s with them.
- **Root cause of the starvation: not determinable from the data at hand.** Several independent inputs lost data at the same moments, which points at the NUC's ROS container not servicing its inputs. Nothing recorded explains why (section 4).

## 2. Chain of events

| Time (s) | Evidence |
|---|---|
| 0-75 | Healthy: `/livox/imu` about 200 Hz, `/livox/points` about 0.12 s behind its stamps, FAST-LIO stable. Turns at up to 6.1 rad/s (20-30 s, 60-75 s) without trouble. |
| 76 | First stall: 45 IMU samples in that second, lidar 0.28 s late. Recovers by 78 s. |
| 79-88 | IMU degraded: 93-187 samples per second, many gaps of 0.1-0.2 s. |
| 85.5 | Leg odometry: the robot has stopped, and shuffles in place to about 93 s. |
| 88.5-92.0 | IMU nearly gone: 8, 3 and 6 samples in the seconds starting 89, 90 and 91 s. Stamp gaps 0.22 s (89.22), 0.24 s (89.89), **0.69 s (90.13)**, **0.65 s (91.04)**. |
| 89.25-90.05 | `/livox/points` delivery lag climbs from 0.25 s to 1.07-1.18 s. Frames are complete (about 19,970 points, as usual). FAST-LIO's output trails each frame's arrival by the same small offset as normal, so FAST-LIO's own lidar input was late by the same amount. |
| 89.85 | First pose wobble with the robot standing: FAST-LIO z -2.5 cm, x -5 cm. |
| 90.15-90.75 | Lidar frames missing in the bag. FAST-LIO also emits nothing for these scans except the one at 90.35 s. |
| 90.85 | Second wobble: z +7 cm. |
| 91.04 | Last IMU sample before the 0.65 s gap. Mid-step: roll rate 0.65 rad/s, acceleration about 0.4 g away from the resting reading. |
| 91.05-91.65 | Scans processed with no new IMU data. The pose holds (0.647, -0.851, 0.206). |
| 91.69 | IMU resumes. |
| **91.75-91.95** | **The step.** Per-scan moves of 0.30 m (dz -0.29), 0.20 m, 0.22 m: about 0.4 m sideways and 0.35 m down in total. Before this, the largest per-scan move in 0-92 s was 0.12 m, while walking. |
| 92.4 | The same step appears in `/tf` (lidar still about 0.65 s late). This is the 92.4 s in `HISTORY_PERCEPTION.md` 2026-11-24. |
| 92.4-296 | Degraded, then runaway (`slam_analysis_A.txt`). FAST-LIO's first "No Effective Points!" is at about 265 s. IMU loss gets worse from about 240 s (4-20 Hz), when FAST-LIO's CPU use had risen. That is likely a consequence, not a cause. |

## 3. What was ruled out, and how

- **Lidar degeneracy or a bad scene:** full point counts throughout, and the robot stood in the same spot with a stable pose for the 0.6 s just before the step. FAST-LIO reported no "No Effective Points!" until about 265 s.
- **Fast motion:** as in section 1 (leg odometry, gyro peaks against earlier peaks at the full IMU rate).
- **Losses only in the bag recorder:** FAST-LIO's output was delayed by the same 1 s as the bag's lidar, so FAST-LIO's inputs were affected too. The bag recorder does drop some large `/livox/points` messages on its own (454 FAST-LIO stamps have no matching bag frame, spread over the whole bag). That is separate from the IMU loss.
- **One sensor failing:** the Livox IMU (Ethernet), the robot's `/imu/data`, `/leg_odom`, `/leg_odom2` and `/joint_states` (a different device, its own clock), and the USB front camera all have stamp gaps at the same instants. For example, the front camera has gaps of 0.70 s from 89.86 s and 0.57 s from 90.89 s. Stamp gaps mean the messages never arrived, not that they arrived late: IMU samples that did arrive were under 60 ms late.

The mechanism (sparse mid-step IMU samples corrupting FAST-LIO's propagated state, which the lidar update then locks onto) is an inference. It cannot be checked by replay: FAST-LIO reads `/livox/lidar` (Livox custom message, `lidar_type 1`), and that topic is not in the bag.

## 4. Why the inputs stalled: open

What is known:

- `top_walk_A.txt` (UTC, 5 s samples) is unremarkable through 15:47:42-15:47:52 (bag 85-95 s): about 45% idle, 0.0 st, 0.0 wa, 4.3 GB free, load about 9-10. FAST-LIO used about 75% of one core, each side-camera node about 75%, `ros2` (recorder) about 20-30%.
- ROS runs in an LXC container on a Proxmox host (`notes/2026-11-17_side_camera_integration.md` section 2). Inside a container, `top`'s idle and steal figures do not show host contention or cgroup CPU throttling.
- Walk B, on the same stack the same afternoon, had about 191 Hz IMU and 3 gaps over 150 ms.

Hypotheses, all UNVERIFIED:

1. cgroup CPU quota throttling of the container, or contention from other guests on the Proxmox host.
2. Network or NIC receive stalls. This would not explain the USB camera gaps.
3. DDS delivery stalls. This would not explain the camera gaps either.

Hypothesis 1 is the only one that fits every source, the USB camera included.

Checks for the next session on the NUC:

```bash
cat /sys/fs/cgroup/cpu.max /sys/fs/cgroup/cpu.stat   # before and after a run: nr_throttled, throttled_usec
python3 src/perception/lite3_perception/tools/topic_rate.py /livox/imu /leg_odom --duration 10
```

Run the rate check with only these two topics. Before walk B, the same Python probe, subscribed to the camera topics as well, reported `/livox/imu` at 17.6 Hz with 272 ms gaps while `/leg_odom` ran at 192 Hz. With heavy topics alongside, the probe loses messages itself and cannot vouch for a sensor. Ask the course staff whether the container has a CPU limit and what else runs on the host.

## 5. For mission_nav (Luke)

- SLAM in `lite3_launcher` loses the pose when the IMU stream falls far below 200 Hz, even with the robot standing.
- A live IMU-rate and gap monitor (for example, more than 0.2 s without `/livox/imu` raises an alert) would catch this before it costs a run.
