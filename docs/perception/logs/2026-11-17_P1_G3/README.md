# P1 G3: bag replay rates

- **Test:** bag replay through `perception_bag.launch.py`; `test/test_bag_rates.py` counts detector outputs per camera (procedure: `../../plans/PLAN_P1_PERCEPTION.md`, "Recording `walk_cells_provisional_20261117`").
- **Pass when:** each camera publishes at >= 90% of its configured rate.
- **Date and run by:** 2026-11-17, Anton. Recorded on the workstation, replayed on the NUC.
- **Commit:** NUC `c70a9df` at the replay (reported by Anton). The workstation's commit was not recorded.
- **Bag:** `walk_cells_provisional_20261117`, variant A (compressed side images), 158.5 s. It is kept on the workstation (`~/bags/`), and the NUC copy was deleted after the replay. The cameras were not in their final mounts, which G3 does not depend on (decision Q4).
- **Result:** **pass.**

## Results

G3 replay on the NUC, without SLAM or Nav2 running:

| Camera | Input in bag | Detector output | Target | Achieved |
|---|---|---|---|---|
| front | 4122 frames, 26.0 Hz | 1519, 9.59 Hz | 10 Hz | 96% |
| left | 8063 frames, 50.9 Hz | 468, 2.95 Hz | 3 Hz | 98% |
| right | 7302 frames, 46.1 Hz | 468, 2.95 Hz | 3 Hz | 98% |

The recording over the network was clean. From the camera header stamps:

| Topic | Rate | Longest gap |
|---|---|---|
| front | 26.0 Hz | 0.30 s |
| left | 51.2 Hz | 0.25 s |
| right | 46.4 Hz | 0.24 s |

## Bag segments

During the run the robot fell over on uneven terrain, then was picked up and set down in another cell. The segments below come from `/imu/data` (tilt from the gravity direction, and rotation rate) and were checked against camera frames. Times are seconds from the start of the bag (bag start 2026-11-17 22:01:52 +0800, `1794924112.783`). The same table is in `bag_segments.yaml` (machine-readable).

| From | To | Phase | What the data shows |
|---|---|---|---|
| 0.0 | 37.0 | upright | On its feet in the first cell area; still until about 20 s, small movements after |
| 37.0 | 41.2 | unsteady | Uneven terrain; tilt up to about 30 deg |
| 41.2 | 41.8 | **falling** | Tilt passes 60 deg at 41.2 s and reaches about 124 deg |
| 41.8 | 56.0 | **flipped** | Lying on its right side, tilt about 125 deg, no motion; right camera dark |
| 56.0 | 57.7 | **righting** | Picked up; tilt back below 20 deg at 57.7 s |
| 57.7 | 86.6 | **carried** | Carried by hand; tilt up to about 20 deg; left camera covered; front sees the room and people outside the arena |
| 86.6 | 104.5 | set down | Placed in another cell (stairs to the right), still |
| 104.5 | 158.5 | upright | Moving again from the new cell |

- **The flipped-over section** runs from **41.2 s** (falls) to **57.7 s** (upright again). Counting the carry to the new cell, it runs to **86.6 s** (set down).
- **For pose and cell work from P2 onwards**, the robot's pose is not continuous across 37.0-86.6 s. Use 0-37 s and 86.6-158.5 s as two separate pieces (`ros2 bag play ... --start-offset 86.6`).
- **Converting times:** the camera header stamps are about 0.02 s (sides) to 0.07 s (front, median) earlier than bag time. `/imu/data` is stamped on the robot's own clock, not wall time: IMU stamp = bag time - 1794921363.056 s.

## Notes

- **The side cameras ran with `rgb8` output during this recording, not `yuv422_yuy2`.** `side_cameras.log` shows the driver's "yuv422_yuy2 => rgb8" conversion warning, which H1 showed only in `rgb8` mode. The NUC's installed config follows the source through `--symlink-install`, so its checkout most likely did not yet have `836a277` (the switch to `yuv422_yuy2`) when the cameras started.
  - G3 is not affected: the bag holds JPEG-compressed side images either way, and the replay decoded those.
  - The compressed-image check (`rec_compressed_check.txt`, 60 Hz on both cameras) shows that `image_transport` compresses `rgb8` output. It does not show that `yuv422_yuy2` output can be compressed; that is still UNVERIFIED.
- `/tf` has 0 messages in the bag, as in `lite3_20261111_113754`. Expected: `/tf` is published only in `lite3_auto` mode with a Nav2-based package running (Anton, 2026-11-17), and this recording used neither. G3 does not use `/tf`; P2 bags need it.
- `/imu/data` has 105.4 Hz in the bag, against about 26 Hz in `lite3_20261111_113754`. Spec and `docs/SPEC.md` list about 26 Hz. To check before P2.
- `/mission/state` was not published, as expected without mission_nav.
- **The left camera's image is upside down** (rotated 180 deg). For example, at 145 s the survivor print appears head-down in the left image and upright in the right one. The camera was probably mounted the other way up; mounts were not final for this bag (Q4). G3 is not affected, but the detector will find far fewer people in upside-down images, so it matters for H3 and later. **Decision (Anton, 2026-11-17):** the mount is fixed before any further bag is recorded. When this bag's left images are used (detection trials, fixtures), they are flipped by hand (`cv2.rotate(img, cv2.ROTATE_180)`); the detector gets no rotation setting.
- NUC addresses: `192.168.1.79` (hotspot) and `192.168.10.79`, which looks like its RI_network address. Which of them the workstation used to copy the bag was not recorded.

## Files

`nuc/` (written to `~/p1_logs` on the NUC):

| File | Content |
|---|---|
| `g3_bag_rates.txt` | G3 test output: one line per camera |
| `rec_compressed_check.txt` | Session 1 check: compressed side images arrive (60 Hz each) |
| `side_cameras.log` | Driver log of the detached side cameras during the recording |
| `cameras_walk_cells_provisional.yaml` | Cameras file used for the replay (side `transport: compressed`) |
| `nuc_addresses.txt` | `hostname -I` on the NUC |

`workstation/` (written to `~/p1_logs` on the workstation):

| File | Content |
|---|---|
| `rec_bag_rates.txt` | `bag_rates.py --stamps` on the recorded bag: per-topic table, rates and gaps |
| `ws_qos_overrides.yaml` | Best-effort QoS override used for the side-camera topics |

`bag_segments.yaml`: the bag's segments (fall, carry, set-down) with time conversions.
