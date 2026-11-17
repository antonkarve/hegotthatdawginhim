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

## Notes

- **The side cameras ran with `rgb8` output during this recording, not `yuv422_yuy2`.** `side_cameras.log` shows the driver's "yuv422_yuy2 => rgb8" conversion warning, which H1 showed only in `rgb8` mode. The NUC's installed config follows the source through `--symlink-install`, so its checkout most likely did not yet have `836a277` (the switch to `yuv422_yuy2`) when the cameras started.
  - G3 is not affected: the bag holds JPEG-compressed side images either way, and the replay decoded those.
  - The compressed-image check (`rec_compressed_check.txt`, 60 Hz on both cameras) shows that `image_transport` compresses `rgb8` output. It does not show that `yuv422_yuy2` output can be compressed; that is still UNVERIFIED.
- `/tf` has 0 messages in the bag, as in `lite3_20261111_113754`. Expected: `/tf` is published only in `lite3_auto` mode with a Nav2-based package running (Anton, 2026-11-17), and this recording used neither. G3 does not use `/tf`; P2 bags need it.
- `/imu/data` has 105.4 Hz in the bag, against about 26 Hz in `lite3_20261111_113754`. Spec and `docs/SPEC.md` list about 26 Hz. To check before P2.
- `/mission/state` was not published, as expected without mission_nav.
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
