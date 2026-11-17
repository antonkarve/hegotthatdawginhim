# P1 H1: side cameras on the robot

- **Test:** `side_cameras.launch.py` on the robot, both cameras (procedure: `../../plans/PLAN_P1_PERCEPTION.md`, "H1").
- **Pass when:** both topics publish in the chosen mode; frame IDs are the optical frames; each camera is on the correct side; rate (with `topic_rate.py`) and CPU recorded with both running.
- **Date and run by:** 2026-11-17, Anton, on the NUC over SSH.
- **Commit (NUC):** `9065e88`, inferred. The robot setup's checksum check found the committed models, which first appear in `a7a776a`, and `9065e88` was the branch head then. It was not recorded on the robot.
- **Result:** **pass.**

## Results

- Both topics publish at 1280 x 720, with frame IDs `cam_left_optical_frame` and `cam_right_optical_frame`.
- Sides: covering the left lens dropped only the left brightness (148 to 23-52). `/dev/camera1` (port 1) is left and `/dev/camera2` (port 3) is right, as configured.
- All driver parameters applied; `exposure_dynamic_framerate` is a boolean.
- Rates and CPU over 60 s:

  | `output_encoding` | Left | Right | Driver CPU (both) | Driver PSS (both) |
  |---|---|---|---|---|
  | `rgb8` | 25.7 Hz, max gap 0.52 s | 35.9 Hz, max gap 0.30 s | 115% of one core | 108 MB |
  | `yuv422_yuy2` | 51.9 Hz, max gap 0.13 s | 33.2 Hz, max gap 0.52 s | 22% | 90 MB |

  Decision: `yuv422_yuy2` (Anton).
- `image_transport` topics `compressed`, `compressedDepth` and `theora` exist for both cameras.
- MJPG is not supported: the driver crashes with a `cv_bridge` exception.
- A missing calibration file gives an error and a warning; the driver runs uncalibrated.

## Files

`nuc/` (written to `~/p1_logs` on the NUC):

| File | Content |
|---|---|
| `h1_topics.txt` | Side-camera topics, including the `image_transport` ones |
| `h1_headers.txt` | Header, size and encoding of one image per camera |
| `h1_params.txt` | Driver parameters read back from both nodes |
| `h1_launch_rgb8.log`, `h1_launch_yuy2.log`, `h1_launch_mjpg.log` | Driver logs for each mode (the MJPG one ends in the crash) |
| `h1_rate_rgb8.txt`, `h1_rate_yuy2.txt`, `h1_rate_mjpg.txt` | `topic_rate.py` over 60 s (MJPG: no topics) |
| `h1_cpu_rgb8.txt`, `h1_cpu_yuy2.txt` | `proc_monitor.py` over 60 s |
| `h1_calib.txt` | Calibration-file lines from the driver logs |
| `side_yuy2.yaml`, `side_mjpg.yaml` | Driver settings used for the `yuv422_yuy2` and MJPG runs |

`terminals/`: `h1_terminal1.txt` to `h1_terminal3.txt`, transcripts of the three SSH terminals. They include the robot setup output (OpenVINO version, model checksums, build) and the side check.
