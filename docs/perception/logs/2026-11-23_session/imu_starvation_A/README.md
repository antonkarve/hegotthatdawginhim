# Walk A (2026-11-23) IMU starvation analysis scripts

Used for `docs/perception/notes/2026-11-25_walk_A_slam_failure.md`. Run with ROS Humble sourced:

```bash
python3 extract.py bags/walk_cells_A_2026-11-23/walk_cells_A_2026-11-23_0.db3 A.pkl   # about 5 min
python3 an1.py A.pkl   # per-topic rates, stamp and receive gaps, latency, 60-130 s
python3 an2.py A.pkl   # gaps 84-97 s, FAST-LIO pose per scan 88-96 s
python3 an3.py A.pkl   # IMU motion per second, samples at the gap edges
python3 an4.py A.pkl   # IMU counts, lidar lag vs FAST-LIO output, leg odometry
```
