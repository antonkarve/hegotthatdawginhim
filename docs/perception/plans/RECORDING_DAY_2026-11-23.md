# Recording day, Monday 2026-11-23 | perception

Everything perception needs from the robot and from RI_network, in one day:

- **NET tests** (no robot):
  - S6, the scoring server; practice mode ends 26 Nov;
  - V3, both VLM backends;
  - R6, the mission replay with live backends.
- **Two walk bags:**
  - `walk_cells_A_2026-11-23`, for tuning;
  - `walk_cells_B_2026-11-23`, held out for the gates.

  Together they serve these open gate tests:
  - P2: G3, H1, H2, H3;
  - P3: Q3;
  - P4: V3 on walk B;
  - P6: R5, R6;
  - P8: training on A, evaluation on B;
  - Luke's P7 bag tests.

This replaces "Session B" in `PLAN_P2_PERCEPTION.md` where the two differ. The differences come from walk A (2026-11-20) and the work since:
- the branch;
- the safety flags on the perception check;
- the SLAM watch;
- the measured disk rate;
- the test cases for the new reporter logic;
- the NET block.

**Safety.** No step commands motion. The robot stays in `lite3_manual` and is walked only with the handheld remote. Send no Nav2 goals and do not touch the gamepad's LB button. Every perception launch in this guide has `dry_run:=true`, so nothing reaches the scoring server, except `score_check.py` in S6, which is meant to.

---

## 0. Timeline (about 5 hours)

| When | Block | Needs |
|---|---|---|
| Before Monday | 1. Preparation (printing, Luke, git, key, disk) | Dev machine, workstation, NUC |
| Start | 2. NET block 1: S6, V3 on walk A, R6 on walk A (about 45 min) | Workstation on RI_network. Can run while block 3 is set up |
| | 3. Robot bring-up and checks (30 min) | Robot, NUC |
| | 4. Layout A: set up, fill the ground truth, photograph (30-40 min) | Helper |
| | 5. Walk A: record (15 min), then check and copy off (15 min) | Robot, helper with stopwatch |
| | 6. Layout B, then walk B (same as 4 and 5) | |
| End | 7. NET block 2: truth for B, V3 on walk B, R6 on walk B (45 min) | NUC or workstation on RI_network |
| | 8. Wrap up: copy everything, report back | |

If time runs short, keep this order of priority:
1. S6 (deadline 26 Nov);
2. walk B (the gates need it);
3. walk A;
4. V3 on walk B with the course backend (needs RI_network);
5. the rest.

The cloud parts of V3 and R6 do not need RI_network; I can run them later from the dev machine.

---

## 1. Before Monday

### 1.1 Me (agent)

- [ ] Commit this guide and the empty truth folders (`docs/perception/truth/walk_cells_{A,B}_2026-11-23/`) on `perception/p6-reporter`.
- [ ] Push `perception/p6-reporter` (after your OK) and give you the commit hash. Call it `<COMMIT>` below. This branch holds everything: P2 fusion, P3 QR, P4 scene query, P5 scoring, P6 reporter, `score_check.py` and `vlm_eval.py`.

### 1.2 You

**Print** (at 100% / "actual size"; check the 5 cm bar on each page with a ruler):
- [ ] `~/perception_logs/2026-11-23_prep/qr_layout_A.pdf`:
  - 10 cm: "My friend is trapped in the clinic.";
  - 15 cm: "Please also search the workshop.".
- [ ] `~/perception_logs/2026-11-23_prep/qr_layout_B.pdf`:
  - 15 cm: "Another survivor is in the market.";
  - 10 cm: "Someone is hurt in the cleaning room.".
- [ ] At least 12 survivor prints: 8 for walls (some small enough to hang low on a 0.35 m wall), 4 for the people stops.

These texts match the layouts in 4.1. If you change a layout's scenes, regenerate the sheets so the texts name scenes that are in it:

```bash
python3 src/perception/lite3_perception/tools/make_qr_sheet.py -o qr.pdf --qr 10 "<text>" --qr 15 "<text>"
```

Every text must be a sentence of at least 3 words that names a scene. Shorter texts that name no scene, like the stray "J", are never submitted.

**Bring:**
- masking tape (cell centres, the start pose, people-stop marks), a tape measure, a marker;
- props for all five scenes, the five object labels and the five hazard signs:
  - scenes: kitchen, market, workshop, clinic, cleaning_room;
  - objects: medical_kit, hand_tools, food, water, utensils;
  - hazards: high_voltage, radioactive, chemical, biological, flammable;
- a phone for the stopwatch and photos, and ideally a second phone to film each walk from above or the side, which helps the annotation;
- the workstation (pc-g9-A, on RI_network), with the items below done.

**Ask Luke** (by message, before Monday):
- [ ] **Extra topics.** Does he still want `/leg_odom2`, `/livox/imu` and `/joint_states` recorded? Does his ToF node run (`/mission_nav/tof`)? Does he want front depth, at 5 Hz through the throttle? Default if no answer: the three extra topics, no ToF, no depth.
- [ ] **SLAM failure.** FAST-LIO (in `lite3_launcher`) diverged at 76.6 s in walk A, and SLAM followed. Does he know a cause or a setting? Should walking be slower, or turns gentler?
- [ ] **Mission start.** Tell him you want a mission start signal from mission_nav when the robot is switched to autonomous mode, so perception can start its run clock. This is a contract change, so you agree it together.

**Workstation** (this needs the push from 1.1):
- [ ] Git and build: section 2.
- [ ] Copy the Gemini key from the dev machine. Never print it, paste it into a chat, or commit it:

  ```bash
  # on the dev machine
  scp ~/.config/lite3/cloud_vlm.env <workstation>:~/.config/lite3/cloud_vlm.env
  # on the workstation
  chmod 600 ~/.config/lite3/cloud_vlm.env
  ```

  Do the same for the NUC if you want to run block 7 there.
- [ ] Copy walk A (2026-11-20), 2.5 GB, from the dev machine into the workstation's `~/hegotthatdawginhim/bags/`, for block 2:

  ```bash
  rsync -a --info=progress2 ~/hegotthatdawginhim/bags/walk_cells_A_2026-11-20 <workstation>:~/hegotthatdawginhim/bags/
  ```

**NUC:**
- [ ] Git and build: section 2.
- [ ] Disk. Walk A recorded at about 13 MB/s, so a 10-minute walk is about 8 GB, and two walks about 16 GB. You want at least 20 GB free:

  ```bash
  df -h ~ && du -sh ~/bags/* | sort -h
  ```

  Delete old bags only once you have checked that the dev machine has a full copy of each (`du -sh` on both sides).

---

## 2. Git and build (workstation and NUC; the same on each)

```bash
cd ~/hegotthatdawginhim
git status --short          # untracked logs (??) are fine
```

If any tracked file shows as modified (` M`), stop and send me the list. Do not discard anything.

```bash
git fetch --prune origin
git checkout perception/p6-reporter
git pull --ff-only
git rev-parse --short HEAD          # must be <COMMIT>
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to lite3_perception
source install/setup.bash
```

**Pass:** the build ends with `Summary: N packages finished` and no failed packages.

**Python package check.** The perception code is built and tested against Ubuntu's own Python packages: NumPy 1.21.5, SciPy 1.8 and OpenCV 4.5.4, the same as on the NUC. The workstation also has newer packages installed system-wide with pip in `/usr/local`, by someone else, probably for another stack: NumPy 2.2.6 and OpenCV 5.0.0. Python prefers those, and they break the perception code. SciPy fails at import (`_ARRAY_API not found`), and `lidar_fusion_node` dies on OpenCV 5 (`no attribute 'undistortPointsIter'`). Do not uninstall them. The `lite3` terminal function below puts Ubuntu's package folder `/usr/lib/python3/dist-packages` on `PYTHONPATH` whenever `/usr/local` holds a NumPy or OpenCV. Python then finds Ubuntu's versions first, the launched nodes inherit the setting, and nothing system-wide changes. On a machine without those packages, such as the NUC, that part changes nothing. After opening a terminal with it, check:

```bash
python3 -c "import numpy, scipy.sparse, cv2, openvino, zxingcpp; print(numpy.__version__, cv2.__version__, cv2.__file__)"
# must print: 1.21.5 4.5.4 /usr/lib/python3/dist-packages/cv2...
```

If you made `~/lite3_numpy121` for the earlier fix, delete it: `rm -rf ~/lite3_numpy121`.

Do the same check on the NUC. If `~/.bashrc` sources an `install/setup.bash` outside `~/hegotthatdawginhim` (`grep install/setup ~/.bashrc`), remove that line: an old overlay in `~/install` can quietly supply stale packages.

On Monday, run `git pull --ff-only` again in case I pushed a fix. If the hash changes, tell me.

Nothing gets committed on the workstation or the NUC. I commit the results from the dev machine (section 8).

**Every terminal** on the workstation or the NUC starts with `lite3`, a shell function you add once to `~/.bashrc` on each machine. It sets the domain, sources ROS and the workspace, and on the workstation puts Ubuntu's packages ahead of `/usr/local`. It runs only when you type it, so other people using the same account keep their own setup. Do not put the line itself in `~/.bashrc`: every shell on the account would then prefer Ubuntu's NumPy and OpenCV, and could break whoever needs the `/usr/local` ones.

First look at what `~/.bashrc` already does. If it sources `~/install/setup.bash` or sets another `ROS_DOMAIN_ID`, ask Luke before changing those lines, since they may be his:

```bash
grep -n "install/setup\|ROS_DOMAIN_ID\|PYTHONPATH\|lite3()" ~/.bashrc
```

Then add the function, once per machine (skip this if the grep already shows `lite3()`):

```bash
cat >> ~/.bashrc <<'BASHRC'

# lite3 perception terminal: workspace, domain 9, Ubuntu's NumPy/OpenCV ahead of /usr/local
lite3() {
  export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash && { ls -d /usr/local/lib/python3.10/dist-packages/{numpy,cv2} >/dev/null 2>&1 && export PYTHONPATH=$PYTHONPATH:/usr/lib/python3/dist-packages; true; }
}
BASHRC
```

Open a new terminal, type `lite3`, and run the package check above. In this guide, "the usual line" means `lite3`. Without the function, paste its body instead. The `PYTHONPATH` part must come after `source install/setup.bash`, so that the workspace and ROS paths stay ahead of the system folder.

---

## 3. NET block 1 (workstation on RI_network; no robot)

```bash
OUT=~/perception_logs/2026-11-23_NET && mkdir -p $OUT
git rev-parse --short HEAD | tee $OUT/commit.txt
curl -s -m 5 http://192.168.10.141:8001/health | tee $OUT/scoring_health.txt; echo
curl -s -m 5 http://192.168.10.141:8000/health | tee $OUT/course_vlm_health.txt; echo
```

If a `curl` prints nothing, the workstation is not on RI_network, or the server is down. Fix that first.

### 3.1 S6: scoring server in practice mode (P5; first, deadline 26 Nov)

This sends real practice submissions with `group09_80ob`. It ends by re-sending the correct M01 example.

```bash
OUT=~/perception_logs/2026-11-23_NET && mkdir -p $OUT
python3 src/perception/lite3_perception/tools/score_check.py --practice --out $OUT/P5_S6
```

**Pass:** the summary at the end shows:
- `/health` returned 200;
- the five booklet examples were accepted, with every true/false field true;
- the invalid `scene_type` was rejected;
- `pos x+0.4` came back pos true and `pos x+0.6` pos false;
- the final M01 restore was accepted.

Whatever the result, keep `$OUT/P5_S6`. The raw exchanges fix the response parser.

### 3.2 V3 on walk A: both real backends (P4)

The cloud runs cost about US$0.012.

```bash
OUT=~/perception_logs/2026-11-23_NET && mkdir -p $OUT
. ~/.config/lite3/cloud_vlm.env
T=docs/perception/truth/walk_cells_A_2026-11-20/truth.yaml; B=bags/walk_cells_A_2026-11-20
python3 src/perception/lite3_perception/tools/vlm_eval.py $B --truth $T --backend course --layout grid --repeat 2 --out $OUT/P4_V3/course_A 2>&1 | tee $OUT/P4_V3_course_A.txt
python3 src/perception/lite3_perception/tools/vlm_eval.py $B --truth $T --backend cloud --model gemini-3.1-flash-lite --price-in 0.25 --price-out 1.50 --layout grid --repeat 2 --out $OUT/P4_V3/cloud_A 2>&1 | tee $OUT/P4_V3_cloud_A.txt
python3 src/perception/lite3_perception/tools/vlm_eval.py $B --truth $T --backend course --layout per_camera --out $OUT/P4_V3/course_A_percam 2>&1 | tee $OUT/P4_V3_course_A_percam.txt
```

The third line tries the per-camera layout on the course server. It has never been compared there.

**Record:** each run's `summary.txt`. **Pass** (part of V3): valid JSON on at least 95% of queries per backend, and latency printed. Accuracy is judged on walk B (block 7).

### 3.3 R6 on walk A: mission replay with both live backends (P6)

About 3 minutes, about US$0.003. Watch in RViz on the workstation, frame `arena`: `/reports/markers` and `/perception/debug/cell_map`.

```bash
OUT=~/perception_logs/2026-11-23_NET && mkdir -p $OUT
. ~/.config/lite3/cloud_vlm.env && [ -n "$CLOUD_VLM_API_KEY" ] && echo key set   # must print: key set
git rev-parse --short HEAD | tee -a $OUT/commit.txt
cd src/perception/lite3_perception
LITE3_VLM_MODE=live LITE3_BAG_WALK_CELLS=$HOME/hegotthatdawginhim/bags/walk_cells_A_2026-11-20 \
  LITE3_TRUTH=$HOME/hegotthatdawginhim/docs/perception/truth/walk_cells_A_2026-11-20/truth.yaml \
  LITE3_REPLAY_CACHE=$OUT/P6_R6_A/run \
  python3 -m pytest -s -q test/test_bag_mission.py 2>&1 | tee $OUT/P6_R6_A.txt
cd ~/hegotthatdawginhim
```

This is a development run, since walk A is not the gate bag. The replay stops at 76.6 s, where SLAM fails in walk A, so pytest reports two expected failures: "M04 never submitted", because the mission QR code first decodes at about 85.5 s, and "0/1 scene cells resolved", because walk A passes the market cell only once. Expected: M05 (0, 1) market, provisional, and no wrong submission. In `$OUT/P6_R6_A/run.mission.log`, check: no traceback; `scene_query started (live): course on, cloud on`; `cloud: ok` in the stats lines. Note any wrong submission and when it appeared.

---

## 4. Robot bring-up and checks (NUC)

### 4.1 Layout plans (draw both on paper first, photograph the drawings)

Each layout needs every item below. **Bold** items are new since walk A and test reporter logic built on 21 Nov.

| # | Item | Why |
|---|---|---|
| 1 | All five scenes, one per cell, in different cells in A and B; at least one empty `none` cell | P4 accuracy, R5 |
| 2 | Every object and hazard label at least once over the two layouts, in scene cells | V3 objects and hazards |
| 3 | M01: a `medical_kit` in a scene cell. M02: a `high_voltage` sign in a scene cell | R5 tasks |
| 4 | M03: a survivor print in the kitchen. M04: the kitchen's QR code on its side wall. M05: the scene the kitchen's QR names has a survivor print | R5 tasks |
| 5 | The second QR code on a side wall of another cell with a survivor (texts as printed). One code 10 cm, one 15 cm, at about the height of the prints | Q3, M04 |
| 6 | At least 6 prints on walls over at least 4 cells: some low on 0.35 m walls, some on taller panels, some on walls between two cells | H2, the margin bias |
| 7 | **One print low (about 0.2 m) on a wall the robot passes within 0.5 m** | The blind-zone fallback (lidar cannot see it) |
| 8 | One scene cell with its centre blocked by props, so the robot cannot get within 0.25 m of it | R5 closest-approach query |
| 9 | **A scene cell next to a `none` cell across a low wall**, with the scene's props visible from the `none` cell | The low-wall leak (two-query rule, open-view check) |
| 10 | **Two neighbouring cells with no wall between them**, one a scene | The open-view check's open-boundary fix |
| 11 | **A scene cell with no survivor whose wall view shows a neighbour's print** | False person votes |
| 12 | Stairs, a terrain cell and a curtain, where the arena has them (they stay put between layouts) | Hints, `mission_state` injection, curtain lidar points |
| 13 | Two people stops: a spot with a low outer wall in view; prints at 0.5, 1, 2 and 3 m from the robot's taped standing spot (measure from the spot to each print) | H3 |

The QR texts as printed assume:
- **A:** kitchen QR (10 cm) names the clinic, so the clinic has a survivor; the second QR (15 cm) goes in the clinic and names the workshop.
- **B:** kitchen QR (15 cm) names the market, so the market has a survivor; the second QR (10 cm) goes in the market and names the cleaning room.

Between A and B, move every scene, object, sign, print and QR code to a different cell.

If the practice arena has a stray code (such as "J") on a wall, leave it. Add it to `items.csv` as a `qr` row with its text and note `stray`.

### 4.2 Bring-up

**Robot on the start cell (0, 0), facing +x, standing.** From here until 20 s into the recording, do not move it. The SLAM origin and the arena frame both come from this pose. In walk A the arena was latched 1 m off, because the robot moved early.

Log folder and layout letter, once, in any NUC terminal. The layout is kept in a file, so every terminal opened later reads the same letter:

```bash
LOG=~/perception_logs/2026-11-23_session && mkdir -p $LOG ~/bags && echo A > $LOG/layout
```

Every NUC command block below starts with a line that reads it back and prints `layout A` (or `B`). If it prints an error instead, run the line above first.

1. **Side-camera devices**, immediately before step 3:

   ```bash
   LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
   ls -l /dev/camera1 /dev/camera2 | tee $LOG/camera_nodes_$L.txt
   for c in 1 2; do python3 -c "import os; os.close(os.open('/dev/camera$c', os.O_RDWR)); print('camera$c opens read-write')"; done
   ```

   **Pass:** both are `crw-rw-rw-` and both print `opens read-write`.

   If one is `c---------`, turn off the whole robot, not just the NUC, and wait. Turn the robot on, wait, then turn the NUC on, and check again (`notes/2026-11-17_side_camera_integration.md` section 2).
2. **T1, navigation** (publishes `/tf`):

   ```bash
   LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
   ros2 launch lite3_launcher lite3.launch.py slam:=True 2>&1 | tee $LOG/lite3_launcher_$L.log
   ```

3. **T2, side cameras, C-rgb8 (colour).** Make the config once:

   ```bash
   LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
   sed 's/output_encoding: yuv422_yuy2/output_encoding: rgb8/' $(ros2 pkg prefix lite3_perception)/share/lite3_perception/config/side_cameras.yaml > $LOG/side_cameras_rgb8.yaml
   ros2 launch lite3_perception side_cameras.launch.py config:=$LOG/side_cameras_rgb8.yaml 2>&1 | tee $LOG/side_cameras_$L.log
   ```

   Look for: `static_frames: 4 transforms ... measured: left, right`, and no `Unable to open camera calibration file`.
4. **T3, arena frame**, 20 s after T1, with the robot still untouched:

   ```bash
   LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
   python3 src/perception/lite3_perception/tools/arena_frame.py --base-height 0.34 2>&1 | tee $LOG/arena_frame_$L.log
   ```

   Look for: `published map -> arena`. Keep it running.
5. **T4, side-image throttle**, 10 Hz into the bag. Keep it running:

   ```bash
   LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
   python3 src/perception/lite3_perception/tools/bag_throttle.py /cam_left/image_raw/compressed /cam_right/image_raw/compressed --rate 10 2>&1 | tee $LOG/throttle_$L.log
   ```

### 4.3 Check before recording (T5; perception runs only for this, then stops)

```bash
LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
. ~/.config/lite3/cloud_vlm.env     # if the key is on the NUC; otherwise use vlm_mode:=disabled
ros2 launch lite3_perception perception.launch.py dry_run:=true vlm_mode:=live > $LOG/perception_check_$L.log 2>&1 &
sleep 40
python3 src/perception/lite3_perception/tools/topic_rate.py /perception/located /tf /map /bag/cam_left/image_raw/compressed /bag/cam_right/image_raw/compressed /camera/color/image_raw/compressed /livox/points /imu/data --duration 10 2>&1 | tee $LOG/check_rates_$L.txt
python3 src/perception/lite3_perception/tools/proc_monitor.py detector_node qr_reader_node lidar_fusion_node reporter_node scene_query_node scoring_client_node v4l2_camera_node laser_mapping --duration 60 2>&1 | tee $LOG/cpu_perception_$L.txt
grep -E 'lidar_fusion:|scene_query:|reporter:' $LOG/perception_check_$L.log | tail -n 8 | tee -a $LOG/check_rates_$L.txt
kill %1; wait
ros2 topic list -t > $LOG/topic_list_$L.txt
python3 src/perception/lite3_perception/tools/topic_rate.py /leg_odom /leg_odom2 /livox/imu /joint_states /fastlio/odometry --duration 5 2>&1 | tee -a $LOG/check_rates_$L.txt
```

**Look for:**
- `/perception/located` at about 16 Hz;
- `/tf` at about 60 Hz;
- `/map` publishing;
- both `/bag/...` side topics at about 10 Hz;
- the front camera and `/livox/points` publishing;
- a `lidar_fusion:` line with `no_arena_tf 0` and `no_camera_info 0`.

If any of these fails, stop and fix it before recording; the bag would be unusable. The CPU table, and a `scene_query:` stats line if the robot queried its start cell, are bonus facts (spec 16) from the NUC.

---

## 5. Each walk (A, then B)

### 5.1 Ground truth during setup (helper, on any computer)

Fill these in `docs/perception/truth/walk_cells_<L>_2026-11-23/`, in a spreadsheet saved as CSV. Same columns as walk A (`../walk_cells_A_2026-11-20/README.md`):
- `items.csv`: every print, QR code (with its exact text and size), scene, object, hazard sign, obstacle, stairs, terrain, curtain, and the area where people stand. Give each print's wall and `height_m`, and each print's `x_m, y_m` if you can measure it.
- `tasks.csv`: the expected answer for M01-M05 in this layout. This is what R5 checks.
- `stops.csv`: filled during the walk from the stopwatch (5.3), to about 5 s.

Use these columns as walk A did:
- **`in_view`, with distances at the people stops:** for example `p7@front:0.5; p8@left:2.0`. Walk A had none, so H3 could not be judged.
- **`mission_state`:** set it on stairs, terrain and curtain crossings (`ON_STAIRS`, `ON_TERRAIN`, `PUSHING_CURTAIN`).

Photograph each cell from above or from its entrance, and every print and QR code in place.

### 5.2 Record (T5)

```bash
LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
top -b -d 5 > $LOG/top_walk_$L.txt &
EXTRA="/leg_odom2 /livox/imu /joint_states"        # per Luke's answer
ros2 bag record -o ~/bags/walk_cells_${L}_2026-11-23 \
  /camera/color/image_raw/compressed /camera/color/camera_info \
  /bag/cam_left/image_raw/compressed /cam_left/camera_info \
  /bag/cam_right/image_raw/compressed /cam_right/camera_info \
  /livox/points /tf /tf_static /imu/data /map /fastlio/odometry /leg_odom $EXTRA
```

The helper starts the stopwatch when `ros2 bag record` prints `Recording...`.

**T6, SLAM watch**, on the NUC or the workstation. The helper glances at it during the walk:

```bash
LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
ros2 run tf2_ros tf2_echo arena base_link 2>&1 | tee $LOG/slam_watch_$L.txt
```

**SLAM failure rule:** the robot's translation must stay inside the arena and change smoothly. If it jumps by more than about 0.5 m between prints while the robot walks slowly, or runs off (walk A went to -17 m and then thousands), SLAM has failed:
1. note the stopwatch time;
2. finish the current item, stand still, and stop the recording;
3. stop T4, T3 and T1;
4. put the robot back on the start pose, restart from 4.2 step 2, and record again as `walk_cells_${L}2_2026-11-23`.

Do not keep walking on a failed SLAM: everything after the failure is unusable.

Walk slowly (well under 0.5 m/s) and turn gently. Whether this prevents the FAST-LIO divergence is unknown, but it cannot hurt.

### 5.3 The walk (about 10 minutes, in this order)

The helper writes the start and end times of each item into `stops.csv`, using the `kind` values in brackets.

1. **Start (`start`):** 20 s still on the start pose.
2. **Overlay stops (`overlay`):** 3 stops of 10 s each, with walls and props with clear edges 1-3 m away on the front and both sides. Walk A had none, so the P2 H1 overlay review is still open.
3. **Survivor stops (`survivor`):** for each cell with prints, 5 s still near the centre, turned so the prints are in view. Note which camera sees which print.
4. **QR stops (`qr`), in each of the two QR cells:**
   1. at the centre, with the code's wall on the robot's left, 5 s;
   2. turn on the spot until it is on the right, 5 s;
   3. move about 0.4 m off centre along the wall, and repeat both sides.

   Note the camera, `size_cm` and `offset_m` (0 or 0.4) for each stop.
5. **Scene cells (`scene_pass`):** walk through every scene cell as close to its centre as the props allow, at normal speed, without stopping. Include the blocked-centre cell, which is passed at its closest approach.
6. **Second pass:** walk through at least two scene cells again from a different direction, including the cell next to the low wall (item 9 in 4.1). This gives some cells two queries, which the reporter needs to confirm a scene.
7. **People stops (`people`):** 60 s still at each of the two spots, with one or two people standing behind the low wall 1-8 m away. Note the cameras that see them, and each print in view with its measured distance.
8. **Features:** cross the terrain cell slowly (`terrain`), and the stairs if it is safe with the remote (`stairs`); otherwise approach to the first step and back off (no `mission_state`). Approach the curtain from one side and then the other (`curtain`). Put the `mission_state` only on rows where the robot is actually on the feature.
9. **The rest (`walk`):** about a minute of normal walking through the remaining cells, passing near each centre, like a real run.
10. Stand still for 5 s, then stop the recording (Ctrl-C in T5), and stop `top` (`kill %1`).

### 5.4 After each walk

Stop T6, T4, T3, T2 and T1. Then:

```bash
LOG=~/perception_logs/2026-11-23_session; L=$(cat $LOG/layout) && echo "layout $L"
ros2 bag info ~/bags/walk_cells_${L}_2026-11-23 | tee $LOG/bag_info_$L.txt
df -h ~ | tee -a $LOG/bag_info_$L.txt
```

**Check:** the duration is about the length of the walk, and every recorded topic has messages. The side topics should have about 10 x the duration.

After walk A, copy it off the NUC before walk B if `df` shows less than 1.5 x walk A's size free. Copying is useful anyway, as a second copy:

```bash
# on the workstation (or the dev machine), over RI_network
rsync -a --info=progress2 <nuc>:~/bags/walk_cells_A_2026-11-23 ~/hegotthatdawginhim/bags/
```

Then set up layout B (4.1, 5.1), put the robot back on the start pose, switch the layout letter to B (`echo B > ~/perception_logs/2026-11-23_session/layout`), and repeat from 4.2 step 1. Open new terminals for T1-T6, or check that the first line of each block prints `layout B`. SLAM and the arena frame restart from the start pose, so each bag stands on its own.

---

## 6. If something goes wrong

| Problem | Do |
|---|---|
| A side device is `c---------`, or `Permission denied` at launch | Full robot power cycle (4.2 step 1). Save `ls -l` output first |
| `/bag/cam_*` missing or slow in the check | Check T4 runs and `/cam_*/image_raw/compressed` publish (`topic_rate.py`); if the compressed side topics do not publish at all, record the raw side topics on the NUC instead and tell me |
| `no_arena_tf` > 0 | T3 not running or started before `/tf` existed: restart T3 (robot still on the start pose) |
| SLAM fails mid-walk | The rule in 5.2. Walk again; note the failure time |
| NUC stalls (topics stop, laggy terminal) | Note the time; `top_walk_<L>.txt` shows the cause. Walk A's stalls came after the SLAM failure |
| Disk fills | Stop recording; copy the bag off; delete only bags with a checked copy |
| `numpy.core.multiarray failed to import`, `_ARRAY_API not found`, or `cv2` has `no attribute` | A `/usr/local` NumPy or OpenCV is shadowing Ubuntu's: open a new terminal with the usual line, then run the package check in section 2 |
| Course server down | Run S6 and the cloud parts; course V3 later on RI_network (24-26 Nov) |

---

## 7. NET block 2: walk B (end of the day; NUC or workstation on RI_network)

Run on the NUC, where the bag is, or on the workstation after copying walk B there. These give V3's accuracy on held-out data, the VLM cache for R5, and R6. Start each terminal with the usual line (section 2), then:

```bash
OUT=~/perception_logs/2026-11-23_NET && mkdir -p $OUT
git rev-parse --short HEAD | tee -a $OUT/commit.txt
```

### 7.1 Truth for walk B (and A)

Copy the CSVs to that machine if they were filled in elsewhere. Then:

```bash
OUT=~/perception_logs/2026-11-23_NET && mkdir -p $OUT
python3 src/perception/lite3_perception/tools/truth_from_csv.py docs/perception/truth/walk_cells_B_2026-11-23 \
  --bag ~/bags/walk_cells_B_2026-11-23 --layout B --base-height 0.34 2>&1 | tee $OUT/truth_B.txt
```

If SLAM failed in the walk, add `--pose-valid 0 <failure s>`.

**Pass:** it writes `truth.yaml` without errors. The "soft problems" list may contain small position mismatches, which are fine. If it stops on a validation error, the message names the row: fix the CSV and run it again. If that takes more than 10 minutes, skip to 8 and run block 7 on 24 Nov instead. Do the same for walk A with `--layout A` if there is time.

### 7.2 V3 on walk B (P4 gate data and the R5 cache)

```bash
OUT=~/perception_logs/2026-11-23_NET && mkdir -p $OUT
. ~/.config/lite3/cloud_vlm.env
T=docs/perception/truth/walk_cells_B_2026-11-23/truth.yaml; B=~/bags/walk_cells_B_2026-11-23
python3 src/perception/lite3_perception/tools/vlm_eval.py $B --truth $T --backend course --layout grid --repeat 2 --out $OUT/P4_V3/course_B 2>&1 | tee $OUT/P4_V3_course_B.txt
python3 src/perception/lite3_perception/tools/vlm_eval.py $B --truth $T --backend cloud --model gemini-3.1-flash-lite --price-in 0.25 --price-out 1.50 --layout grid --repeat 2 --out $OUT/P4_V3/cloud_B 2>&1 | tee $OUT/P4_V3_cloud_B.txt
```

The cloud run costs about US$0.03 for 30 stops.

**Pass (V3):**
- valid JSON on at least 95% of queries per backend;
- latency median and p95 printed (at least 10 queries each);
- scene, object and hazard accuracy printed per backend.

Do not look at walk B results to change anything. It is held out.

### 7.3 R6 on walk B (P6)

As 3.3, with walk B's bag and truth, and `LITE3_REPLAY_CACHE=$OUT/P6_R6_B/run`. Keep the first three lines (`OUT`, the key, the commit). Watch RViz.

**Pass:** you review the display and the printed submissions, and record and explain any wrong submission (the time, and what it said).

---

## 8. Wrap up and report back

Copy to the dev machine:

| What | From | To (dev machine) |
|---|---|---|
| `walk_cells_A_2026-11-23`, `walk_cells_B_2026-11-23` (and any `..2` retakes) | NUC `~/bags/` | `~/hegotthatdawginhim/bags/` |
| `~/perception_logs/2026-11-23_session/` | NUC | `docs/perception/logs/2026-11-23_session/nuc/` |
| `~/perception_logs/2026-11-23_NET/` | workstation and NUC | `docs/perception/logs/2026-11-23_NET/` |
| The CSVs (and `truth.yaml` if made) | workstation or NUC | `docs/perception/truth/walk_cells_{A,B}_2026-11-23/` |
| Photos, layout drawings, phone videos | phones | `bags/refs/2026-11-23/` (not committed) |
| `~/perception_logs/vlm_spend.jsonl` (cloud spend ledger) | workstation and NUC | Send me the totals, or the files |

```bash
rsync -a --info=progress2 <nuc>:~/bags/walk_cells_B_2026-11-23 ~/hegotthatdawginhim/bags/
rsync -a <nuc>:~/perception_logs/2026-11-23_session/ ~/hegotthatdawginhim/docs/perception/logs/2026-11-23_session/nuc/
rsync -a <workstation>:~/perception_logs/2026-11-23_NET/ ~/hegotthatdawginhim/docs/perception/logs/2026-11-23_NET/
```

**Git:** commit nothing on the NUC or the workstation. On the dev machine, tell me the files are in place. I then check the bags and the truth files, and commit the CSVs, the truth files and the logs on `perception/p6-reporter`, with the history entries. Bags and photos stay out of git.

**Tell me:**
- the commit hash each machine ran (`commit.txt`);
- anything that differed from this guide: retakes, a SLAM failure time, skipped items, Luke's answers;
- the S6 summary, if you want me to look before the files arrive.

Then I run on the bags:
- P2: G3, H2 and H3 on walk B, and the H1 overlays for your review;
- P3: Q3;
- P6: R5 on walk B with the V3 cache;
- tuning on walk A;
- the deadline flush with a short `run_deadline_s`.

I report each result against its gate.
