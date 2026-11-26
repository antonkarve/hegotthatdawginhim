# Recording the overlay bag for side-camera extrinsics

Use this after any change to a side-camera mount: new brackets, a camera moved or re-tightened, or a camera swapped. It produces one bag, `p2_overlay_<date>`, from which `tools/overlay.py --fit` fits each side camera's mount rotation (`config/calibration/extrinsics.yaml`). The method is the one used for `p2_overlay_2026-11-20` (history, 2026-11-20, "Mount fit added to tools/overlay.py").

The fit aligns lidar depth edges with image edges on frames where the robot stands still. It needs:

- the robot completely still for each frame used;
- scenes with sharp edges that both the lidar and the camera see;
- a starting mount within a few degrees of the truth (it is a local search in 2 deg steps);
- xyz from the tape: translation is barely constrained at 1-3 m, so the fit keeps it.

**Safety:** the robot is moved only with the remote, by the operator. Nothing in this guide commands motion from a terminal.

## 1. Before the session

### 1.1 Mount the cameras

- Fix both cameras rigidly. The mounts used for walks A and B (23 Nov) moved during the walks, so their fits disagree with each other by up to 10 deg. A mount that moves makes this whole procedure worthless.
- Plug the side cameras into the same USB ports as before: port 1 is left (`/dev/camera1`), port 3 is right (`/dev/camera2`) (`config/side_cameras.yaml`).
- Mount each camera image-up. A camera mounted upside down (as the left one was on 17 Nov) is 180 deg away in roll, which the fit cannot find on its own; if that happens, set roll to 180 deg in the starting guess (step 5.1).
- Do not touch the lens focus. If a lens was refocused or replaced, re-record the checkerboard bag for that camera first (`PLAN_P2_PERCEPTION.md`, A.4), because the fit uses `cam_<side>.yaml`.

### 1.2 Measure the new mounts

Write these in a `notes.md` for the session, with photos of each camera from the side and the front, tape visible:

- **xyz** of each lens centre relative to the Livox centre (middle of the round body, at the height of the middle of its window band), as on 2026-11-19. Then convert to `base_link`: the Livox is at [0.187, 0, 0.125] m in `base_link` (robot `/tf_static`). Example from 2026-11-19: 22.5 cm behind, 9 cm off the midplane, 4.5 cm below the Livox centre gives [-0.038, +-0.090, 0.080].
- **Pitch** of each lens, with a phone inclinometer held against the camera body, robot standing on flat floor. Positive pitch is lens down (REP 103).
- **Yaw:** whether the lens points straight out sideways (about +90 deg left, -90 deg right), or turned forward or back, by eye or protractor.

### 1.3 Pick the place and four poses

Use the arena or any room with walls and props. Choose 4 standing poses, ideally turned 45-90 deg from each other, so that each side camera sees a different scene at each pose. At every pose, each side camera should see:

- objects with sharp vertical and horizontal edges, 1-3 m away: box corners, posts, door frames, table edges, stair steps;
- edges at **different depths**, such as a box in front of a wall. A depth edge is what the lidar sees; a flat wall gives the fit nothing;
- edges **low enough for the lidar to see them**. In walk B the lidar saw only the top band of the side walls, so that fit rested on one edge. Props on the floor 1-2 m away are better than a distant wall top;
- no curtains, cloth or plants (the curtain frames of the 20 Nov bag scored about 0.01 and had to be left out), no glass or mirrors, and nobody walking through the view;
- even light, with no camera looking into a window or a lamp.

Putting two or three boxes at 1-2 m on each side of each pose is the quickest way to meet this. The front camera is recorded too (for checks), but the poses are chosen for the side cameras.

### 1.4 What to bring

Remote, tape measure, phone with an inclinometer app and a stopwatch, laptop with ssh to the NUC, the props, `notes.md`.

## 2. Bring up the cameras (NUC)

Robot powered on, standing, robot drivers running as after a normal start (the Livox and Orbbec publish on their own). Do **not** start navigation (`rr up`) or perception: neither is needed, and both use CPU.

Terminal 1:

```bash
cd ~/hegotthatdawginhim && export ROS_DOMAIN_ID=9 && source /opt/ros/humble/setup.bash && source install/setup.bash
git log --oneline -1 | tee ~/overlay_commit.txt
df -h ~                                    # need at least 5 GB free
for c in 1 2; do python3 -c "import os; os.close(os.open('/dev/camera$c', os.O_RDWR))" && echo "/dev/camera$c OK"; done
ros2 launch lite3_perception side_cameras.launch.py
```

If a `/dev/cameraN` line fails, power-cycle the whole robot (robot first, wait 1 min, then the NUC) and start again (note `2026-11-17_side_camera_integration.md`).

Terminal 2, all checks must pass before recording:

```bash
cd ~/hegotthatdawginhim && export ROS_DOMAIN_ID=9 && source /opt/ros/humble/setup.bash && source install/setup.bash

# 1. every topic of the bag is publishing (expect about 60 Hz side, 30 Hz front, 10 Hz lidar)
python3 src/perception/lite3_perception/tools/topic_rate.py \
  /cam_left/image_raw/compressed /cam_right/image_raw/compressed \
  /camera/color/image_raw/compressed /livox/points --duration 10

# 2. /tf_static has the robot's frames (Livox and Orbbec)
timeout 5 ros2 topic echo --once /tf_static | grep -E "frame_id|child_frame_id"

# 3. left is left: cover the left lens, its value drops and the right one does not; then the right. Ctrl-C.
python3 src/perception/lite3_perception/tools/side_check.py
```

If check 3 shows the sides swapped, the USB plugs are swapped: swap them back (step 1.1) and restart terminal 1. Do not fix it in software.

## 3. Record

### 3.1 Fixed schedule

The same schedule every time, so the fit times are always the same. Each pose is 20 s still, then 10 s to move to the next pose:

| Bag time (s) | Robot | Fit frames (s) |
|---|---|---|
| 0-20 | pose 1, still | 5, 12 |
| 20-30 | move to pose 2 with the remote | |
| 30-50 | pose 2, still | 35, 42 |
| 50-60 | move to pose 3 | |
| 60-80 | pose 3, still | 65, 72 |
| 80-90 | move to pose 4 | |
| 90-110 | pose 4, still | 95, 102 |
| 110-120 | still, then stop the recording | |

The fit frames are well inside each still slot, so a few seconds of stopwatch error do not matter. After moving, let the robot settle; if it is still swaying when its slot starts, note the actual time it became still.

### 3.2 Recording

Robot standing on pose 1, completely still, operator on the remote. Terminal 2, start the stopwatch when the command starts:

```bash
ros2 bag record -o ~/bags/p2_overlay_$(date +%F) \
  /camera/color/image_raw/compressed /camera/color/camera_info \
  /cam_left/image_raw/compressed /cam_left/camera_info \
  /cam_right/image_raw/compressed /cam_right/camera_info \
  /livox/points /tf_static
```

If a bag of that name already exists (a second attempt the same day), add `_2` to the name.

Follow the schedule, then stop with Ctrl-C at about 120 s. The bag is about 3 GB.

In `notes.md`, for each pose: what the left and right cameras see (for example "left: two boxes at 1.5 m, OSB wall at 3 m"), and any deviation from the schedule (late settle, someone walked through, the robot stepped).

## 4. Check the bag (NUC)

```bash
B=~/bags/p2_overlay_$(date +%F)
ros2 bag info $B | grep -E "Duration|Bag size|Count"
```

Pass:

- duration 110-130 s;
- all 8 topics present with non-zero counts;
- side image counts about 60 x duration each, front about 30 x duration, `/livox/points` about 10 x duration;
- `/tf_static` count at least 1.

If `/tf_static` is missing or a camera has far fewer messages than the other, fix the cause and record again now, while the robot and props are still in place.

Then stop terminal 1 (Ctrl-C) and copy the bag, the commit and the notes off the robot, from the machine that will run the fit (`R` as in the robot guide, for example `R=192.168.10.79`):

```bash
mkdir -p ~/bags
rsync -a --progress user@$R:~/bags/p2_overlay_<date> ~/bags/
rsync -a user@$R:~/overlay_commit.txt ~/bags/p2_overlay_<date>_commit.txt
```

## 5. Fit the mounts (workstation or dev machine)

From the workspace root, on a branch (`perception/<topic>`).

### 5.1 Starting guess

Edit `src/perception/lite3_perception/config/calibration/extrinsics.yaml`, for each camera:

- `xyz`: the tape values from step 1.2;
- `rpy_deg`: roll 0 (180 if upside down), the inclinometer pitch, yaw about +90 (left) or -90 (right), or what you measured.

### 5.2 Fit without writing

```bash
P=src/perception/lite3_perception
B=~/bags/p2_overlay_<date>
for S in left right; do
  python3 $P/tools/overlay.py $B --camera $S --calibration $P/config/calibration/cam_$S.yaml \
    --fit --times 5 12 35 42 65 72 95 102 --out ~/bags/overlay_fit_$S | tee ~/bags/overlay_fit_$S.txt
done
```

Accept a camera's fit only if:

- the single-frame fits agree within about 1.5 deg on each axis (roll is the least constrained; up to about 3 deg is acceptable for roll);
- the score rises from the starting guess (2026-11-20: 0.07 to 0.10-0.13);
- in `~/bags/overlay_fit_<side>/`, the fitted overlays put the depth edges on the box and post outlines, clearly better than the starting ones.

Drop frames with a score near 0.01, or that disagree with the rest (a pose with a poor scene, or the robot not still), with a reason in `notes.md`, and fit again. If the fit ends more than about 3 deg from the guess, put the fitted values in as the new guess and run again: a second run that lands on the same values shows the search did not stop at a local optimum.

### 5.3 Write and record

Run the same command with `--write` for each camera. It changes only that camera's lines and keeps the file's comments. Then:

- update the header comment of `extrinsics.yaml` (date, bag, frames used, tape date) and each camera's `source`;
- run `colcon test --packages-select lite3_perception` (`test_extrinsics.py` checks each lens points to its own side);
- log the fit in `HISTORY_PERCEPTION.md`: bag, the tape values, the starting guess, the fitted rpy, the score change, the single-frame spread and the frames dropped;
- commit, merge as usual, and update and rebuild the NUC (`BRINGUP_QUICK.md`, step 1).

Keep the bag and `notes.md` until the next mount change: they reproduce the file with one command.

## Troubleshooting

| Problem | Do |
|---|---|
| `/dev/cameraN` does not open read-write | Power-cycle the whole robot (robot first, wait 1 min, then the NUC); `lsusb` should list both side cameras |
| A compressed side topic is silent in check 1 | Look at terminal 1 for driver errors; restart it. The supervisor restarts a driver whose frames stop, so watch for repeated restarts |
| Left and right swapped in check 3 | Swap the USB plugs back; do not edit the devices in config |
| `overlay.py`: `no static TF from ... to ...` | The bag has no `/tf_static` from the robot: record again with the robot drivers running |
| `overlay.py`: `no frames with scans` | `/livox/points` missing or the `--times` lie outside the bag: check `ros2 bag info` |
| Single-frame fits scatter by several degrees | The robot was not still, or the scenes lack low depth edges: check the overlays, drop the bad frames, or re-record with better props |
| Fit lands far from the inclinometer pitch | Check the sign (positive pitch is lens down), the starting guess, and that the camera did not move between measuring and recording |

Images on the side topics are greyscale JPEGs (`yuv422_yuy2` output; history, 2026-11-20). `rqt_image_view` shows nothing for them; this is expected and does not affect the fit.
