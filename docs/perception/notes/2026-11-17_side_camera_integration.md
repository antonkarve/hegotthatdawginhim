# Side Camera Integration Update (DECXIN Global Shutter)

Date: 2026-11-17
Purpose: latest hardware and test findings for the left/right side cameras, for updating SPEC.md and implementing camera bringup. File placement is to be decided in the implementation session.

Recorded as received. Where it differs, `SPEC_PERCEPTION.md` section 5 wins; in particular images are stamped with the optical frames `cam_left_optical_frame` and `cam_right_optical_frame`, not `cam_left` and `cam_right`.

Status labels: **[verified]** = confirmed on the robot by testing; **[assumed]** = inferred, not tested; **[TBD]** = open item.

---

## 1. Hardware

- 2x DECXIN USB 3.0 5MP global shutter camera modules (OmniVision OG05B10 sensor). **[verified]**
- Standard UVC devices, kernel driver `uvcvideo`, USB ID `0bda:5883` (Realtek bridge), `bcdUSB 3.20`. **[verified]**
- Both cameras report the same serial number (`20000001`). Do not identify cameras by serial number. **[verified]**
- Plugged directly into the NUC's USB 3 ports (no hub): Bus 004, controller `0000:00:14.0`, ports 1 and 3, both at 5000M. The Orbbec Gemini 335 is on port 2 of the same bus. **[verified]**
- All three cameras share one 10 Gbps root hub. **[verified]**
- The cameras stay permanently plugged in; cables are to be secured against gait vibration.

## 2. Device access inside the ROS container

- ROS runs inside an LXC container (`group9`) on a Proxmox host on the NUC. The container has no `/dev/videoN` and no `/dev/bus/usb`. **[verified]**
- Course staff pass the cameras in as: **[verified]**

  | Device path | USB bus info | Physical port |
  |---|---|---|
  | `/dev/camera1` | `usb-0000:00:14.0-1` | Port 1 |
  | `/dev/camera2` | `usb-0000:00:14.0-3` | Port 3 |

- The mapping is tied to the physical USB port (PCI path), not to `videoN` numbers. Permissions are `crw-rw-rw-`. **[verified]**
- The mapping is applied at container start. Re-plugging a camera while the container is running leaves stale nodes ("Permission denied" or "Unable to detect what device"). Recovery requires a container restart by staff. **[verified]**
- A cold boot with the cameras plugged in brings both devices up correctly with no manual steps. **[verified]**
- **Update 2026-11-20:** rebooting the NUC alone did not always bring both up. Three times in a row, `/dev/camera2` came up as `c--------- 0 nobody nogroup 81, 2` (mode 000, 0 links), while `/dev/camera1` was `crw-rw-rw-`. `v4l2_camera` then logged `Failed opening device /dev/camera2: Permission denied (13)`. `lsusb` still listed both cameras, so the camera was detected by the host but its container node was dead. Likely cause (UNVERIFIED, staff can check on the host): the port 3 camera was not ready, or re-enumerated, when the container started. **[verified symptom]**
- **Recovery that worked (Anton, 2026-11-20):**
  1. Turn off the whole robot, not just the NUC, and wait a little.
  2. Turn the robot on and wait before turning on the NUC.
  3. Check with `ls -l /dev/camera1 /dev/camera2`: both must show `crw-rw-rw-` before the cameras are launched.

  How long the waits must be is not measured. **[verified once]**
- Implementation rules:
  - Always open `/dev/camera1` and `/dev/camera2` explicitly.
  - Never use `/dev/videoN`, `/dev/v4l/by-*`, or auto-discovery by scanning `/dev/video*` or `/sys/class/video4linux` (these refer to host names that do not exist in the container).

## 3. ROS 2 driver

- **Do not use `usb_cam`.** It checks the requested device against its own list built from `/dev/videoN` names, finds none in the container, and rejects `/dev/camera1` even though the device works. **[verified failure]**
- **Use `v4l2_camera`** (`ros-humble-v4l2-camera`). It opens the given path directly and publishes successfully. **[verified]**
- Add `v4l2_camera` as an exec dependency of the perception package so `rosdep install` pulls it in on a fresh container.

## 4. Camera modes

From `v4l2-ctl --list-formats-ext`, identical on both cameras. **[verified]**

| Format | Resolutions | Max fps |
|---|---|---|
| MJPG | 2592x1944, 2560x1440, 2048x1536, 1600x1200, 1920x1080, 1280x720, 960x540, 848x480, 640x480 | 60 at all sizes (also 50/30/25/20/15) |
| YUYV | 2592x1944 | 25 |
| YUYV | 2560x1440, 2048x1536, 1600x1200 | 30 |
| YUYV | 1920x1080 | 50 |
| YUYV | 1280x720 and below | 60 |

Measured performance:
- `v4l2-ctl` capture, MJPG 2592x1944 requesting 30 fps: about 28.7 fps on each camera. **[verified]**
- `v4l2_camera`, YUYV 1280x720, single camera: 33-47 Hz in `ros2 topic hz`, with gaps up to 0.435 s. **[verified]**
  - `ros2 topic hz` is unreliable for large image messages, so treat this as a lower bound. **[assumed]**
  - The default `rgb8` output triggers a CPU conversion from YUYV, a likely cause of jitter. **[assumed]**
- The installed `v4l2_camera` does not expose a frame-rate parameter (no `time_per_frame` in `ros2 param list`); the camera's default rate for the mode is used. **[verified]**
- Whether the installed `v4l2_camera` can decode MJPG is untested. **[TBD]**

## 5. Node parameters

Names verified from `ros2 param list` on the running node: `video_device`, `pixel_format`, `image_size`, `output_encoding`, `camera_frame_id`, `camera_info_url`, `auto_exposure`, `exposure_time_absolute`, `exposure_dynamic_framerate`, `gain`, `brightness`, `contrast`, `saturation`, `hue`, `gamma`, `sharpness`, `backlight_compensation`, `white_balance_automatic`, `white_balance_temperature`, `pan_absolute`, `tilt_absolute`, `zoom_absolute`.

Tested working command (single camera): **[verified]**
```
ros2 run v4l2_camera v4l2_camera_node --ros-args -r __ns:=/cam_left \
  -p video_device:=/dev/camera1 -p pixel_format:=YUYV \
  -p image_size:="[1280,720]" -p camera_frame_id:=cam_left
```

Exposure and gain:
- On startup the node resets `gain` to 16 and `auto_exposure` to 3 (auto), overriding values set earlier with `v4l2-ctl`. **[verified]** Exposure settings must therefore be node parameters in the params file.
- `auto_exposure`: 1 = manual, 3 = aperture priority (auto).
- `exposure_time_absolute`: units of 100 us, range 0-10000.
- Provisional manual values: `auto_exposure: 1`, `exposure_time_absolute: 100` (10 ms), `gain: 32`. **[TBD: validate under site lighting]**
- Keep `exposure_dynamic_framerate: 0`, so exposure cannot lower the frame rate.
- The node logs "Permission denied" for control 10092545 (`0x9A0001`). This is the "Camera Controls" class header, not a real control, and is harmless. **[verified]**

Output encoding:
- `rgb8` (default) costs CPU conversion on every frame.
- `yuv422_yuy2` avoids the conversion; downstream nodes would then convert only the frames they process.
- Decision pending CPU measurement with both cameras running. **[TBD]**

## 6. Naming, calibration and transforms

- Namespaces `/cam_left` and `/cam_right`; frame IDs `cam_left` and `cam_right`. Use left/right in all code, not camera1/camera2.
- Which physical side `/dev/camera1` (port 1) and `/dev/camera2` (port 3) are on is not yet confirmed. **[TBD]**
- Set `camera_info_url` per camera. The default URL is derived from the device name, `usb_camera:_usb_camera.yaml`, which is identical for both cameras, so both would load the same file. **[verified]**
- Keep calibration files in the repo, not in `~/.ros`, and reference them by package path. Calibration has not been done yet (checkerboard calibration with `camera_calibration`). **[TBD]**
- Static transforms `base_link -> cam_left` and `base_link -> cam_right` are required. Mounting poses are not yet measured. **[TBD]** These share the transform tree with SLAM and navigation, so coordinate placement (URDF vs launch-file static publishers) with the mission_nav owner.

## 7. Constraints

- NUC 13 Pro, i5-13420H, 6 GB RAM, which is shared with YOLO and the rest of the stack. Keep camera CPU and memory load low.
- Prefer compressed transport (`image_transport` compressed) for anything viewed off-robot over the network.
- Bandwidth: MJPG at any resolution, or YUYV up to 1280x720, on both side cameras fits comfortably alongside the Orbbec on the shared root hub. Full-resolution YUYV on both side cameras plus the Orbbec is tight. **[assumed: estimate from frame sizes]**

## 8. Open items

| Item | Blocks |
|---|---|
| Left/right assignment of port 1 and port 3 | Namespace/frame mapping in params |
| Mounting poses relative to `base_link` | Static transforms |
| `/cam_right` (`/dev/camera2`) tested with `v4l2_camera` | Final bringup confidence |
| Final resolution, `output_encoding` and achieved rate with both cameras running (measure CPU with `top`) | Params file values |
| Validated exposure and gain under site-like lighting | Params file values |
| MJPG support in installed `v4l2_camera` | Option to run above 1280x720 cheaply |
| Intrinsic calibration of both cameras | `camera_info` for any metric use |
