# Mission_nav firmware

Not ROS packages; `COLCON_IGNORE` keeps colcon out of this folder.

- `esp32_tof/` (added in P4): Arduino sketch for the ESP32 that reads the VL53L7CX over I2C and writes framed distances to USB serial for `lite3_tof`. Frame format and build instructions: TODO(mission_nav), defined in P4 (`docs/mission_nav/SPEC_MISSION_NAV.md` section 5.11).
