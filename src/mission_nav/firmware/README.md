# Mission_nav firmware

Not ROS packages; `COLCON_IGNORE` keeps colcon out of this folder.

## esp32_tof

Arduino sketch for the ESP32 that reads the ST VL53L7CX (8 x 8 zones, 15 Hz) over I2C and writes binary frames to USB serial for `lite3_tof` (`docs/mission_nav/plans/PLAN_P4_MISSION_NAV.md`, decisions P4-D2 and P4-D3).

**Frame** (little-endian): `'T' 'F'`, version (1), sequence (`uint16`), zone count `n` (64), `n` distances (`uint16`, mm, 0 = no target), `n` target-status bytes, CRC-16/CCITT-FALSE (`uint16`, poly 0x1021, init 0xFFFF) over version to the last status byte. The host parser is `lite3_tof/lite3_tof/core/serial_protocol.py`; change both together and bump the version.

**Build** (compiled 2026-11-22 with `arduino-cli` 1.6.0, esp32 core 4.0.0, STM32duino VL53L7CX 1.0.3, board `esp32:esp32:esp32`: 31% flash, 8% RAM; not yet run on hardware. The library manager warns that the library claims only stm32/sam architectures; it compiles for the ESP32. The firmware CRC routine, compiled on the host, gives the standard check value 0x29B1 for `123456789`, as the Python parser's test does):
1. Arduino IDE 2 or `arduino-cli` (e.g. `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/esp32_tof`), board package "esp32 by Espressif Systems" (index URL `https://espressif.github.io/arduino-esp32/package_esp32_index.json`).
2. Library "STM32duino VL53L7CX" (library manager).
3. Board "ESP32 Dev Module", upload over USB.
4. Check: `python3 -m serial.tools.miniterm /dev/ttyUSB0 115200` shows binary noise; `ros2 run lite3_tof tof_node` publishes `/mission_nav/tof`.

**Wiring** (ESP32 DevKit; UNVERIFIED for our board): carrier VIN to 3V3, GND to GND, SDA to GPIO 21, SCL to GPIO 22, LPn left to the carrier's pull-up. Error text such as `esp32_tof error: init_sensor` appears on the serial port if the sensor does not start; the host parser ignores it.
