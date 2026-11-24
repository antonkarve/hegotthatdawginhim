// ESP32 firmware: VL53L7CX 8 x 8 ToF -> framed binary over USB serial.
//
// Frame (PLAN_P4_MISSION_NAV.md, decision P4-D2), little-endian:
//   'T' 'F' | version u8 | seq u16 | n u8 | n x distance u16 (mm, 0 = none)
//   | n x target status u8 | crc16 u16
// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over version .. last status
// byte. The host parser (lite3_tof/core/serial_protocol.py) must match.
//
// Library: stm32duino VL53L7CX (Arduino library manager: "STM32duino
// VL53L7CX"); it uses the standard Wire interface and runs on the ESP32.
// API names follow ST's ULD driver; UNVERIFIED until compiled.

#include <Arduino.h>
#include <Wire.h>
#include <vl53l7cx_class.h>

// Wiring (ESP32 DevKit, UNVERIFIED for our board): SDA 21, SCL 22,
// LPn to 3V3 through the carrier's pull-up (pin -1 = not driven).
static const int PIN_SDA = 21;
static const int PIN_SCL = 22;
static const int PIN_LPN = -1;
static const uint32_t I2C_HZ = 400000;    // 1 MHz is supported; 400 kHz tolerates jumper wires
static const uint32_t SERIAL_BAUD = 115200;
static const uint8_t RANGING_HZ = 15;     // 8 x 8 supports up to 15 Hz
static const uint8_t FRAME_VERSION = 1;
static const uint8_t ZONES = 64;

VL53L7CX sensor(&Wire, PIN_LPN);
static uint16_t seq = 0;
static uint8_t frame[3 + 2 + 1 + ZONES * 2 + ZONES + 2 + 2];

static uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void fail(const char *what) {
  // Text on the same port is ignored by the host parser (no magic, no CRC).
  for (;;) {
    Serial.print("esp32_tof error: ");
    Serial.println(what);
    delay(1000);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.println("esp32_tof boot: init_sensor (firmware upload, about 10 s)");
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  sensor.begin();
  if (sensor.init_sensor() != 0) fail("init_sensor");
  if (sensor.vl53l7cx_set_resolution(VL53L7CX_RESOLUTION_8X8) != 0) fail("resolution");
  if (sensor.vl53l7cx_set_ranging_frequency_hz(RANGING_HZ) != 0) fail("frequency");
  if (sensor.vl53l7cx_start_ranging() != 0) fail("start_ranging");
  Serial.println("esp32_tof ready");
}

void loop() {
  uint8_t ready = 0;
  if (sensor.vl53l7cx_check_data_ready(&ready) != 0 || !ready) {
    delay(2);
    return;
  }
  VL53L7CX_ResultsData results;
  if (sensor.vl53l7cx_get_ranging_data(&results) != 0) return;

  size_t i = 0;
  frame[i++] = 'T';
  frame[i++] = 'F';
  frame[i++] = FRAME_VERSION;
  frame[i++] = seq & 0xFF;
  frame[i++] = seq >> 8;
  frame[i++] = ZONES;
  for (uint8_t z = 0; z < ZONES; ++z) {
    int16_t mm = results.distance_mm[VL53L7CX_NB_TARGET_PER_ZONE * z];
    uint16_t d = mm > 0 ? (uint16_t)mm : 0;
    frame[i++] = d & 0xFF;
    frame[i++] = d >> 8;
  }
  for (uint8_t z = 0; z < ZONES; ++z) {
    frame[i++] = results.target_status[VL53L7CX_NB_TARGET_PER_ZONE * z];
  }
  uint16_t crc = crc16(frame + 2, i - 2);
  frame[i++] = crc & 0xFF;
  frame[i++] = crc >> 8;
  Serial.write(frame, i);
  ++seq;
}
