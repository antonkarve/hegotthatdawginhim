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
// LPn to GPIO 4 (not a strapping pin). The library holds LPn low in begin()
// and init_sensor() pulses it low then high, so it stays at 3.3 V after a
// sensor reset. Set -1 if LPn is wired to 3V3 instead.
static const int PIN_SDA = 21;
static const int PIN_SCL = 22;
static const int PIN_LPN = 4;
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

// Boot diagnostic results, repeated by fail() so they stay on screen.
static int i2c_found = 0;
static uint8_t i2c_first = 0;
static uint8_t alive_status = 0xFF;
static uint8_t alive = 0;
static size_t i2c_buffer = 0;
static int idle_sda = -1;    // line levels with no ESP32 pull-up: 1 = board pulls up
static int idle_scl = -1;
static int chip_id = -1;     // register 0x0000 on page 0: 0xF0 for VL53L5/7/8CX
static int chip_rev = -1;    // register 0x0001: 0x02 is VL53L7CX (library check)

// Read one byte from a 16-bit register at 7-bit address 0x29; -1 on error.
static int read_reg(uint16_t reg) {
  Wire.beginTransmission(0x29);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)0x29, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

static bool write_reg(uint16_t reg, uint8_t value) {
  Wire.beginTransmission(0x29);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Identify the chip independently of the library (page 0, then back to 2).
static void read_chip_id() {
  if (!write_reg(0x7FFF, 0x00)) return;
  chip_id = read_reg(0x0000);
  chip_rev = read_reg(0x0001);
  write_reg(0x7FFF, 0x02);
  Serial.printf("esp32_tof chip id 0x%02X rev 0x%02X\n", chip_id & 0xFF,
                chip_rev & 0xFF);
}

static void fail(const char *what) {
  // Text on the same port is ignored by the host parser (no magic, no CRC).
  for (;;) {
    Serial.printf("esp32_tof error: %s | idle sda %d scl %d | i2c buffer %u | i2c devices %d (first 0x%02X, "
                  "want 0x29) | is_alive status %u alive %u | "
                  "chip id %d rev %d (want 240 / 2)\n",
                  what, idle_sda, idle_scl, (unsigned)i2c_buffer, i2c_found, i2c_first, alive_status, alive,
                  chip_id, chip_rev);
    delay(1000);
  }
}

// Boot diagnostic: list I2C devices; the VL53L7CX answers at 0x29 (7-bit).
static void i2c_scan() {
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("esp32_tof i2c device at 0x%02X\n", a);
      if (i2c_found++ == 0) i2c_first = a;
    }
  }
  Serial.printf("esp32_tof i2c scan: %d device(s)\n", i2c_found);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.println("esp32_tof boot: init_sensor (firmware upload, about 10 s)");
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  delay(5);
  idle_sda = digitalRead(PIN_SDA);
  idle_scl = digitalRead(PIN_SCL);
  Serial.printf("esp32_tof idle sda %d scl %d (want 1 1)\n", idle_sda, idle_scl);
  // The library sends firmware in chunks of BUFFER_LENGTH bytes plus a 2-byte
  // register address, which overflows the ESP32's default 128-byte Wire
  // buffer and silently drops bytes. A larger buffer must be set before begin.
  i2c_buffer = Wire.setBufferSize(256);
  Serial.printf("esp32_tof i2c buffer %u\n", (unsigned)i2c_buffer);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);                     // slow scan tolerates weak pull-ups
  sensor.begin();
  if (PIN_LPN >= 0) sensor.vl53l7cx_on();   // sensor powered before the scan
  i2c_scan();
  if (i2c_found == 0) {
    // Swapped wires are a common fault: report it, then restore the pins.
    Wire.end();
    Wire.begin(PIN_SCL, PIN_SDA);
    Wire.setClock(100000);
    i2c_scan();
    if (i2c_found > 0) {
      Serial.println("esp32_tof SDA and SCL wires are swapped");
      fail("sda_scl_swapped");
    }
    Wire.end();
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);
  }
  read_chip_id();
  Wire.setClock(I2C_HZ);
  alive_status = sensor.vl53l7cx_is_alive(&alive);
  Serial.printf("esp32_tof is_alive: status %u alive %u\n", alive_status, alive);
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
