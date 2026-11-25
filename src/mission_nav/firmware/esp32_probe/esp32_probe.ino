// ESP32 wiring probe for the ToF breakout, for use without a multimeter.
//
// P21 (SDA) and P22 (SCL) are driven in opposite square waves; P4 (LPn) is
// held high. A spare jumper from P34 (analog input) is touched to a pad on
// the sensor board, and the serial monitor (115200) reports what that pad is
// connected to:
//   VIN pad  -> "steady HIGH"         (about 3300 mV: sensor has power)
//   GND pad  -> "steady LOW"
//   SDA pad  -> "follows P21"         (SDA wire and solder joint good)
//   SCL pad  -> "follows P22"         (SCL wire and solder joint good)
//   LPn pad  -> "steady HIGH"
// "no contact / floating" means the probe is touching nothing connected.
// Touching the probe to the ESP32's own P21 pin checks the probe itself.

#include <Arduino.h>

static const int PIN_SDA = 21;
static const int PIN_SCL = 22;
static const int PIN_LPN = 4;
static const int PIN_PROBE = 34;      // input-only ADC1 pin
static const int HIGH_MV = 2000;
static const int LOW_MV = 600;

static int read_mv() {
  long sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogReadMilliVolts(PIN_PROBE);
  return (int)(sum / 8);
}

// Drive the two lines into one phase and return the probe voltage.
static int sample(bool sda_high) {
  digitalWrite(PIN_SDA, sda_high ? HIGH : LOW);
  digitalWrite(PIN_SCL, sda_high ? LOW : HIGH);
  delay(20);
  return read_mv();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_SDA, OUTPUT);
  pinMode(PIN_SCL, OUTPUT);
  pinMode(PIN_LPN, OUTPUT);
  digitalWrite(PIN_LPN, HIGH);
  pinMode(PIN_PROBE, INPUT);
  analogSetPinAttenuation(PIN_PROBE, ADC_11db);   // 0 to about 3.1 V
  Serial.println("esp32_probe: touch the P34 jumper to a sensor pad");
}

void loop() {
  int a_min = 5000, a_max = 0, b_min = 5000, b_max = 0;
  for (int i = 0; i < 10; ++i) {
    int a = sample(true);     // P21 high, P22 low
    int b = sample(false);    // P21 low, P22 high
    a_min = min(a_min, a); a_max = max(a_max, a);
    b_min = min(b_min, b); b_max = max(b_max, b);
  }
  const char *verdict;
  if (a_min > HIGH_MV && b_min > HIGH_MV) verdict = "steady HIGH (VIN, LPn, or a pulled-up line not reaching the ESP32)";
  else if (a_max < LOW_MV && b_max < LOW_MV) verdict = "steady LOW (GND, or no power)";
  else if (a_min > HIGH_MV && b_max < LOW_MV) verdict = "follows P21 (SDA path good)";
  else if (a_max < LOW_MV && b_min > HIGH_MV) verdict = "follows P22 (SCL path good)";
  else verdict = "no contact / floating";
  Serial.printf("probe: P21-high phase %4d-%4d mV | P22-high phase %4d-%4d mV | %s\n",
                a_min, a_max, b_min, b_max, verdict);
}
