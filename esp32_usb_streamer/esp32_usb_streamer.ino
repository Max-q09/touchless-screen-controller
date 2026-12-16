/*
 * ESP32 USB Sensor Streamer (4-Sensor T-Bar: L, C, R, B)
 * Streams clean CSV distance frames over USB Serial (115200 baud)
 * for the Python backend controller (gesture_controller.py).
 *
 * Format: DATA,<dL>,<dC>,<dR>,<dB>   (values in cm, or -1.0 if out of 6-40 cm range)
 *
 * Wiring:
 *   Left   (L): TRIG -> GPIO 19, ECHO -> GPIO 18 (voltage divider)
 *   Center (C): TRIG -> GPIO 26, ECHO -> GPIO 35 (voltage divider)
 *   Right  (R): TRIG -> GPIO 25, ECHO -> GPIO 34 (voltage divider)
 *   Back   (B): TRIG -> GPIO 14, ECHO -> GPIO 33 (voltage divider)
 *   Power:      HC-SR04 VCC -> ESP32 VIN (5V), common GND
 */

constexpr uint8_t TRIG_PINS[4] = { 19, 26, 25, 14 }; // L, C, R, B
constexpr uint8_t ECHO_PINS[4] = { 18, 35, 34, 33 };

constexpr unsigned long TDM_INTERVAL_MS = 20;    // 20 ms per sensor -> 80 ms full frame (~12.5 Hz)
constexpr unsigned long ECHO_TIMEOUT_US = 4000;  // 4 ms max wait (~68 cm)
constexpr float         MIN_RANGE_CM    = 6.0f;
constexpr float         MAX_RANGE_CM    = 40.0f;

float   distCM[4]     = { -1.0f, -1.0f, -1.0f, -1.0f };
uint8_t nextSensorIdx = 0;
unsigned long lastSampleMs = 0;

float readUltrasonicCM(uint8_t trigPin, uint8_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) {
    return -1.0f;
  }

  float cm = (duration * 0.0343f) * 0.5f;
  if (cm < MIN_RANGE_CM || cm > MAX_RANGE_CM) {
    return -1.0f;
  }
  return cm;
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
    digitalWrite(TRIG_PINS[i], LOW);
  }
  Serial.println("READY,ESP32_T_BAR_STREAMER");
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleMs < TDM_INTERVAL_MS) {
    return;
  }
  lastSampleMs = now;

  distCM[nextSensorIdx] = readUltrasonicCM(TRIG_PINS[nextSensorIdx], ECHO_PINS[nextSensorIdx]);
  nextSensorIdx = (nextSensorIdx + 1) % 4;

  if (nextSensorIdx == 0) {
    Serial.printf("DATA,%.1f,%.1f,%.1f,%.1f\n",
                  distCM[0], distCM[1], distCM[2], distCM[3]);
  }
}
