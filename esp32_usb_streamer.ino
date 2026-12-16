/*
 * ESP32 USB Sensor Streamer (4-Sensor T-Bar: L, C, R, B)
 * Ports IDEA_AG's 3-sample median filter + jump-rejection pipeline to
 * each ultrasonic channel and streams DATA,<dL>,<dC>,<dR>,<dB> over USB Serial.
 *
 * Wiring:
 *   Left   (L): TRIG -> GPIO 19, ECHO -> GPIO 18 (voltage divider)
 *   Center (C): TRIG -> GPIO 26, ECHO -> GPIO 35 (voltage divider)
 *   Right  (R): TRIG -> GPIO 25, ECHO -> GPIO 34 (voltage divider)
 *   Back   (B): TRIG -> GPIO 14, ECHO -> GPIO 33 (voltage divider)
 *   Power:      HC-SR04 VCC -> ESP32 VIN (5V), common GND
 */

#include <math.h>

constexpr uint8_t TRIG_PINS[4] = { 19, 26, 25, 14 }; // L, C, R, B
constexpr uint8_t ECHO_PINS[4] = { 18, 35, 34, 33 };

constexpr unsigned long TDM_INTERVAL_MS      = 25;    // 25 ms per sensor -> 100 ms full frame (~10 Hz)
constexpr unsigned long ECHO_TIMEOUT_US      = 4000;  // 4 ms max wait (~68 cm)
constexpr float         MIN_RANGE_CM         = 2.0f;
constexpr float         MAX_RANGE_CM         = 40.0f;
constexpr int           FILTER_SAMPLES       = 3;     // Median across 3 rapid samples per TDM slot
constexpr float         MAX_DISTANCE_JUMP_CM = 20.0f; // Reject single-frame echo spikes > 20 cm

float   distCM[4]     = { -1.0f, -1.0f, -1.0f, -1.0f };
float   prevValid[4]  = { -1.0f, -1.0f, -1.0f, -1.0f };
bool    jumpPending[4] = { false, false, false, false };
uint8_t nextSensorIdx = 0;
unsigned long lastSampleMs = 0;

float readRawUltrasonicCM(uint8_t trigPin, uint8_t echoPin) {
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

void sortFloatArray(float values[], int size) {
  for (int i = 0; i < size - 1; i++) {
    for (int j = i + 1; j < size; j++) {
      if (values[j] < values[i]) {
        float temp = values[i];
        values[i] = values[j];
        values[j] = temp;
      }
    }
  }
}

float readFilteredUltrasonicCM(uint8_t idx) {
  float readings[FILTER_SAMPLES];
  int validCount = 0;

  for (int i = 0; i < FILTER_SAMPLES; i++) {
    float r = readRawUltrasonicCM(TRIG_PINS[idx], ECHO_PINS[idx]);
    if (r > 0.0f) {
      readings[validCount++] = r;
    }
    delay(3);
  }

  if (validCount == 0) {
    prevValid[idx] = -1.0f;
    return -1.0f;
  }

  sortFloatArray(readings, validCount);

  float median = (validCount % 2 == 1)
    ? readings[validCount / 2]
    : (readings[(validCount / 2) - 1] + readings[validCount / 2]) / 2.0f;

  if (prevValid[idx] > 0.0f && fabsf(median - prevValid[idx]) > MAX_DISTANCE_JUMP_CM) {
    if (!jumpPending[idx]) {      // hold once; accept if it persists
      jumpPending[idx] = true;
      return prevValid[idx];
    }
  }

  jumpPending[idx] = false;
  prevValid[idx] = median;
  return median;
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

  distCM[nextSensorIdx] = readFilteredUltrasonicCM(nextSensorIdx);
  nextSensorIdx = (nextSensorIdx + 1) % 4;

  if (nextSensorIdx == 0) {
    Serial.printf("DATA,%.1f,%.1f,%.1f,%.1f\n",
                  distCM[0], distCM[1], distCM[2], distCM[3]);
  }
}
