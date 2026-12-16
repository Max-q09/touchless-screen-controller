/*
 * Option B: 4-Sensor T-Bar (L - C - R + Back)
 * Command-Execution Firmware (Zero Hidden Modes, No LED, No Buzzer)
 *
 * Library Required (Arduino IDE — already installed):
 *   - HijelHID_BLEKeyboard (with NimBLE-Arduino)
 *
 * Wiring (see wiring_and_breadboard_guide.md):
 *   Left   (L): TRIG -> GPIO 25, ECHO -> GPIO 34 (via 1.2k / 2.2k voltage divider)
 *   Center (C): TRIG -> GPIO 26, ECHO -> GPIO 35 (via 1.2k / 2.2k voltage divider)
 *   Right  (R): TRIG -> GPIO 27, ECHO -> GPIO 32 (via 1.2k / 2.2k voltage divider)
 *   Back   (B): TRIG -> GPIO 14, ECHO -> GPIO 33 (via 1.2k / 2.2k voltage divider)
 *   Power:      HC-SR04 VCC -> ESP32 VIN (5V), common GND
 *
 * Step 1 Calibration & Modeless 8-Command Mapping:
 *   Palm Hold (L, C, R in 14-26 cm for 1.0 s)  -> Unlock & latch refZ = dC
 *   Swipe Right (L -> C -> R)                  -> Next
 *   Swipe Left  (R -> C -> L)                  -> Previous
 *   Side Hold   (R only / L only > 350 ms)     -> Continuous Pan Right / Pan Left
 *   Forward Swipe  (C -> B)                    -> Scroll Up
 *   Backward Swipe (B -> C)                    -> Scroll Down
 *   Height Slider (steady C 0.5 s, deltaZ)     -> Down = Zoom In, Up = Zoom Out
 *   Air Tap over C                             -> Reset Zoom (Ctrl + 0)
 */

#include <HijelHID_BLEKeyboard.h>

// Set to 1 during breadboard bring-up to print live (L, C, R, B) distances every 80 ms
#define DEBUG_SENSORS 1

// ---------------- Pin Configuration ----------------
constexpr uint8_t TRIG_L = 25;
constexpr uint8_t ECHO_L = 34;
constexpr uint8_t TRIG_C = 26;
constexpr uint8_t ECHO_C = 35;
constexpr uint8_t TRIG_R = 27;
constexpr uint8_t ECHO_R = 32;
constexpr uint8_t TRIG_B = 14;
constexpr uint8_t ECHO_B = 33;

// ---------------- Timing & Sensing Constants ----------------
constexpr unsigned long TDM_INTERVAL_MS      = 20;    // 20 ms per sensor -> 80 ms full frame (~12.5 Hz)
constexpr unsigned long ECHO_TIMEOUT_US      = 4000;  // 4 ms max wait (~68 cm) prevents pulseIn lockups
constexpr float         MIN_RANGE_CM         = 6.0f;  // Active sensing band lower limit
constexpr float         MAX_RANGE_CM         = 40.0f; // Active sensing band upper limit
constexpr float         UNLOCK_MIN_CM        = 14.0f; // Comfort band lower limit for refZ calibration
constexpr float         UNLOCK_MAX_CM        = 26.0f; // Comfort band upper limit for refZ calibration

// ---------------- Gesture & Calibration Constants ----------------
constexpr unsigned long PALM_HOLD_MS         = 1000;  // Hold L, C, R for 1.0 s to unlock + latch refZ
constexpr unsigned long AUTO_LOCK_MS         = 5000;  // Return to LOCKED after 5.0 s inactivity
constexpr unsigned long UNLOCK_GRACE_MS      = 400;   // Ignore immediate hand shift right after unlock
constexpr unsigned long X_SWIPE_TIMEOUT_MS   = 600;   // Max duration for L->C->R or R->C->L
constexpr unsigned long Y_SWIPE_TIMEOUT_MS   = 550;   // Max duration for C->B or B->C
constexpr unsigned long SIDE_HOLD_ARM_MS     = 350;   // Hold over L or R alone to start panning
constexpr unsigned long PAN_REPEAT_MS        = 180;   // Continuous pan cadence while holding L or R
constexpr unsigned long RETURN_SUPPRESS_MS   = 700;   // Suppress opposite swipe (return stroke)

constexpr unsigned long SLIDER_ARM_MS        = 500;   // Steady over C for 0.5 s arms Height Slider
constexpr float         SLIDER_STEADY_TOL_CM = 3.0f;  // Max drift allowed while arming slider
constexpr float         SLIDER_DEADBAND_CM   = 2.5f;  // Neutral zero zone around refZ (+/- 2.5 cm)
constexpr unsigned long SLIDER_STEP_MS       = 240;   // Zoom cadence while held outside deadband
constexpr uint8_t       SLIDER_EXIT_BUF_LEN  = 3;     // 3 frames (240 ms) exit-glitch delay buffer

constexpr unsigned long AIR_TAP_MAX_MS       = 650;   // Max window for drop-and-return Air Tap
constexpr float         AIR_TAP_DROP_CM      = 4.0f;  // Minimum downward drop for Air Tap
constexpr float         AIR_TAP_RETURN_CM    = 3.0f;  // Minimum upward rebound to confirm Air Tap

// ---------------- BLE HID Device ----------------
HijelHID_BLEKeyboard bleKeyboard("TouchlessBar_OptB", "CPS_Lab", 100);

// ---------------- State Machine ----------------
enum SystemState {
  STATE_LOCKED,
  STATE_UNLOCKED,
  STATE_LEFT_ACTIVE,     // Disambiguating Swipe Right (L->C->R) vs Pan Left (hold L)
  STATE_RIGHT_ACTIVE,    // Disambiguating Swipe Left  (R->C->L) vs Pan Right (hold R)
  STATE_PAN_LEFT,        // Continuous Pan Left while holding over L
  STATE_PAN_RIGHT,       // Continuous Pan Right while holding over R
  STATE_BACK_TRACK,      // Tracking B -> C (Scroll Down)
  STATE_CENTER_EVAL,     // Disambiguating C -> B (Scroll Up), Air Tap, and Height Slider
  STATE_SLIDER_ACTIVE    // Continuous deltaZ (dC - refZ) Zoom with exit buffer
};

SystemState state = STATE_LOCKED;

// Sensor frame storage (0:L, 1:C, 2:R, 3:B)
float   distCM[4]     = { -1.0f, -1.0f, -1.0f, -1.0f };
bool    present[4]    = { false, false, false, false };
uint8_t nextSensorIdx = 0;
unsigned long lastSampleMs = 0;

// Step 1 Calibration reference zero (latched on unlock)
float refZ = 20.0f;

// Timing trackers
unsigned long palmHoldStartMs       = 0;
unsigned long lastActivityMs        = 0;
unsigned long unlockGraceUntilMs    = 0;
unsigned long returnSuppressUntilMs = 0;

// X/Y gesture & pan trackers
unsigned long gestureStartMs = 0;
bool          sawCenter      = false;
unsigned long lastPanMs      = 0;

// Center (C->B / Air Tap / Height Slider) trackers
float         baselineC      = 0.0f;
float         minC           = 0.0f;
uint8_t       downSamples    = 0;
bool          tapDropped     = false;

// Height Slider exit-glitch buffer (+1 = Zoom In, -1 = Zoom Out, 0 = None)
unsigned long lastSliderEmitMs = 0;
int8_t        sliderBuf[SLIDER_EXIT_BUF_LEN] = { 0, 0, 0 };

// ---------------- Hardware Helpers ----------------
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

bool inUnlockBand(float cm) {
  return (cm >= UNLOCK_MIN_CM && cm <= UNLOCK_MAX_CM);
}

void clearSliderBuffer() {
  for (uint8_t i = 0; i < SLIDER_EXIT_BUF_LEN; i++) {
    sliderBuf[i] = 0;
  }
}

// ---------------- BLE HID Command Execution ----------------
void execNext() {
  Serial.println("[CMD] NEXT (L -> C -> R)");
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_RIGHT);
}

void execPrev() {
  Serial.println("[CMD] PREV (R -> C -> L)");
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_LEFT);
}

void execPanRight() {
  Serial.println("[CMD] PAN_RIGHT (Hold R)");
  // Shift+Right (or swap to bleKeyboard.tap(KEY_RIGHT) if your zoomed viewer uses plain arrows)
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_RIGHT, KEY_MOD_LSHIFT);
}

void execPanLeft() {
  Serial.println("[CMD] PAN_LEFT (Hold L)");
  // Shift+Left (or swap to bleKeyboard.tap(KEY_LEFT) if your zoomed viewer uses plain arrows)
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_LEFT, KEY_MOD_LSHIFT);
}

void execScrollUp() {
  Serial.println("[CMD] SCROLL_UP (C -> B)");
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_UP);
}

void execScrollDown() {
  Serial.println("[CMD] SCROLL_DOWN (B -> C)");
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_DOWN);
}

void execZoomIn() {
  Serial.println("[CMD] ZOOM_IN (deltaZ < 0)");
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_EQUAL, KEY_MOD_LCTRL);
}

void execZoomOut() {
  Serial.println("[CMD] ZOOM_OUT (deltaZ > 0)");
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_MINUS, KEY_MOD_LCTRL);
}

void execResetZoom() {
  Serial.println("[CMD] RESET_ZOOM (Air Tap)");
  if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_0, KEY_MOD_LCTRL);
}

// ---------------- State Machine Step (Runs every 80 ms) ----------------
void evaluateFrame(unsigned long now) {
  bool  pL = present[0];
  bool  pC = present[1];
  bool  pR = present[2];
  bool  pB = present[3];
  float dL = distCM[0];
  float dC = distCM[1];
  float dR = distCM[2];
  float dB = distCM[3];

#if DEBUG_SENSORS
  Serial.printf("L:%.1f C:%.1f R:%.1f B:%.1f | state:%d refZ:%.1f\n",
                dL, dC, dR, dB, (int)state, refZ);
#endif

  bool anyPresent = pL || pC || pR || pB;

  if (anyPresent && state != STATE_LOCKED) {
    lastActivityMs = now;
  }

  // Auto-lock on inactivity
  if (state != STATE_LOCKED && (now - lastActivityMs >= AUTO_LOCK_MS)) {
    state = STATE_LOCKED;
    palmHoldStartMs = 0;
    clearSliderBuffer();
    Serial.println("[STATE] LOCKED (inactivity timeout)");
    return;
  }

  switch (state) {
    case STATE_LOCKED: {
      // Step 1 Calibration: L, C, R inside comfort band (14-26 cm) for 1.0 s
      bool barInBand = inUnlockBand(dL) && inUnlockBand(dC) && inUnlockBand(dR);
      if (barInBand) {
        if (palmHoldStartMs == 0) {
          palmHoldStartMs = now;
        } else if (now - palmHoldStartMs >= PALM_HOLD_MS) {
          refZ = dC; // Latch reference zero
          state = STATE_UNLOCKED;
          palmHoldStartMs = 0;
          lastActivityMs = now;
          unlockGraceUntilMs = now + UNLOCK_GRACE_MS;
          Serial.printf("[STATE] UNLOCKED | refZ = %.1f cm\n", refZ);
        }
      } else {
        palmHoldStartMs = 0;
      }
      break;
    }

    case STATE_UNLOCKED: {
      if (now < unlockGraceUntilMs || now < returnSuppressUntilMs) {
        break;
      }

      if (pL && !pR && !pB) {
        state = STATE_LEFT_ACTIVE;
        gestureStartMs = now;
        sawCenter = pC;
      } else if (pR && !pL && !pB) {
        state = STATE_RIGHT_ACTIVE;
        gestureStartMs = now;
        sawCenter = pC;
      } else if (pB && !pL && !pR && !pC) {
        state = STATE_BACK_TRACK;
        gestureStartMs = now;
      } else if (pC && !pL && !pR && !pB) {
        state = STATE_CENTER_EVAL;
        gestureStartMs = now;
        baselineC = dC;
        minC = dC;
        downSamples = 0;
        tapDropped = false;
      }
      break;
    }

    case STATE_LEFT_ACTIVE: {
      if (pC) sawCenter = true;

      // Fast Swipe Right: L -> C -> R
      if (pR && sawCenter && (now - gestureStartMs <= X_SWIPE_TIMEOUT_MS)) {
        execNext();
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
        break;
      }

      // Side Hold over L alone -> Continuous Pan Left
      if (pL && !pC && !pR && !sawCenter && (now - gestureStartMs >= SIDE_HOLD_ARM_MS)) {
        state = STATE_PAN_LEFT;
        execPanLeft();
        lastPanMs = now;
        break;
      }

      if (now - gestureStartMs > X_SWIPE_TIMEOUT_MS) {
        state = STATE_UNLOCKED;
      }
      break;
    }

    case STATE_RIGHT_ACTIVE: {
      if (pC) sawCenter = true;

      // Fast Swipe Left: R -> C -> L
      if (pL && sawCenter && (now - gestureStartMs <= X_SWIPE_TIMEOUT_MS)) {
        execPrev();
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
        break;
      }

      // Side Hold over R alone -> Continuous Pan Right
      if (pR && !pC && !pL && !sawCenter && (now - gestureStartMs >= SIDE_HOLD_ARM_MS)) {
        state = STATE_PAN_RIGHT;
        execPanRight();
        lastPanMs = now;
        break;
      }

      if (now - gestureStartMs > X_SWIPE_TIMEOUT_MS) {
        state = STATE_UNLOCKED;
      }
      break;
    }

    case STATE_PAN_LEFT: {
      if (!pL) {
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + 300;
        break;
      }
      if (now - lastPanMs >= PAN_REPEAT_MS) {
        execPanLeft();
        lastPanMs = now;
      }
      break;
    }

    case STATE_PAN_RIGHT: {
      if (!pR) {
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + 300;
        break;
      }
      if (now - lastPanMs >= PAN_REPEAT_MS) {
        execPanRight();
        lastPanMs = now;
      }
      break;
    }

    case STATE_BACK_TRACK: {
      if (now - gestureStartMs > Y_SWIPE_TIMEOUT_MS) {
        state = STATE_UNLOCKED;
        break;
      }
      // Backward Swipe: B -> C = Scroll Down
      if (pC) {
        execScrollDown();
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
      }
      break;
    }

    case STATE_CENTER_EVAL: {
      // Forward Swipe: C -> B = Scroll Up (check before slider arms)
      if (pB && (now - gestureStartMs <= Y_SWIPE_TIMEOUT_MS)) {
        execScrollUp();
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
        break;
      }

      if (!pC) {
        state = STATE_UNLOCKED;
        break;
      }

      // Track Air Tap over Center
      if (dC < minC) minC = dC;
      if (dC <= baselineC - AIR_TAP_DROP_CM) {
        downSamples++;
        if (downSamples >= 2) tapDropped = true;
      }

      if (tapDropped && (now - gestureStartMs <= AIR_TAP_MAX_MS) && (dC >= minC + AIR_TAP_RETURN_CM)) {
        execResetZoom();
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
        break;
      }

      // Height Slider: steady over Center for 500 ms -> Zoom relative to refZ
      if (!tapDropped && (now - gestureStartMs >= SLIDER_ARM_MS)) {
        if (fabsf(dC - baselineC) <= SLIDER_STEADY_TOL_CM) {
          state = STATE_SLIDER_ACTIVE;
          lastSliderEmitMs = now;
          clearSliderBuffer();
          Serial.printf("[STATE] SLIDER_ACTIVE (refZ = %.1f cm)\n", refZ);
        } else {
          gestureStartMs = now;
          baselineC = dC;
        }
      }
      break;
    }

    case STATE_SLIDER_ACTIVE: {
      if (!pC) {
        // Hand exited range: discard pending 3-frame buffer to avoid exit-glitch spikes
        clearSliderBuffer();
        state = STATE_UNLOCKED;
        Serial.println("[STATE] SLIDER_EXIT (buffer discarded)");
        break;
      }

      // Shift out the oldest buffered command (delayed by 3 frames = 240 ms)
      int8_t readyCmd = sliderBuf[0];
      for (uint8_t i = 0; i < SLIDER_EXIT_BUF_LEN - 1; i++) {
        sliderBuf[i] = sliderBuf[i + 1];
      }
      sliderBuf[SLIDER_EXIT_BUF_LEN - 1] = 0;

      if (readyCmd > 0) {
        execZoomIn();
      } else if (readyCmd < 0) {
        execZoomOut();
      }

      // Compute deltaZ relative to calibration refZ
      float deltaZ = dC - refZ;
      if (now - lastSliderEmitMs >= SLIDER_STEP_MS) {
        if (deltaZ <= -SLIDER_DEADBAND_CM) {
          sliderBuf[SLIDER_EXIT_BUF_LEN - 1] = 1;  // Hand down -> Zoom In
          lastSliderEmitMs = now;
        } else if (deltaZ >= SLIDER_DEADBAND_CM) {
          sliderBuf[SLIDER_EXIT_BUF_LEN - 1] = -1; // Hand up -> Zoom Out
          lastSliderEmitMs = now;
        }
      }
      break;
    }
  }
}

// ---------------- Arduino Entry Points ----------------
void setup() {
  Serial.begin(115200);

  pinMode(TRIG_L, OUTPUT); pinMode(ECHO_L, INPUT);
  pinMode(TRIG_C, OUTPUT); pinMode(ECHO_C, INPUT);
  pinMode(TRIG_R, OUTPUT); pinMode(ECHO_R, INPUT);
  pinMode(TRIG_B, OUTPUT); pinMode(ECHO_B, INPUT);

  digitalWrite(TRIG_L, LOW);
  digitalWrite(TRIG_C, LOW);
  digitalWrite(TRIG_R, LOW);
  digitalWrite(TRIG_B, LOW);

  bleKeyboard.begin();
  Serial.println("Option B (4-Sensor T-Bar) ready. Pair via Bluetooth as 'TouchlessBar_OptB'.");
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleMs < TDM_INTERVAL_MS) {
    return;
  }
  lastSampleMs = now;

  const uint8_t trigPins[4] = { TRIG_L, TRIG_C, TRIG_R, TRIG_B };
  const uint8_t echoPins[4] = { ECHO_L, ECHO_C, ECHO_R, ECHO_B };

  float d = readUltrasonicCM(trigPins[nextSensorIdx], echoPins[nextSensorIdx]);
  distCM[nextSensorIdx]  = d;
  present[nextSensorIdx] = (d > 0.0f);

  nextSensorIdx = (nextSensorIdx + 1) % 4;

  if (nextSensorIdx == 0) {
    evaluateFrame(now);
  }
}
