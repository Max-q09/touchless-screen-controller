/*
 * Option A: 3-Sensor Linear Touchless Bar (L - C - R)
 * Command-Execution Firmware (No LED, No Buzzer, Single Base Setup with 2-Layer Toggle)
 *
 * Library Required (Arduino IDE — already installed):
 *   - HijelHID_BLEKeyboard (with NimBLE-Arduino)
 *
 * Wiring (see wiring_and_breadboard_guide.md):
 *   Left   (L): TRIG -> GPIO 25, ECHO -> GPIO 34 (via 1.2k / 2.2k voltage divider)
 *   Center (C): TRIG -> GPIO 26, ECHO -> GPIO 35 (via 1.2k / 2.2k voltage divider)
 *   Right  (R): TRIG -> GPIO 27, ECHO -> GPIO 32 (via 1.2k / 2.2k voltage divider)
 *   Power:      HC-SR04 VCC -> ESP32 VIN (5V), common GND
 *
 * Step 1 Calibration:
 *   Palm Hold (L, C, R in 14-26 cm for 1.0 s) unlocks & latches refZ = dC.
 *   deltaZ = dC - refZ:
 *     deltaZ <= -2.5 cm (hand lower than refZ)  -> Scroll Down (Layer 1) / Zoom In  (Layer 2)
 *     deltaZ >= +2.5 cm (hand higher than refZ) -> Scroll Up   (Layer 1) / Zoom Out (Layer 2)
 *   Air Tap over Center (C) toggles between Layer 1 (NAVIGATE) and Layer 2 (INSPECT).
 */

#include <HijelHID_BLEKeyboard.h>

// Set to 1 during breadboard bring-up to print live (L, C, R) distances every 60 ms
#define DEBUG_SENSORS 0

// ---------------- Pin Configuration ----------------
constexpr uint8_t TRIG_L = 25;
constexpr uint8_t ECHO_L = 34;
constexpr uint8_t TRIG_C = 26;
constexpr uint8_t ECHO_C = 35;
constexpr uint8_t TRIG_R = 27;
constexpr uint8_t ECHO_R = 32;

// ---------------- Timing & Sensing Constants ----------------
constexpr unsigned long TDM_INTERVAL_MS      = 20;    // 20 ms per sensor -> 60 ms full frame (~16.7 Hz)
constexpr unsigned long ECHO_TIMEOUT_US      = 4000;  // 4 ms max wait (~68 cm) prevents pulseIn lockups
constexpr float         MIN_RANGE_CM         = 6.0f;  // Active sensing band lower limit
constexpr float         MAX_RANGE_CM         = 40.0f; // Active sensing band upper limit
constexpr float         UNLOCK_MIN_CM        = 14.0f; // Comfort band lower limit for refZ calibration
constexpr float         UNLOCK_MAX_CM        = 26.0f; // Comfort band upper limit for refZ calibration

// ---------------- Gesture & Calibration Constants ----------------
constexpr unsigned long PALM_HOLD_MS         = 1000;  // Hold all 3 sensors for 1.0 s to unlock + latch refZ
constexpr unsigned long AUTO_LOCK_MS         = 5000;  // Return to LOCKED after 5.0 s inactivity
constexpr unsigned long UNLOCK_GRACE_MS      = 400;   // Ignore immediate hand shift right after unlock
constexpr unsigned long SWIPE_TIMEOUT_MS     = 550;   // Max duration for L->C->R or R->C->L swipe
constexpr unsigned long REPEAT_ARM_MS        = 350;   // Hold at swipe end to start repeating
constexpr unsigned long REPEAT_PERIOD_MS     = 180;   // Repeat rate during Swipe & Hold
constexpr unsigned long RETURN_SUPPRESS_MS   = 700;   // Suppress opposite swipe (return stroke)

constexpr unsigned long SLIDER_ARM_MS        = 500;   // Steady over C for 0.5 s arms Height Slider
constexpr float         SLIDER_STEADY_TOL_CM = 3.0f;  // Max drift allowed while arming slider
constexpr float         SLIDER_DEADBAND_CM   = 2.5f;  // Neutral zero zone around refZ (+/- 2.5 cm)
constexpr unsigned long SLIDER_STEP_MS       = 240;   // Emission cadence while held outside deadband
constexpr uint8_t       SLIDER_EXIT_BUF_LEN  = 3;     // 3 frames (180 ms) exit-glitch delay buffer

constexpr unsigned long AIR_TAP_MAX_MS       = 650;   // Max window for drop-and-return Air Tap
constexpr float         AIR_TAP_DROP_CM      = 4.0f;  // Minimum downward drop for Air Tap
constexpr float         AIR_TAP_RETURN_CM    = 3.0f;  // Minimum upward rebound to confirm Air Tap

// ---------------- BLE HID Device ----------------
HijelHID_BLEKeyboard bleKeyboard("TouchlessBar_OptA", "CPS_Lab", 100);

// ---------------- State & Layer Definitions ----------------
enum SystemState {
  STATE_LOCKED,
  STATE_UNLOCKED,
  STATE_SWIPE_R_TRACK,   // Tracking L -> C -> R
  STATE_SWIPE_L_TRACK,   // Tracking R -> C -> L
  STATE_REPEAT_R,        // Holding over R after Swipe Right
  STATE_REPEAT_L,        // Holding over L after Swipe Left
  STATE_CENTER_HOLD,     // Disambiguating Air Tap vs Height Slider
  STATE_SLIDER_ACTIVE    // Continuous deltaZ (dC - refZ) control with exit buffer
};

enum ControlLayer {
  LAYER_NAVIGATE,        // Default: Next/Prev + Scroll Up/Down
  LAYER_INSPECT          // After Air Tap: Pan Left/Right + Zoom In/Out
};

SystemState  state = STATE_LOCKED;
ControlLayer layer = LAYER_NAVIGATE;

// Sensor frame storage (0:L, 1:C, 2:R)
float   distCM[3]     = { -1.0f, -1.0f, -1.0f };
bool    present[3]    = { false, false, false };
uint8_t nextSensorIdx = 0;
unsigned long lastSampleMs = 0;

// Step 1 Calibration reference zero (latched on unlock)
float refZ = 20.0f;

// Timing trackers
unsigned long palmHoldStartMs       = 0;
unsigned long lastActivityMs        = 0;
unsigned long unlockGraceUntilMs    = 0;
unsigned long returnSuppressUntilMs = 0;

// Swipe trackers
unsigned long swipeStartMs = 0;
bool          sawCenter    = false;
unsigned long holdStartMs  = 0;
unsigned long lastRepeatMs = 0;

// Center (Air Tap / Height Slider) trackers
unsigned long centerStartMs  = 0;
float         baselineC      = 0.0f;
float         minC           = 0.0f;
uint8_t       downSamples    = 0;
bool          tapDropped     = false;

// Height Slider exit-glitch buffer (+1 = Hand Down, -1 = Hand Up, 0 = None)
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
void execSwipeRight() {
  if (layer == LAYER_NAVIGATE) {
    Serial.println("[CMD] NEXT (Layer: NAVIGATE)");
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_RIGHT);
  } else {
    Serial.println("[CMD] PAN_RIGHT (Layer: INSPECT)");
    // Shift+Right (or swap to bleKeyboard.tap(KEY_RIGHT) if your zoomed viewer uses plain arrows)
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_RIGHT, KEY_MOD_LSHIFT);
  }
}

void execSwipeLeft() {
  if (layer == LAYER_NAVIGATE) {
    Serial.println("[CMD] PREV (Layer: NAVIGATE)");
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_LEFT);
  } else {
    Serial.println("[CMD] PAN_LEFT (Layer: INSPECT)");
    // Shift+Left (or swap to bleKeyboard.tap(KEY_LEFT) if your zoomed viewer uses plain arrows)
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_LEFT, KEY_MOD_LSHIFT);
  }
}

void execZDown() {
  if (layer == LAYER_NAVIGATE) {
    Serial.println("[CMD] SCROLL_DOWN (deltaZ < 0, Layer: NAVIGATE)");
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_DOWN);
  } else {
    Serial.println("[CMD] ZOOM_IN (deltaZ < 0, Layer: INSPECT)");
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_EQUAL, KEY_MOD_LCTRL);
  }
}

void execZUp() {
  if (layer == LAYER_NAVIGATE) {
    Serial.println("[CMD] SCROLL_UP (deltaZ > 0, Layer: NAVIGATE)");
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_UP);
  } else {
    Serial.println("[CMD] ZOOM_OUT (deltaZ > 0, Layer: INSPECT)");
    if (bleKeyboard.isPaired()) bleKeyboard.tap(KEY_MINUS, KEY_MOD_LCTRL);
  }
}

void toggleLayer() {
  layer = (layer == LAYER_NAVIGATE) ? LAYER_INSPECT : LAYER_NAVIGATE;
  Serial.print("[LAYER] Switched to ");
  Serial.println((layer == LAYER_NAVIGATE) ? "NAVIGATE (Next/Prev + Scroll)" : "INSPECT (Pan + Zoom)");
}

// ---------------- State Machine Step (Runs every 60 ms) ----------------
void evaluateFrame(unsigned long now) {
  bool  pL = present[0];
  bool  pC = present[1];
  bool  pR = present[2];
  float dL = distCM[0];
  float dC = distCM[1];
  float dR = distCM[2];

#if DEBUG_SENSORS
  Serial.printf("L:%.1f C:%.1f R:%.1f | state:%d layer:%d refZ:%.1f\n",
                dL, dC, dR, (int)state, (int)layer, refZ);
#endif

  bool anyPresent = pL || pC || pR;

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
      // Step 1 Calibration: all 3 sensors inside comfort band (14-26 cm) for 1.0 s
      bool allInBand = inUnlockBand(dL) && inUnlockBand(dC) && inUnlockBand(dR);
      if (allInBand) {
        if (palmHoldStartMs == 0) {
          palmHoldStartMs = now;
        } else if (now - palmHoldStartMs >= PALM_HOLD_MS) {
          refZ = dC; // Latch reference zero
          state = STATE_UNLOCKED;
          layer = LAYER_NAVIGATE;
          palmHoldStartMs = 0;
          lastActivityMs = now;
          unlockGraceUntilMs = now + UNLOCK_GRACE_MS;
          Serial.printf("[STATE] UNLOCKED | refZ = %.1f cm | Layer = NAVIGATE\n", refZ);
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

      if (pL && !pR) {
        state = STATE_SWIPE_R_TRACK;
        swipeStartMs = now;
        sawCenter = pC;
      } else if (pR && !pL) {
        state = STATE_SWIPE_L_TRACK;
        swipeStartMs = now;
        sawCenter = pC;
      } else if (pC && !pL && !pR) {
        state = STATE_CENTER_HOLD;
        centerStartMs = now;
        baselineC = dC;
        minC = dC;
        downSamples = 0;
        tapDropped = false;
      }
      break;
    }

    case STATE_SWIPE_R_TRACK: {
      if (now - swipeStartMs > SWIPE_TIMEOUT_MS) {
        state = STATE_UNLOCKED;
        break;
      }
      if (pC) sawCenter = true;
      if (pR && sawCenter) {
        execSwipeRight();
        state = STATE_REPEAT_R;
        holdStartMs = now;
        lastRepeatMs = now;
      }
      break;
    }

    case STATE_SWIPE_L_TRACK: {
      if (now - swipeStartMs > SWIPE_TIMEOUT_MS) {
        state = STATE_UNLOCKED;
        break;
      }
      if (pC) sawCenter = true;
      if (pL && sawCenter) {
        execSwipeLeft();
        state = STATE_REPEAT_L;
        holdStartMs = now;
        lastRepeatMs = now;
      }
      break;
    }

    case STATE_REPEAT_R: {
      if (!pR) {
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
        break;
      }
      if ((now - holdStartMs >= REPEAT_ARM_MS) && (now - lastRepeatMs >= REPEAT_PERIOD_MS)) {
        execSwipeRight();
        lastRepeatMs = now;
      }
      break;
    }

    case STATE_REPEAT_L: {
      if (!pL) {
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
        break;
      }
      if ((now - holdStartMs >= REPEAT_ARM_MS) && (now - lastRepeatMs >= REPEAT_PERIOD_MS)) {
        execSwipeLeft();
        lastRepeatMs = now;
      }
      break;
    }

    case STATE_CENTER_HOLD: {
      if (!pC) {
        state = STATE_UNLOCKED;
        break;
      }

      if (dC < minC) minC = dC;
      if (dC <= baselineC - AIR_TAP_DROP_CM) {
        downSamples++;
        if (downSamples >= 2) tapDropped = true;
      }

      // Air Tap: drop >= 4 cm (2+ samples) & rebound >= 3 cm within 650 ms -> toggle layer
      if (tapDropped && (now - centerStartMs <= AIR_TAP_MAX_MS) && (dC >= minC + AIR_TAP_RETURN_CM)) {
        toggleLayer();
        state = STATE_UNLOCKED;
        returnSuppressUntilMs = now + RETURN_SUPPRESS_MS;
        break;
      }

      // Height Slider: steady over Center for 500 ms -> enter refZ-referenced Z control
      if (!tapDropped && (now - centerStartMs >= SLIDER_ARM_MS)) {
        if (fabsf(dC - baselineC) <= SLIDER_STEADY_TOL_CM) {
          state = STATE_SLIDER_ACTIVE;
          lastSliderEmitMs = now;
          clearSliderBuffer();
          Serial.printf("[STATE] SLIDER_ACTIVE (refZ = %.1f cm)\n", refZ);
        } else {
          centerStartMs = now;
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

      // Shift out the oldest buffered command (delayed by 3 frames = 180 ms)
      int8_t readyCmd = sliderBuf[0];
      for (uint8_t i = 0; i < SLIDER_EXIT_BUF_LEN - 1; i++) {
        sliderBuf[i] = sliderBuf[i + 1];
      }
      sliderBuf[SLIDER_EXIT_BUF_LEN - 1] = 0;

      if (readyCmd > 0) {
        execZDown();
      } else if (readyCmd < 0) {
        execZUp();
      }

      // Compute deltaZ relative to calibration refZ
      float deltaZ = dC - refZ;
      if (now - lastSliderEmitMs >= SLIDER_STEP_MS) {
        if (deltaZ <= -SLIDER_DEADBAND_CM) {
          sliderBuf[SLIDER_EXIT_BUF_LEN - 1] = 1;  // Hand down -> Zoom In / Scroll Down
          lastSliderEmitMs = now;
        } else if (deltaZ >= SLIDER_DEADBAND_CM) {
          sliderBuf[SLIDER_EXIT_BUF_LEN - 1] = -1; // Hand up -> Zoom Out / Scroll Up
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

  digitalWrite(TRIG_L, LOW);
  digitalWrite(TRIG_C, LOW);
  digitalWrite(TRIG_R, LOW);

  bleKeyboard.begin();
  Serial.println("Option A (3-Sensor Linear Bar) ready. Pair via Bluetooth as 'TouchlessBar_OptA'.");
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleMs < TDM_INTERVAL_MS) {
    return;
  }
  lastSampleMs = now;

  uint8_t trig = (nextSensorIdx == 0) ? TRIG_L : (nextSensorIdx == 1 ? TRIG_C : TRIG_R);
  uint8_t echo = (nextSensorIdx == 0) ? ECHO_L : (nextSensorIdx == 1 ? ECHO_C : ECHO_R);

  float d = readUltrasonicCM(trig, echo);
  distCM[nextSensorIdx]  = d;
  present[nextSensorIdx] = (d > 0.0f);

  nextSensorIdx = (nextSensorIdx + 1) % 3;

  if (nextSensorIdx == 0) {
    evaluateFrame(now);
  }
}
