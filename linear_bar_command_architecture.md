# Touchless Gesture Bar — Command-Execution Architecture (Phase 1)

> **Scope:** Pure hardware and command-execution architecture for controlling a digital screen (e.g., laptop image/document viewer) over **BLE HID**. Covers all 8 core navigation commands (**Zoom In/Out, Next/Previous, Pan Left/Right, Scroll Up/Down**) plus **Step 1 Reference-Zero Calibration (`refZ`)**.
>
> **Excluded for Phase 1:** Applications/use cases, multi-profile switching, LED, buzzer, and Edge AI.
>
> **Evaluation Plan:** Two candidate layouts (**Option A: 3-Sensor Linear Bar** and **Option B: 4-Sensor T-Bar**) are documented below for side-by-side hardware testing. Whichever proves more reliable in practice will be locked.

---

## 1. Core Sensing, Timing & Step 1 Calibration (`refZ`)

Both Option A and Option B share the same sensing and calibration pipeline on a **38-pin ESP32 DevKit** (USB `5 V` powered):

### Step 1: Calibration-Referenced Zero (`refZ`) on Unlock
Borrowed directly from the AEROMED calibration principle:
1. **Unlock (`Palm Hold`):** Hold a flat hand steadily above the bar for **1.0 s** inside the middle comfort band (**`14 cm – 26 cm`**).
2. **Zero-Reference Latch:** The instant the device unlocks, the ESP32 records the Center sensor height as **`refZ`**.
3. **Relative Z-Delta ($\Delta Z = d_C - \text{refZ}$):**
   - Hand moves **down** (closer to bar, $\Delta Z < -\text{deadband}$) → **Zoom In** (or Scroll Down in Option A Layer 1).
   - Hand moves **up** (farther from bar, $\Delta Z > +\text{deadband}$) → **Zoom Out** (or Scroll Up in Option A Layer 1).
   - Deadband: **`±2.5 cm`** around `refZ` so slight hand tremor doesn't trigger commands; step size: **`2.0 cm`** per command increment.
4. **Effect on Next / Previous Swipes:** **None.** Horizontal swipes (`L → C → R` and `R → C → L`) evaluate **sensor trigger sequence**, not exact height—so swiping works cleanly anywhere inside the active range band (`6 cm – 40 cm`) without needing to stay locked at `refZ`.

### Shared TDM Timing & Guard Rules
- **Active Sensing Band:** **`6 cm – 40 cm`** (gives ample vertical room both above and below a `14–26 cm` unlock height).
- **Time-Division Multiplexing (TDM):** Fire sensors sequentially **`20 ms`** apart so 40 kHz echoes never collide.
  - Option A (3 sensors): **`60 ms`** full frame (`~16.7 Hz`).
  - Option B (4 sensors): **`80 ms`** full frame (`~12.5 Hz`).
- **Non-Blocking Echo Timeout:** Always use `pulseIn(echoPin, HIGH, 4000)` (`4 ms` max wait ≈ `68 cm`) so open air never stalls the TDM schedule.
- **Anti-False-Trigger Guardrails:**
  - **Auto-Lock (`5.0 s`):** Returns to `LOCKED` after `5.0 s` with no hand in `6–40 cm`.
  - **Post-Unlock Grace (`400 ms`):** Ignores immediate hand shift right after `Palm Hold` unlock.
  - **Return-Stroke Suppression (`700 ms`):** Blocks opposite swipes immediately after a swipe so pulling your hand back doesn't undo the action.
  - **Slider Exit-Glitch Buffer (`3 frames`, ~`180–240 ms`):** Delays height-slider output by 3 frames and discards buffered steps the instant the hand exits range (`> 40 cm`).

---

## 2. Option A — 3-Sensor Linear Bar (`L — C — R`, 2-Layer Air-Tap Toggle)

Keeps the smallest footprint (**~21 × 5.5 × 3.5 cm**) and fastest frame rate (`60 ms`). Uses a quick **Air Tap** over `C` to toggle between **Layer 1 (Navigate)** and **Layer 2 (Inspect)** so each physical axis only handles one bidirectional command pair at a time.

### Physical Layout
```text
  [  Left (L)  ] <--- 8 cm ---> [ Center (C) ] <--- 8 cm ---> [  Right (R)  ]
```

### Wiring & Pinout (Option A)
| Sensor | ESP32 `TRIG` | ESP32 `ECHO` | Protection |
| :--- | :---: | :---: | :--- |
| **Left (`L`)** | `GPIO 25` | `GPIO 34` *(input-only)* | `1.2 kΩ` series + `2.2 kΩ` to GND (`~3.24 V`) |
| **Center (`C`)** | `GPIO 26` | `GPIO 35` *(input-only)* | `1.2 kΩ` series + `2.2 kΩ` to GND (`~3.24 V`) |
| **Right (`R`)** | `GPIO 27` | `GPIO 32` | `1.2 kΩ` series + `2.2 kΩ` to GND (`~3.24 V`) |
| **Power** | `VIN` (`5 V`) & `GND` | — | Verify `VIN ≥ 4.6 V` under USB load |

### Gesture-to-Command Mapping (Option A)
| Gesture | Detection Rule | Layer 1: Navigate *(Default)* | Layer 2: Inspect *(After Air Tap)* |
| :--- | :--- | :--- | :--- |
| **Palm Hold** | `L, C, R` steady in `14–26 cm` for `1.0 s` | **Unlock & latch `refZ`** | **Unlock & latch `refZ`** |
| **Swipe Right** | `L → C → R` within `550 ms` | **Next** | **Pan Right** |
| **Swipe Left** | `R → C → L` within `550 ms` | **Previous** | **Pan Left** |
| **Swipe & Hold** | End sensor (`R` or `L`) held `> 350 ms` | **Fast Next / Prev** (`180 ms` repeat) | **Continuous Pan Right / Left** |
| **Height Down (`ΔZ < 0`)** | Steady over `C` (`0.5 s`), then move down from `refZ` | **Scroll Down** | **Zoom In** |
| **Height Up (`ΔZ > 0`)** | Steady over `C` (`0.5 s`), then move up from `refZ` | **Scroll Up** | **Zoom Out** |
| **Air Tap** | Over `C`: drop `≥ 4 cm` (2+ samples) & rebound `≥ 3 cm` within `650 ms` | **Toggle → Layer 2 (Inspect)** | **Toggle → Layer 1 (Navigate)** |

> **Trade-off to test:** High sensor reliability and slim bar, *but* without an LED/buzzer there is no physical indicator on the bar showing whether Layer 1 or Layer 2 is active (check via Serial Monitor during testing).

---

## 3. Option B — 4-Sensor T-Bar (`L — C — R` + `Back`, Zero Hidden Modes)

Adds **1 extra HC-SR04 (`Back`)** behind `C` (`8 cm` away), providing all **3 physical spatial axes (`X`, `Y`, `Z`)**. Every one of the 8 commands has its own dedicated physical motion—**no mode toggle to remember** (major advantage when operating without an LED or buzzer).

### Physical Layout
```text
                         [  Back (B)  ]
                               |
                             8 cm
                               |
  [  Left (L)  ] <--- 8 cm ---> [ Center (C) ] <--- 8 cm ---> [  Right (R)  ]
```
- Approximate footprint: **~21 cm wide × 13.5 cm deep (at center stem) × 3.5 cm high**.

### Wiring & Pinout (Option B)
| Sensor | ESP32 `TRIG` | ESP32 `ECHO` | Protection |
| :--- | :---: | :---: | :--- |
| **Left (`L`)** | `GPIO 25` | `GPIO 34` *(input-only)* | `1.2 kΩ` series + `2.2 kΩ` to GND (`~3.24 V`) |
| **Center (`C`)** | `GPIO 26` | `GPIO 35` *(input-only)* | `1.2 kΩ` series + `2.2 kΩ` to GND (`~3.24 V`) |
| **Right (`R`)** | `GPIO 27` | `GPIO 32` | `1.2 kΩ` series + `2.2 kΩ` to GND (`~3.24 V`) |
| **Back (`B`)** | `GPIO 14` | `GPIO 33` | `1.2 kΩ` series + `2.2 kΩ` to GND (`~3.24 V`) |
| **Power** | `VIN` (`5 V`) & `GND` | — | Verify `VIN ≥ 4.6 V` under USB load |

### Gesture-to-Command Mapping (Option B — Modeless)
| # | Gesture | Detection Rule | Command Executed |
| :---: | :--- | :--- | :--- |
| **1** | **Palm Hold** | `L, C, R` steady in `14–26 cm` for `1.0 s` | **Unlock & latch `refZ`** |
| **2** | **Swipe Right** | `L → C → R` within `600 ms` | **Next** |
| **3** | **Swipe Left** | `R → C → L` within `600 ms` | **Previous** |
| **4** | **Side Hold (`R` or `L`)** | Hand held over `R` only or `L` only `> 350 ms` | **Pan Right / Pan Left** *(continuous while held)* |
| **5** | **Forward Swipe (`C → B`)** | Sequential `C` then `B` within `550 ms` | **Scroll Up** |
| **6** | **Backward Swipe (`B → C`)** | Sequential `B` then `C` within `550 ms` | **Scroll Down** |
| **7** | **Height Slider (`ΔZ` vs `refZ`)** | Steady over `C` (`0.5 s`), then Down (`ΔZ < 0`) / Up (`ΔZ > 0`) | **Zoom In** (Down) / **Zoom Out** (Up) |
| **8** | **Air Tap** | Over `C`: drop `≥ 4 cm` (2+ samples) & rebound `≥ 3 cm` within `650 ms` | **Reset Zoom** |

> **Trade-off to test:** Zero hidden modes and intuitive 3-axis mapping, *but* slightly deeper T-shaped footprint and `80 ms` TDM cycle (`12.5 Hz`)—verify in testing that `C ↔ B` swipes don't accidentally clip `L` or `R`.

---

## 4. State Machine & BLE HID Host Output

```mermaid
stateDiagram-v2
    [*] --> LOCKED
    LOCKED --> UNLOCKED: "Palm Hold (14-26cm, 1.0s) -> Latch refZ"
    UNLOCKED --> LOCKED: "No hand in 6-40cm for 5.0s"
    UNLOCKED --> X_SWIPE: "Edge L or R triggered"
    X_SWIPE --> COOLDOWN: "L->C->R or R->C->L (Next/Prev or Pan)"
    UNLOCKED --> Y_SWIPE: "[Option B] C->B or B->C (Scroll U/D)"
    Y_SWIPE --> COOLDOWN: "Emit Scroll Up/Down"
    UNLOCKED --> SIDE_HOLD: "[Option B] L or R held >350ms (Pan L/R)"
    SIDE_HOLD --> UNLOCKED: "Hand removed"
    UNLOCKED --> CENTER_EVAL: "Only Center (C) active"
    CENTER_EVAL --> COOLDOWN: "Air Tap (Option A: Toggle Layer | Option B: Reset Zoom)"
    CENTER_EVAL --> Z_SLIDER: "Steady >= 0.5s (compute deltaZ = dC - refZ)"
    Z_SLIDER --> UNLOCKED: "Hand exits (>40cm) -> discard 3-frame buffer"
    COOLDOWN --> UNLOCKED: "0.7s return-stroke suppression elapsed"
```

### Host BLE HID Key / Mouse Mapping
To distinguish **Scroll**, **Pan**, **Zoom**, and **Next/Prev** cleanly on a laptop without installing host software:
- **Recommended library:** **`ESP32-BLE-Combo`** (exposes both BLE Keyboard + BLE Mouse over one Bluetooth connection).
- **Fallback (Keyboard-only):** **`ESP32-BLE-Keyboard`**.

| Command | BLE-Combo *(Keyboard + Mouse)* | BLE-Keyboard Only *(Fallback)* |
| :--- | :--- | :--- |
| **Next / Previous** | `KEY_RIGHT_ARROW` / `KEY_LEFT_ARROW` | `KEY_RIGHT_ARROW` / `KEY_LEFT_ARROW` |
| **Zoom In / Zoom Out** | `Ctrl + '='` / `Ctrl + '-'` | `Ctrl + '='` / `Ctrl + '-'` |
| **Scroll Up / Scroll Down** | Mouse Wheel `+1` / `-1` | `KEY_UP_ARROW` / `KEY_DOWN_ARROW` |
| **Pan Left / Pan Right** | `Shift` + Mouse Wheel `+1` / `-1` *(or `Left/Right` when zoomed)* | `Shift + KEY_LEFT_ARROW` / `KEY_RIGHT_ARROW` *(app-dependent)* |
| **Reset Zoom** *(Option B)* | `Ctrl + '0'` | `Ctrl + '0'` |

---

## 5. Side-by-Side Test Plan (Option A vs. Option B)

Test both layouts on a breadboard before building the final enclosure, and lock the winner based on:
1. **Swipe Accuracy:** At least **45/50** clean `L → C → R` and `R → C → L` detections without return-stroke double-triggers.
2. **Calibration (`refZ`) Stability:** Unlock at `15 cm`, `20 cm`, and `25 cm` → verify downward motion reliably triggers **Zoom In**, upward motion triggers **Zoom Out**, and pulling the hand away triggers **0** exit spikes.
3. **Cross-Trigger Rate (Deciding Factor):**
   - In **Option A:** Check whether Air Tap cleanly toggles layers without misfiring Height Slider, and whether operating without a mode LED feels intuitive.
   - In **Option B:** Check whether `C ↔ B` vertical swipes cleanly separate from `L`/`R` pan holds and `Z` zoom at the `80 ms` TDM frame rate.
