# Pin Connections & Breadboard Wiring Guide (Option A & Option B)

> **Applies to:** 38-pin ESP32 DevKit + HC-SR04 Ultrasonic Sensors (no LED, no buzzer, USB `5 V` powered).
> **Resistor rule (Critical):** Every HC-SR04 `ECHO` pin outputs `5 V`, while ESP32 GPIOs are `3.3 V` max. **Never connect `ECHO` directly to an ESP32 pin.**

---

## 1. Parts Needed for Breadboard Setup

| Component | Option A (3-Sensor Linear) | Option B (4-Sensor T-Bar) | Notes |
| :--- | :---: | :---: | :--- |
| **ESP32 DevKit (38-pin)** | 1 | 1 | Powered via USB cable |
| **HC-SR04 Ultrasonic Sensor** | 3 (`L, C, R`) | 4 (`L, C, R, B`) | Facing straight up, `8 cm` spacing |
| **1.2 kΩ Resistors** *(or 1 kΩ)* | 3 | 4 | Top leg of each `ECHO` voltage divider |
| **2.2 kΩ Resistors** *(or 2 kΩ)* | 3 | 4 | Bottom leg of each `ECHO` voltage divider |
| **830-Point Breadboard** | 1–2 | 1–2 | Use 2 side-by-side if ESP32 leaves only 1 row on both sides |
| **Jumper Wires** (M-M & M-F) | ~18 | ~24 | M-F wires make it easy to position HC-SR04 sensors `8 cm` apart |

> **Voltage Divider Math:**
> - `1.2 kΩ` + `2.2 kΩ` → $5\,\text{V} \times \frac{2.2}{1.2 + 2.2} = 3.24\,\text{V}$ *(recommended)*
> - `1.0 kΩ` + `2.0 kΩ` → $5\,\text{V} \times \frac{2.0}{1.0 + 2.0} = 3.33\,\text{V}$ *(also safe)*

---

## 2. How to Wire ONE Voltage Divider on a Breadboard

Repeat this exact 3-point divider block for every sensor’s `ECHO` pin:

```text
   HC-SR04 ECHO (5V) ────► [ Row X ] ──[ 1.2 kΩ ]──► [ Row Y ] ──► ESP32 ECHO GPIO (3.24V)
                                                         │
                                                    [ 2.2 kΩ ]
                                                         │
                                                         ▼
                                                  Blue GND Rail (0V)
```

- **Row X:** Connects the jumper wire from `HC-SR04 ECHO` to one leg of the `1.2 kΩ` resistor.
- **Row Y (Divider Node):** Connects the other leg of the `1.2 kΩ` resistor, one leg of the `2.2 kΩ` resistor, **and** the jumper wire going to the ESP32 `ECHO` pin.
- **GND Rail:** Connects the other leg of the `2.2 kΩ` resistor directly to the breadboard’s blue `(-)` ground rail.

---

## 3. ESP32 Breadboard Placement Tip

On a standard **38-pin ESP32 DevKit** (USB port pointing **down**), all pins used by **both Option A and Option B** sit in a single contiguous block on the **LEFT** header side (`34, 35, 32, 33, 25, 26, 27, 14, GND, VIN/5V`):

```text
          ┌─────────────────────────┐
  3V3  ── │ 1                    38 │ ── GND
  EN   ── │ 2                    37 │ ── GPIO 23
  VP   ── │ 3                    36 │ ── GPIO 22
  VN   ── │ 4                    35 │ ── TX0
 *34*  ── │ 5  ◄── ECHO_L        34 │ ── RX0
 *35*  ── │ 6  ◄── ECHO_C        33 │ ── GPIO 21
 *32*  ── │ 7  ◄── ECHO_R        32 │ ── GPIO 19
 *33*  ── │ 8  ◄── ECHO_B (Opt B)31 │ ── GPIO 18
 *25*  ── │ 9  ──► TRIG_L        30 │ ── GPIO 5
 *26*  ── │10  ──► TRIG_C        29 │ ── GPIO 17
 *27*  ── │11  ──► TRIG_R        28 │ ── GPIO 16
 *14*  ── │12  ──► TRIG_B (Opt B)27 │ ── GPIO 4
  12   ── │13                    26 │ ── GPIO 0
 *GND* ── │14  ──► Blue (-) Rail 25 │ ── GPIO 2
  13   ── │15                    24 │ ── GPIO 15
  D2   ── │16                    23 │ ── D1
  D3   ── │17                    22 │ ── D0
  CMD  ── │18                    21 │ ── CLK
 *VIN* ── │19  ──► Red (+) Rail  20 │ ── GND
          └────────[ USB ]──────────┘
```

- **Breadboard Seating:** Place the ESP32 straddling the center channel with its **left-hand pin column** (`34, 35, 32, 33, 25, 26, 27, 14, GND, VIN`) positioned on the side that has open breadboard holes (or straddle two breadboards snapped together so you have 4–5 open holes per pin).
- **Verify silkscreen labels** on your physical board—some 30-pin ESP32 boards shift `VIN`/`5V` and `GND` slightly.

---

## 4. Option A — 3-Sensor Linear Bar (`L — C — R`) Connections

### Complete Pin Table (Option A)
| Sensor | Sensor Pin | Breadboard / Resistor Path | ESP32 Pin |
| :--- | :--- | :--- | :--- |
| **Power Bus** | — | ESP32 `VIN (5V)` → Red `(+)` Power Rail | `VIN (5V)` |
| **Ground Bus** | — | ESP32 `GND` → Blue `(-)` Ground Rail | `GND` |
| **Left (`L`)** | `VCC` | Direct to Red `(+)` `5 V` Rail | `VIN (5V)` |
| **Left (`L`)** | `GND` | Direct to Blue `(-)` `GND` Rail | `GND` |
| **Left (`L`)** | `TRIG` | Direct wire | `GPIO 25` |
| **Left (`L`)** | `ECHO` | `ECHO_L` → `1.2 kΩ` → Node L (`2.2 kΩ` to `GND`) → ESP32 | `GPIO 34` *(input-only)* |
| **Center (`C`)** | `VCC` | Direct to Red `(+)` `5 V` Rail | `VIN (5V)` |
| **Center (`C`)** | `GND` | Direct to Blue `(-)` `GND` Rail | `GND` |
| **Center (`C`)** | `TRIG` | Direct wire | `GPIO 26` |
| **Center (`C`)** | `ECHO` | `ECHO_C` → `1.2 kΩ` → Node C (`2.2 kΩ` to `GND`) → ESP32 | `GPIO 35` *(input-only)* |
| **Right (`R`)** | `VCC` | Direct to Red `(+)` `5 V` Rail | `VIN (5V)` |
| **Right (`R`)** | `GND` | Direct to Blue `(-)` `GND` Rail | `GND` |
| **Right (`R`)** | `TRIG` | Direct wire | `GPIO 27` |
| **Right (`R`)** | `ECHO` | `ECHO_R` → `1.2 kΩ` → Node R (`2.2 kΩ` to `GND`) → ESP32 | `GPIO 32` |

### Breadboard Layout Map (Option A)
```text
  Red (+) 5V Rail   ════╦═════════════╦═════════════╦═══════════◄── ESP32 VIN
  Blue (-) GND Rail ════╬═════════════╬═════════════╬═══╦═══╦═══◄── ESP32 GND
                        │             │             │   │   │
                  [ Sensor L ]  [ Sensor C ]  [ Sensor R ]
                   (8 cm left)    (center)    (8 cm right)
                    TRIG  ECHO    TRIG  ECHO    TRIG  ECHO
                     │     │       │     │       │     │
                     │  [1.2k]     │  [1.2k]     │  [1.2k]
                     │     ├──2.2k─┼──(GND)      │     │
                     │     │       │     ├──2.2k─┼──(GND)
                     │     │       │     │       │     ├──2.2k──(GND)
                     ▼     ▼       ▼     ▼       ▼     ▼
                   GP25  GP34    GP26  GP35    GP27  GP32
```

---

## 5. Option B — 4-Sensor T-Bar (`L — C — R` + `Back`) Connections

Option B keeps **100% of Option A’s wiring unchanged** and simply adds the 4th sensor (**Back `B`**) positioned `8 cm` directly behind **Center `C`**.

### Additional Pin Table (Add to Option A)
| Sensor | Sensor Pin | Breadboard / Resistor Path | ESP32 Pin |
| :--- | :--- | :--- | :--- |
| **Back (`B`)** | `VCC` | Direct to Red `(+)` `5 V` Rail | `VIN (5V)` |
| **Back (`B`)** | `GND` | Direct to Blue `(-)` `GND` Rail | `GND` |
| **Back (`B`)** | `TRIG` | Direct wire | `GPIO 14` |
| **Back (`B`)** | `ECHO` | `ECHO_B` → `1.2 kΩ` → Node B (`2.2 kΩ` to `GND`) → ESP32 | `GPIO 33` |

### Physical & Breadboard Layout Map (Option B)
```text
                           [ Sensor B (Back) ]
                            (8 cm behind C)
                             VCC  GND  TRIG  ECHO
                              │    │    │     │
                            (5V) (GND)  │  [1.2k]
                                        │     ├──[2.2k]──► Blue (-) GND Rail
                                        ▼     ▼
                                      GP14  GP33

  [ Sensor L ] <── 8 cm ──> [ Sensor C ] <── 8 cm ──> [ Sensor R ]
   TRIG: GP25                TRIG: GP26                TRIG: GP27
   ECHO: GP34 (div)          ECHO: GP35 (div)          ECHO: GP32 (div)
```

---

## 6. Pre-Power Verification Checklist

Before plugging in the USB cable to your ESP32:
1. **Check Power Polarity:** Confirm Red `(+)` rail goes **only** to `ESP32 VIN` and each HC-SR04 `VCC`, and Blue `(-)` rail goes to `ESP32 GND`, each HC-SR04 `GND`, and the bottom leg of every `2.2 kΩ` resistor.
2. **Double-Check Dividers:** Confirm NO `HC-SR04 ECHO` wire bypasses the `1.2 kΩ` resistor into an ESP32 pin.
3. **Check `VIN` Under Load:** After plugging in USB, measure `VIN` to `GND` with a multimeter. If it reads `< 4.5 V`, try a shorter USB cable or a powered USB port/adapter (HC-SR04 sensors get noisy below `4.5 V`).
4. **Screen Sensors First:** Set `#define DEBUG_SENSORS 1` in either `.ino` sketch and open Serial Monitor at **`115200` baud** to confirm every sensor reports clean distances (`6–40 cm`) and `-1.0` in open air without freezing.
