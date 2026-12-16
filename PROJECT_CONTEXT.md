# Project Master Context — Touchless Screen Controller (CPS Lab Project)

> **Purpose:** Single-file context handoff for AI agents and collaborators. Summarizes project background, current hardware/software architecture, established rules, known hardware quirks, and next steps.

---

## 1. Project Overview & Evolution

- **Course:** Cyber-Physical Systems (CPS)
- **Repository:** `https://github.com/Max-q09/touchless-screen-controller.git` (`main` branch)
- **Origin (`AEROMED` / `IDEA_AG`):** Evolved from a previous semester’s wearable medical gesture controller (ESP32 + MPU-6050 + HC-SR04 + Hall-effect magnet clutch + Raspberry Pi Pico Random Forest over Wi-Fi + Streamlit/`PyAutoGUI`).
- **CPS Pivot:** Replaced the wearable form factor (unsuitable for sterile OT use and tethered to a thumb magnet) with a **stationary, camera-free, wearable-free 4-sensor ultrasonic T-Bar** (`L, C, R, B`) controlling a laptop screen over USB Serial + `PyAutoGUI`.
- **Current Phase (Phase 1):** Deterministic rule-based command execution for a single digital-screen/viewer setup (**Next, Previous, Pan Left/Right, Scroll Up/Down, Zoom In/Out**). No Edge AI, no BLE HID, no LED/buzzer, and no multi-profile UI yet.

---

## 2. Repository Structure

| File | Role |
| :--- | :--- |
| `esp32_usb_streamer/esp32_usb_streamer.ino` | ESP32 firmware: `25 ms` TDM polling across `L, C, R, B` (`100 ms` full frame), `3-sample` median filter + `20.0 cm` spike rejection, streams `DATA,<dL>,<dC>,<dR>,<dB>` at `115200` baud |
| `gesture_controller.py` | Python backend (`pyserial` + `pyautogui`): 2-frame debounce, averaged `refZ` calibration, Rising-Edge Event Queue, `C↔B` dominance-shift fallback, Zoom hysteresis, and `IDEA_AG`-style `scroll(1..3)` execution |
| `README.md` | Quick-start guide, pinout, and gesture table |
| `.gitignore` | Ignores `__pycache__/`, `*.py[cod]`, `.vscode/`, `.DS_Store` |

---

## 3. Hardware Pinout & Known Quirks

- **Board:** 38-pin ESP32 DevKit, USB `5 V` powered (`VIN` → breadboard `5 V` rail, common `GND`).
- **Sensors:** 4× HC-SR04 ultrasonic sensors in a T-layout (`L — C — R` horizontal, `B` behind `C`).
- **Protection:** All `ECHO` lines use a **`1.2 kΩ` (series) + `2.2 kΩ` (to GND)** voltage divider (`~3.24 V` max into ESP32). `TRIG` lines are direct.

| Sensor | `TRIG` Pin | `ECHO` Pin | Notes |
| :--- | :---: | :---: | :--- |
| **Left (`L`)** | `GPIO 19` | `GPIO 18` | Moved here after `GPIO 27/32` failed on this board |
| **Center (`C`)** | `GPIO 26` | `GPIO 35` | `GPIO 35` is input-only |
| **Right (`R`)** | `GPIO 25` | `GPIO 34` | `GPIO 34` is input-only |
| **Back (`B`)** | `GPIO 14` | `GPIO 33` | — |

> [!WARNING]
> **Known Hardware Fault:** `GPIO 27` / `GPIO 32` on the user’s ESP32 board consistently returned `-1.0` across swapped sensors. **Do not** assign `TRIG`/`ECHO` back to `27` or `32`.

---

## 4. Established Signal-Processing & Gesture Rules

### ESP32 Filtering (`esp32_usb_streamer.ino`)
- **TDM Schedule:** `25 ms` per sensor (`L → C → R → B`), `100 ms` (`10 Hz`) per full frame.
- **Echo Timeout & Range:** `pulseIn(..., HIGH, 4000)` (`4 ms` max); active band **`6.0 – 40.0 cm`** (`-1.0` outside).
- **Median + Jump Rejection (ported from `IDEA_AG`):** `3` rapid samples (`3 ms` apart) → median → reject jumps `> 20.0 cm` between valid readings (`prevValid` resets to `-1.0` on out-of-range).

### Python State Machine (`gesture_controller.py`)
- **Presence Debounce:** `2` consecutive frames (`~200 ms`) to flip `ON`/`OFF`.
- **Unlock & `refZ` Calibration:** Hold `L, C, R` in **`14.0 – 26.0 cm`** for **`1.0 s`** → unlocks and sets `refZ` = **average of all `dC` readings** during that `1.0 s` hold.
- **Safety Timers:** `0.4 s` post-unlock grace, `10.0 s` inactivity auto-lock, `1.5 s` return-stroke cooldown after discrete commands, `2.0 s` console log interval.
- **Air Tap:** Intentionally **dropped** in Phase 1 to prevent collisions on `Center (C)`.

| Operation | Detection Rule | `PyAutoGUI` Output |
| :--- | :--- | :--- |
| **Next** | Rising-edge `L → C → R` within `2.5 s` (`tL < tC < tR`) | `press("right")` |
| **Previous** | Rising-edge `R → C → L` within `2.5 s` (`tR < tC < tL`) | `press("left")` |
| **Pan Left** | Hold `L` continuously `1.2 s` (`!pR`, `!pB`, `dL < dC` if `C` clips) | `shift + scroll(+3)` every `1.0 s` |
| **Pan Right** | Hold `R` continuously `1.2 s` (`!pL`, `!pB`, `dR < dC` if `C` clips) | `shift + scroll(-3)` every `1.0 s` |
| **Scroll Up** | Rising-edge `C → B` within `2.2 s`, OR `C` dominant (`dC <= dB`) shifting to `B` dominant (`dB < dC`) while both read | `scroll(+3)` |
| **Scroll Down** | Rising-edge `B → C` within `2.2 s`, OR `B` dominant (`dB < dC`) shifting to `C` dominant (`dC <= dB`) while both read | `scroll(-3)` |
| **Zoom In / Out** | Hold `C` dominant `1.2 s` (`!pB`, `dC <= dL, dR`) → `ZOOM_HYSTERESIS`: trigger **`±5.0 cm`**, release **`±3.0 cm`** around `refZ` (`deltaZ < 0` = In, `deltaZ > 0` = Out), 3-frame exit buffer | `ctrl + scroll(±1)` every `1.0 s` |

---

## 5. Current Status & Roadmap

### Verified Working
- All 4 sensors (`L, C, R, B`) stream clean distances over USB Serial.
- `Pan Left` and `Pan Right` verified working on hardware.
- `Scroll Up/Down` (`ZOOM_ARM_S = 1.20 s` + `C↔B` dominance shift) and `Zoom In/Out` (`±5.0 / ±3.0 cm` hysteresis) verified in Python dry-run simulation; awaiting live hardware confirmation.

### Planned Future Phases (Not Implemented Yet)
1. **Live Hardware Tuning:** Confirm `Scroll U/D`, `Zoom In/Out`, and `Next/Prev` alongside physical sensor spacing/tilt/baffle adjustments.
2. **Feedback & Multi-Profile:** Add Status LED, Active Buzzer, and capacitive touch pad (`GPIO 33` or free pin) for switching profiles (*Media/Kitchen/Accessibility*, *Clinical/Scan Viewer/Wet Lab*, *Slides/Browser/Sheet Music*).
3. **Wireless BLE HID:** Port finalized logic to `HijelHID_BLEKeyboard` (already installed in user’s Arduino libraries alongside `NimBLE-Arduino`) for zero-app Bluetooth control.
4. **Optional Edge AI:** Train a lightweight classifier on logged `(dL, dC, dR, dB)` time-series windows if needed.

---

## 6. Quick Commands & Agent Guidelines

- **Dry-run test:** `python gesture_controller.py --dry-run` (close Arduino Serial Monitor first).
- **Live run:** `python gesture_controller.py` (optional `--port COMx`).
- **Agent notes:** Keep changes minimal and demo-paced; preserve `IDEA_AG`’s `scroll(1..3)` + median/hysteresis patterns; never reassign sensors to `GPIO 27/32`.
