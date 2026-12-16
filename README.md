# Touchless Screen Controller (CPS Lab Project)

A stationary, camera-free **4-sensor ultrasonic gesture bar** built with an **ESP32** and **Python (`PyAutoGUI`)**. It uses four **HC-SR04** sensors arranged in a T-layout (`Left, Center, Right, Back`) with Time-Division Multiplexing (`20 ms` per sensor) to recognize deliberate hand gestures and map them to screen navigation commands over USB Serial.

---

## Hardware Pinout (ESP32 + 4× HC-SR04)

> Connect `ECHO` pins through a `1.2 kΩ / 2.2 kΩ` (or `1 kΩ / 2 kΩ`) voltage divider to step `5 V` down to `~3.3 V`. Power all `VCC` pins from `VIN (5 V)` with a common `GND`.

| Sensor | `TRIG` Pin | `ECHO` Pin |
| :--- | :---: | :---: |
| **Left (`L`)** | `GPIO 19` | `GPIO 18` |
| **Center (`C`)** | `GPIO 26` | `GPIO 35` |
| **Right (`R`)** | `GPIO 25` | `GPIO 34` |
| **Back (`B`)** | `GPIO 14` | `GPIO 33` |

---

## Quick Start

### 1. Flash the ESP32
1. Open [esp32_usb_streamer/esp32_usb_streamer.ino](esp32_usb_streamer/esp32_usb_streamer.ino) in **Arduino IDE**.
2. Select your ESP32 board and COM port, then click **Upload**.
3. **Close Arduino Serial Monitor** so the COM port is free for Python.

### 2. Install Python Dependencies
```bash
pip install pyserial pyautogui
```

### 3. Run the Controller
Test in dry-run mode first (prints detected gestures without pressing keys):
```bash
python gesture_controller.py --dry-run
```
Run live to control the active window on your screen:
```bash
python gesture_controller.py
```
*(Optional: pass `--port COMx` if auto-detection doesn't select your ESP32 port.)*

---

## Gesture Controls

| Gesture | Action |
| :--- | :--- |
| **Palm Hold (`1.0 s` over `L, C, R`)** | Unlock & calibrate reference height (`refZ`) |
| **Swipe `L → C → R` / `R → C → L`** | Next / Previous (`Right` / `Left` Arrow) |
| **Hold `L` or `R` (`> 1.2 s`)** | Pan Left / Right (`Shift + Left/Right`) |
| **Swipe `C → B` / `B → C`** | Scroll Up / Down |
| **Height Slider (steady `C`, then Down/Up vs `refZ`)** | Zoom In / Out (`Ctrl + '='` / `Ctrl + '-'`) |
| **Air Tap over `C`** | Reset Zoom (`Ctrl + '0'`) |
