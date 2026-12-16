# Touchless Screen Controller

A camera-free, wearable-free hand gesture controller built for a Cyber-Physical Systems lab project. Ultrasonic sensors measure hand position, and a laptop turns it into keyboard and scroll commands.

```
3× HC-SR04 (L, C, R) → ESP32 → USB Serial (115200) → Python + PyAutoGUI
```

Intended for situations where touching the screen is inconvenient or unhygienic, such as viewing slides, documents or images.

## Hardware

- 38-pin ESP32 DevKit, powered over USB
- 3× HC-SR04 sensors in a row: Left, Center, Right
- One voltage divider per `ECHO` line: 1.2 kΩ in series, 2.2 kΩ to GND

| Sensor | TRIG | ECHO (through divider) |
|---|---|---|
| Left (L) | GPIO 19 | GPIO 18 |
| Center (C) | GPIO 26 | GPIO 35 |
| Right (R) | GPIO 25 | GPIO 34 |

Connect each sensor's `VCC` to `VIN` (5 V) and `GND` to the common ground.

> Do not use GPIO 27 or 32 on this board; they returned no readings in testing.

A fourth "Back" sensor (TRIG 14, ECHO 33) is no longer used by any gesture. The firmware still polls it, and it reads `-1.0` when unplugged.

## Repository layout

| File | Purpose |
|---|---|
| `esp32_usb_streamer/esp32_usb_streamer.ino` | Reads and filters the sensors, sends `DATA,L,C,R,B` frames |
| `gesture_controller.py` | Recognizes gestures and sends commands to the computer |

## Setup

You need Python 3.10 or newer and the Arduino IDE with the ESP32 board package.

1. Clone the repository:
   ```
   git clone https://github.com/Max-q09/touchless-screen-controller.git
   cd touchless-screen-controller
   ```
2. Install the Python packages:
   ```
   pip install pyserial pyautogui
   ```
3. Open the `.ino` file in the Arduino IDE, select **ESP32 Dev Module** and your COM port, then upload.
4. **Close the Serial Monitor.** Only one program can use the port at a time.

## Running

```
python gesture_controller.py --dry-run          # print commands only
python gesture_controller.py --dry-run --debug  # also print every sensor frame
python gesture_controller.py                    # control the computer
python gesture_controller.py --port COM5        # choose the port manually
```

Press `Ctrl+C` to stop. In a live run, commands go to the window in focus. Pushing the mouse pointer into a screen corner triggers PyAutoGUI's fail-safe.

## How to use

### 1. Unlock

Hold your hand flat over L, C and R, 14–26 cm high, for 1 second. When `[STATE] UNLOCKED` appears, take your hand away. The system locks again after 10 seconds with no hand detected.

### 2. Swipe

| Gesture | Movement | Command |
|---|---|---|
| Next | L → C → R, then lift out | Right Arrow |
| Previous | R → C → L, then lift out | Left Arrow |

The command fires after your hand leaves all sensors. Finish the swipe and lift out within 2.5 seconds.

### 3. Hold

Hold your hand still over one side sensor for about 1.2 seconds.

| Distance | Over L | Over R |
|---|---|---|
| 9 cm or less | Zoom In | Scroll Down |
| 10–20 cm | Pan Left | Pan Right |
| 21–40 cm | Zoom Out | Scroll Up |

- The action repeats while you hold.
- It stays locked even if your height changes. To switch, lift out and hold again.
- Readings between the ranges start nothing.
- Take your hand out before starting the next gesture.

## Tuning

Edit the constants at the top of `gesture_controller.py`.

| Constant | Default | Meaning |
|---|---|---|
| `SIDE_HOLD_ARM_S` | 1.2 | Hold time before the first action (s) |
| `REPEAT_S` | 1.5 | Gap between repeats (s) |
| `COOLDOWN_S` | 1.5 | Pause after Next/Previous (s) |
| `ZOOM_AMOUNT` | 1 | Scroll units per zoom step |
| `SCROLL_AMOUNT` | 3 | Scroll units per scroll step |
| `PAN_AMOUNT` | 3 | Scroll units per pan step |

On Windows, 120 units equal one mouse wheel notch, so increase the three amounts if the screen barely moves.

## Troubleshooting

| Problem | What to try |
|---|---|
| Cannot open the COM port | Close the Serial Monitor and check the port number |
| A sensor always reads `-1.0` | Check its wiring and divider; keep your hand within 2–40 cm |
| Hold does not start | Make sure only one side sensor sees your hand, and keep it still |
| Swipe is missed | Move a little slower, and lift out within 2.5 seconds |
| Unstable readings up close | Keep your hand at least 5 cm from the sensor |

## Limitations

- Ultrasonic sensors have a wide beam, so sensor spacing and tilt affect accuracy.
- Soft or steeply angled surfaces may not return an echo.
- A USB connection and the Python program are required.
