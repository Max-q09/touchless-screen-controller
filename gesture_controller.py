"""
Touchless T-Bar Backend Controller (Python + USB Serial + PyAutoGUI)
Classifies one gesture per hand entry/exit + IDEA_AG's averaged refZ
calibration, Schmitt-trigger hysteresis, and smooth scroll/zoom/pan commands.

Usage:
    python gesture_controller.py              # Auto-detect ESP32 COM port
    python gesture_controller.py --port COM5  # Specify COM port manually
    python gesture_controller.py --dry-run    # Print commands without pressing keys

Dependencies:
    pip install pyserial pyautogui
"""

import argparse
from collections import deque
import time
import serial
import serial.tools.list_ports
import pyautogui

pyautogui.FAILSAFE = True
pyautogui.PAUSE = 0.02

# ---------------- Demo-Safe Thresholds & Timing ----------------
BAUD_RATE = 115200

UNLOCK_MIN_CM = 14.0
UNLOCK_MAX_CM = 26.0

PALM_HOLD_S = 1.0         # Hold L, C, R in 14-26 cm for 1.0 s -> avg(dC) = refZ
AUTO_LOCK_S = 10.0        # Stay unlocked 10 s between gestures for easy demos
COOLDOWN_S = 1.5          # Cooldown after discrete swipes to block return stroke

X_SWIPE_TIMEOUT_S = 2.5   # Max window for L->C->R or R->C->L rising-edge sequence
SIDE_HOLD_ARM_S = 1.0    # Hold L or R continuously for 1.0 s to start panning

PAN_MIN_CM, PAN_MAX_CM = 10.0, 20.0   # inclusive: Pan
CLOSE_MAX_CM, FAR_MIN_CM = 9.0, 21.0  # <=9: Zoom In / Scroll Down; >=21: Zoom Out / Scroll Up
HOLD_STEADY_FRAMES = 5    # last 5 readings must agree on the height zone
REPEAT_S = 0.75           # held action repeats every 0.75 s

# IDEA_AG PyAutoGUI step sizes
ZOOM_AMOUNT = 5
SCROLL_AMOUNT = 30
PAN_AMOUNT = 15

DEBOUNCE_FRAMES = 2       # Require 2 consecutive frames to confirm sensor presence
LOG_INTERVAL_S = 2.00     # Print 1 sensor reading line every 2.0 s

SENSOR_NAMES = ("L", "C", "R", "B")


# ---------------- OS Command Execution (IDEA_AG PyAutoGUI) ----------------
class CommandExecutor:
    def __init__(self, dry_run: bool = False):
        self.dry_run = dry_run

    def next_item(self):
        print("[CMD] NEXT -> Right Arrow")
        if not self.dry_run:
            pyautogui.press("right")

    def prev_item(self):
        print("[CMD] PREV -> Left Arrow")
        if not self.dry_run:
            pyautogui.press("left")

    def pan_right(self):
        print(f"[CMD] PAN RIGHT -> Shift + Scroll(-{PAN_AMOUNT})")
        if not self.dry_run:
            try:
                pyautogui.keyDown("shift")
                pyautogui.scroll(-PAN_AMOUNT)
            finally:
                pyautogui.keyUp("shift")

    def pan_left(self):
        print(f"[CMD] PAN LEFT -> Shift + Scroll(+{PAN_AMOUNT})")
        if not self.dry_run:
            try:
                pyautogui.keyDown("shift")
                pyautogui.scroll(PAN_AMOUNT)
            finally:
                pyautogui.keyUp("shift")

    def scroll_up(self):
        print(f"[CMD] SCROLL UP -> Scroll(+{SCROLL_AMOUNT})")
        if not self.dry_run:
            pyautogui.scroll(SCROLL_AMOUNT)

    def scroll_down(self):
        print(f"[CMD] SCROLL DOWN -> Scroll(-{SCROLL_AMOUNT})")
        if not self.dry_run:
            pyautogui.scroll(-SCROLL_AMOUNT)

    def zoom_in(self):
        print(f"[CMD] ZOOM IN (L closer) -> Ctrl + Scroll(+{ZOOM_AMOUNT})")
        if not self.dry_run:
            try:
                pyautogui.keyDown("ctrl")
                pyautogui.scroll(ZOOM_AMOUNT)
            finally:
                pyautogui.keyUp("ctrl")

    def zoom_out(self):
        print(f"[CMD] ZOOM OUT (L farther) -> Ctrl + Scroll(-{ZOOM_AMOUNT})")
        if not self.dry_run:
            try:
                pyautogui.keyDown("ctrl")
                pyautogui.scroll(-ZOOM_AMOUNT)
            finally:
                pyautogui.keyUp("ctrl")


# ---------------- State Machine ----------------
class TBarController:
    def __init__(self, executor: CommandExecutor):
        self.cmd = executor
        self.state = "LOCKED"
        self.ref_z = 20.0

        # 2-frame presence debounce + continuous hold timers
        self.on_streak = [0, 0, 0, 0]
        self.off_streak = [0, 0, 0, 0]
        self.present = [False, False, False, False]
        self.prev_present = [False, False, False, False]
        self.hold_start = [None, None, None, None]

        # Multi-sample calibration buffer for refZ
        self.palm_hold_start = None
        self.ref_samples = []

        self.last_activity = time.monotonic()
        self.cooldown_until = 0.0
        self.recent = [deque(maxlen=HOLD_STEADY_FRAMES) for _ in range(4)]
        self.hold_sensor, self.hold_action, self.last_repeat = 0, None, 0.0

        self.last_log_time = 0.0

        # One "episode" = hand enters the field until it fully leaves
        self.onset = {}            # sensor name -> time first seen in this episode
        self.wait_clear = False    # ignore everything until the hand is removed

    def _update_presence(self, dists, now):
        self.prev_present = list(self.present)
        for i, d in enumerate(dists):
            if d > 0:
                self.recent[i].append(d)
                self.on_streak[i] += 1
                self.off_streak[i] = 0
                if self.on_streak[i] >= DEBOUNCE_FRAMES:
                    self.present[i] = True
            else:
                self.off_streak[i] += 1
                self.on_streak[i] = 0
                if self.off_streak[i] >= DEBOUNCE_FRAMES:
                    self.present[i] = False
                    self.recent[i].clear()

            if self.present[i] and not self.prev_present[i]:
                self.hold_start[i] = now
            elif not self.present[i]:
                self.hold_start[i] = None

    @staticmethod
    def _in_unlock_band(d):
        return UNLOCK_MIN_CM <= d <= UNLOCK_MAX_CM

    def _reset_to_unlocked(self, now, cooldown_s=0.0):
        self.state = "UNLOCKED"
        self.onset.clear()
        self.wait_clear = True
        self.hold_start = [None, None, None, None]
        if cooldown_s > 0:
            self.cooldown_until = now + cooldown_s

    def _classify(self):
        """Decide ONE swipe from a finished episode. Sideways beats front/back."""
        o = self.onset
        if "L" in o or "R" in o:
            if "L" in o and "C" in o and "R" in o:
                if o["L"] <= o["C"] <= o["R"] and o["L"] < o["R"]:
                    return self.cmd.next_item
                if o["R"] <= o["C"] <= o["L"] and o["R"] < o["L"]:
                    return self.cmd.prev_item
            return None            # touched a side sensor: never a scroll
        return None

    def _zone(self, i):
        """Height zone of the last few readings: 'near', 'closer', 'farther' or None."""
        if len(self.recent[i]) < HOLD_STEADY_FRAMES:
            return None
        zones = set()
        for d in self.recent[i]:
            if PAN_MIN_CM <= d <= PAN_MAX_CM:
                zones.add("near")
            elif d <= CLOSE_MAX_CM:
                zones.add("closer")
            elif d >= FAR_MIN_CM:
                zones.add("farther")
            else:
                zones.add(None)
        return zones.pop() if len(zones) == 1 else None

    def step(self, dists, now=None):
        now = time.monotonic() if now is None else now
        self._update_presence(dists, now)
        dL, dC, dR, dB = dists
        pL, pC, pR, pB = self.present

        if now - self.last_log_time >= LOG_INTERVAL_S:
            print(f"Sensors L:{dL:5.1f} C:{dC:5.1f} R:{dR:5.1f} B:{dB:5.1f} | {self.state} | refZ:{self.ref_z:.1f}")
            self.last_log_time = now

        any_present = pL or pC or pR or pB
        if any_present and self.state != "LOCKED":
            self.last_activity = now

        if self.state != "LOCKED" and (now - self.last_activity >= AUTO_LOCK_S):
            self.state = "LOCKED"
            self.palm_hold_start = None
            self.ref_samples.clear()
            print("[STATE] LOCKED (10s inactivity)")
            return

        if self.state == "LOCKED":
            if self._in_unlock_band(dL) and self._in_unlock_band(dC) and self._in_unlock_band(dR):
                if self.palm_hold_start is None:
                    self.palm_hold_start = now
                    self.ref_samples = [dC]
                else:
                    self.ref_samples.append(dC)
                    if now - self.palm_hold_start >= PALM_HOLD_S:
                        self.ref_z = sum(self.ref_samples) / len(self.ref_samples)
                        n_samples = len(self.ref_samples)
                        self._reset_to_unlocked(now)
                        self.palm_hold_start = None
                        self.ref_samples.clear()
                        self.last_activity = now
                        print(f"[STATE] UNLOCKED | refZ = {self.ref_z:.1f} cm (avg of {n_samples} samples)")
            else:
                self.palm_hold_start = None
                self.ref_samples.clear()

        elif self.state == "UNLOCKED":
            if not any_present:
                if not self.wait_clear and self.onset and now >= self.cooldown_until:
                    first = min(self.onset.values())
                    action = self._classify()
                    if action and now - first <= X_SWIPE_TIMEOUT_S:
                        action()
                        self.cooldown_until = now + COOLDOWN_S
                self.onset.clear()
                self.wait_clear = False
                return

            if self.wait_clear or now < self.cooldown_until:
                self.wait_clear = True   # return stroke must leave the field first
                return

            for i, name in enumerate(SENSOR_NAMES):
                if self.present[i]:
                    self.onset.setdefault(name, now)
            seen = self.onset

            sides = (
                (0, "R", pL, dL, {"near": self.cmd.pan_left,
                                  "closer": self.cmd.zoom_in,
                                  "farther": self.cmd.zoom_out}),
                (2, "L", pR, dR, {"near": self.cmd.pan_right,
                                  "closer": self.cmd.scroll_down,
                                  "farther": self.cmd.scroll_up}),
            )
            for i, other, on, d, actions in sides:
                if not on or other in seen or (pC and not 0 < d < dC):
                    continue
                if self.hold_start[i] is None or now - self.hold_start[i] < SIDE_HOLD_ARM_S:
                    continue
                zone = self._zone(i)
                if zone:
                    self.state = "HOLD"
                    self.hold_sensor, self.hold_action = i, actions[zone]  # locked
                    self.hold_action()
                    self.last_repeat = now
                    break

        elif self.state == "HOLD":
            i = self.hold_sensor
            if not self.present[i]:
                self._reset_to_unlocked(now)
            elif dists[i] > 0 and now - self.last_repeat >= REPEAT_S:
                self.hold_action()
                self.last_repeat = now


# ---------------- Serial Port Discovery & Main Loop ----------------
def find_esp32_port() -> str | None:
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = f"{p.description} {p.manufacturer}".lower()
        if any(k in desc for k in ("cp210", "ch340", "ch910", "usb serial", "uart", "esp32")):
            return p.device
    return ports[0].device if ports else None


def main():
    parser = argparse.ArgumentParser(description="Touchless T-Bar USB Serial Backend")
    parser.add_argument("--port", help="Serial port (e.g. COM5). Auto-detects if omitted.")
    parser.add_argument("--dry-run", action="store_true", help="Log commands without sending OS keys.")
    parser.add_argument("--debug", action="store_true", help="Print every sensor frame.")
    args = parser.parse_args()
    if args.debug:
        global LOG_INTERVAL_S
        LOG_INTERVAL_S = 0.0

    port = args.port or find_esp32_port()
    if not port:
        print("Error: No serial port found. Plug in the ESP32 and pass --port COMx.")
        return

    print(f"Connecting to ESP32 on {port} @ {BAUD_RATE} baud (dry_run={args.dry_run})...")
    controller = TBarController(CommandExecutor(dry_run=args.dry_run))

    with serial.Serial(port, BAUD_RATE, timeout=0.5) as ser:
        print("Connected! Waiting for DATA,L,C,R,B frames... (Ctrl+C to exit)")
        try:
            while True:
                raw = ser.readline().decode("utf-8", errors="ignore").strip()
                if not raw.startswith("DATA,"):
                    continue
                parts = raw.split(",")
                if len(parts) != 5:
                    continue
                try:
                    dists = [float(x) for x in parts[1:5]]
                except ValueError:
                    continue
                controller.step(dists)
        except KeyboardInterrupt:
            print("\nStopped cleanly.")


if __name__ == "__main__":
    main()
