"""
Touchless T-Bar Backend Controller (Python + USB Serial + PyAutoGUI)
No UI, no Bluetooth required—reads DATA,L,C,R,B from ESP32 over USB Serial
and executes slow, demo-safe OS commands via PyAutoGUI.

Usage:
    python gesture_controller.py              # Auto-detect ESP32 COM port
    python gesture_controller.py --port COM5  # Specify COM port manually
    python gesture_controller.py --dry-run    # Print commands without pressing keys

Dependencies:
    pip install pyserial pyautogui
"""

import argparse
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

PALM_HOLD_S = 1.0         # Hold L, C, R in 14-26 cm for 1.0 s to unlock + latch refZ
AUTO_LOCK_S = 10.0        # Stay unlocked 10 s between gestures for easy demos
UNLOCK_GRACE_S = 0.4      # Ignore initial hand shift right after unlock
COOLDOWN_S = 2.0          # 2.0 s cooldown between commands

X_SWIPE_TIMEOUT_S = 2.5   # Up to 2.5 s for deliberate L->C->R or R->C->L swipe
Y_SWIPE_TIMEOUT_S = 2.2   # Up to 2.2 s for deliberate C->B or B->C swipe
SIDE_HOLD_ARM_S = 1.2     # Hold over L or R alone for 1.2 s to start panning
PAN_CADENCE_S = 1.50      # 1 pan step every 1.5 s (slow & controllable)

SLIDER_ARM_S = 1.00       # Steady over C for 1.0 s to arm Height Slider (Zoom)
SLIDER_STEADY_TOL_CM = 3.0
SLIDER_DEADBAND_CM = 4.0  # +/- 4.0 cm neutral zone around refZ
SLIDER_CADENCE_S = 1.50   # 1 zoom step every 1.5 s (slow & controllable)
SLIDER_EXIT_BUF_LEN = 3   # 3 frames (~240 ms) exit-glitch delay buffer

AIR_TAP_MAX_S = 0.80      # Max window for drop-and-return Air Tap
AIR_TAP_DROP_CM = 4.0
AIR_TAP_RETURN_CM = 3.0

DEBOUNCE_FRAMES = 2       # Require 2 consecutive frames to confirm sensor presence
LOG_INTERVAL_S = 2.00     # Print 1 sensor reading line every 2.0 s


# ---------------- OS Command Execution (PyAutoGUI) ----------------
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
        print("[CMD] PAN RIGHT -> Shift + Right")
        if not self.dry_run:
            pyautogui.hotkey("shift", "right")

    def pan_left(self):
        print("[CMD] PAN LEFT -> Shift + Left")
        if not self.dry_run:
            pyautogui.hotkey("shift", "left")

    def scroll_up(self):
        print("[CMD] SCROLL UP -> Wheel +200")
        if not self.dry_run:
            pyautogui.scroll(200)

    def scroll_down(self):
        print("[CMD] SCROLL DOWN -> Wheel -200")
        if not self.dry_run:
            pyautogui.scroll(-200)

    def zoom_in(self):
        print("[CMD] ZOOM IN (deltaZ < 0) -> Ctrl + '='")
        if not self.dry_run:
            pyautogui.hotkey("ctrl", "=")

    def zoom_out(self):
        print("[CMD] ZOOM OUT (deltaZ > 0) -> Ctrl + '-'")
        if not self.dry_run:
            pyautogui.hotkey("ctrl", "-")

    def reset_zoom(self):
        print("[CMD] RESET ZOOM (Air Tap) -> Ctrl + '0'")
        if not self.dry_run:
            pyautogui.hotkey("ctrl", "0")


# ---------------- State Machine ----------------
class TBarController:
    def __init__(self, executor: CommandExecutor):
        self.cmd = executor
        self.state = "LOCKED"
        self.ref_z = 20.0

        # 2-frame presence debounce counters
        self.on_streak = [0, 0, 0, 0]
        self.off_streak = [0, 0, 0, 0]
        self.present = [False, False, False, False]

        self.palm_hold_start = None
        self.last_activity = time.monotonic()
        self.unlock_grace_until = 0.0
        self.cooldown_until = 0.0

        self.gesture_start = 0.0
        self.saw_center = False
        self.last_pan_time = 0.0

        self.baseline_c = 0.0
        self.min_c = 0.0
        self.down_samples = 0
        self.tap_dropped = False

        self.last_slider_emit = 0.0
        self.slider_buf = [0] * SLIDER_EXIT_BUF_LEN
        self.last_log_time = 0.0

    def _update_presence(self, dists):
        for i, d in enumerate(dists):
            if d > 0:
                self.on_streak[i] += 1
                self.off_streak[i] = 0
                if self.on_streak[i] >= DEBOUNCE_FRAMES:
                    self.present[i] = True
            else:
                self.off_streak[i] += 1
                self.on_streak[i] = 0
                if self.off_streak[i] >= DEBOUNCE_FRAMES:
                    self.present[i] = False

    @staticmethod
    def _in_unlock_band(d):
        return UNLOCK_MIN_CM <= d <= UNLOCK_MAX_CM

    def _clear_slider_buf(self):
        self.slider_buf = [0] * SLIDER_EXIT_BUF_LEN

    def step(self, dists):
        now = time.monotonic()
        self._update_presence(dists)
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
            self._clear_slider_buf()
            print("[STATE] LOCKED (10s inactivity)")
            return

        if self.state == "LOCKED":
            if self._in_unlock_band(dL) and self._in_unlock_band(dC) and self._in_unlock_band(dR):
                if self.palm_hold_start is None:
                    self.palm_hold_start = now
                elif now - self.palm_hold_start >= PALM_HOLD_S:
                    self.ref_z = dC
                    self.state = "UNLOCKED"
                    self.palm_hold_start = None
                    self.last_activity = now
                    self.unlock_grace_until = now + UNLOCK_GRACE_S
                    print(f"[STATE] UNLOCKED | refZ = {self.ref_z:.1f} cm")
            else:
                self.palm_hold_start = None

        elif self.state == "UNLOCKED":
            if now < self.unlock_grace_until or now < self.cooldown_until:
                return

            if pL and not pR and not pB:
                self.state = "LEFT_ACTIVE"
                self.gesture_start = now
                self.saw_center = pC
            elif pR and not pL and not pB:
                self.state = "RIGHT_ACTIVE"
                self.gesture_start = now
                self.saw_center = pC
            elif pB and not pL and not pR and not pC:
                self.state = "BACK_TRACK"
                self.gesture_start = now
            elif pC and not pL and not pR and not pB:
                self.state = "CENTER_EVAL"
                self.gesture_start = now
                self.baseline_c = dC
                self.min_c = dC
                self.down_samples = 0
                self.tap_dropped = False

        elif self.state == "LEFT_ACTIVE":
            if pC:
                self.saw_center = True

            if pR and self.saw_center and (now - self.gesture_start <= X_SWIPE_TIMEOUT_S):
                self.cmd.next_item()
                self.state = "UNLOCKED"
                self.cooldown_until = now + COOLDOWN_S
            elif pL and not pC and not pR and not self.saw_center and (now - self.gesture_start >= SIDE_HOLD_ARM_S):
                self.state = "PAN_LEFT"
                self.cmd.pan_left()
                self.last_pan_time = now
            elif now - self.gesture_start > X_SWIPE_TIMEOUT_S:
                self.state = "UNLOCKED"

        elif self.state == "RIGHT_ACTIVE":
            if pC:
                self.saw_center = True

            if pL and self.saw_center and (now - self.gesture_start <= X_SWIPE_TIMEOUT_S):
                self.cmd.prev_item()
                self.state = "UNLOCKED"
                self.cooldown_until = now + COOLDOWN_S
            elif pR and not pC and not pL and not self.saw_center and (now - self.gesture_start >= SIDE_HOLD_ARM_S):
                self.state = "PAN_RIGHT"
                self.cmd.pan_right()
                self.last_pan_time = now
            elif now - self.gesture_start > X_SWIPE_TIMEOUT_S:
                self.state = "UNLOCKED"

        elif self.state == "PAN_LEFT":
            if not pL:
                self.state = "UNLOCKED"
                self.cooldown_until = now + 0.4
            elif now - self.last_pan_time >= PAN_CADENCE_S:
                self.cmd.pan_left()
                self.last_pan_time = now

        elif self.state == "PAN_RIGHT":
            if not pR:
                self.state = "UNLOCKED"
                self.cooldown_until = now + 0.4
            elif now - self.last_pan_time >= PAN_CADENCE_S:
                self.cmd.pan_right()
                self.last_pan_time = now

        elif self.state == "BACK_TRACK":
            if now - self.gesture_start > Y_SWIPE_TIMEOUT_S:
                self.state = "UNLOCKED"
            elif pC:
                self.cmd.scroll_down()
                self.state = "UNLOCKED"
                self.cooldown_until = now + COOLDOWN_S

        elif self.state == "CENTER_EVAL":
            if pB and (now - self.gesture_start <= Y_SWIPE_TIMEOUT_S):
                self.cmd.scroll_up()
                self.state = "UNLOCKED"
                self.cooldown_until = now + COOLDOWN_S
                return

            if not pC:
                self.state = "UNLOCKED"
                return

            if dC < self.min_c:
                self.min_c = dC
            if dC <= self.baseline_c - AIR_TAP_DROP_CM:
                self.down_samples += 1
                if self.down_samples >= 2:
                    self.tap_dropped = True

            if self.tap_dropped and (now - self.gesture_start <= AIR_TAP_MAX_S) and (dC >= self.min_c + AIR_TAP_RETURN_CM):
                self.cmd.reset_zoom()
                self.state = "UNLOCKED"
                self.cooldown_until = now + COOLDOWN_S
                return

            if not self.tap_dropped and (now - self.gesture_start >= SLIDER_ARM_S):
                if abs(dC - self.baseline_c) <= SLIDER_STEADY_TOL_CM:
                    self.state = "SLIDER_ACTIVE"
                    self.last_slider_emit = now
                    self._clear_slider_buf()
                    print(f"[STATE] SLIDER_ACTIVE (refZ = {self.ref_z:.1f} cm)")
                else:
                    self.gesture_start = now
                    self.baseline_c = dC

        elif self.state == "SLIDER_ACTIVE":
            if not pC:
                self._clear_slider_buf()
                self.state = "UNLOCKED"
                print("[STATE] SLIDER_EXIT (buffer discarded)")
                return

            ready = self.slider_buf.pop(0)
            self.slider_buf.append(0)
            if ready > 0:
                self.cmd.zoom_in()
            elif ready < 0:
                self.cmd.zoom_out()

            delta_z = dC - self.ref_z
            if now - self.last_slider_emit >= SLIDER_CADENCE_S:
                if delta_z <= -SLIDER_DEADBAND_CM:
                    self.slider_buf[-1] = 1
                    self.last_slider_emit = now
                elif delta_z >= SLIDER_DEADBAND_CM:
                    self.slider_buf[-1] = -1
                    self.last_slider_emit = now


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
    args = parser.parse_args()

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
