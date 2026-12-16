"""
Touchless T-Bar Backend Controller (Python + USB Serial + PyAutoGUI)
Uses a Rising-Edge Event Queue (overlap-tolerant) + IDEA_AG's averaged refZ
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
UNLOCK_GRACE_S = 0.4      # Ignore initial hand shift right after unlock
COOLDOWN_S = 1.5          # Cooldown after discrete swipes to block return stroke

X_SWIPE_TIMEOUT_S = 2.5   # Max window for L->C->R or R->C->L rising-edge sequence
Y_SWIPE_TIMEOUT_S = 2.2   # Max window for C->B or B->C rising-edge sequence
SIDE_HOLD_ARM_S = 1.2     # Hold L or R continuously for 1.2 s to start panning
PAN_CADENCE_S = 1.00      # 1 gentle pan step every 1.0 s

ZOOM_ARM_S = 1.20         # Hold C continuously for 1.2 s to enter Zoom (gives 1.2s for C->B)
ZOOM_TRIGGER_CM = 5.0     # IDEA_AG Schmitt trigger: start Zoom at +/- 5.0 cm from refZ
ZOOM_RELEASE_CM = 3.0     # IDEA_AG Schmitt release: stop Zoom inside +/- 3.0 cm
ZOOM_CADENCE_S = 1.00     # 1 zoom step every 1.0 s (slow & controllable)
ZOOM_EXIT_BUF_LEN = 3     # 3 frames (~300 ms) exit-glitch delay buffer

# IDEA_AG PyAutoGUI step sizes
ZOOM_AMOUNT = 1
SCROLL_AMOUNT = 3
PAN_AMOUNT = 3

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
        print(f"[CMD] ZOOM IN (deltaZ <= -{ZOOM_TRIGGER_CM:.1f}) -> Ctrl + Scroll(+{ZOOM_AMOUNT})")
        if not self.dry_run:
            try:
                pyautogui.keyDown("ctrl")
                pyautogui.scroll(ZOOM_AMOUNT)
            finally:
                pyautogui.keyUp("ctrl")

    def zoom_out(self):
        print(f"[CMD] ZOOM OUT (deltaZ >= +{ZOOM_TRIGGER_CM:.1f}) -> Ctrl + Scroll(-{ZOOM_AMOUNT})")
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

        # Rising-edge event queue: deque of (sensor_name, timestamp)
        self.events = deque(maxlen=12)
        self.y_dominant = None       # Tracks 'C' or 'B' dominance for overlap-safe Scroll U/D
        self.y_dom_time = 0.0

        # Multi-sample calibration buffer for refZ
        self.palm_hold_start = None
        self.ref_samples = []

        self.last_activity = time.monotonic()
        self.unlock_grace_until = 0.0
        self.cooldown_until = 0.0
        self.last_pan_time = 0.0

        # Zoom hysteresis state (IDLE / ZOOMING_IN / ZOOMING_OUT)
        self.zoom_mode = "IDLE"
        self.last_zoom_emit = 0.0
        self.zoom_buf = [0] * ZOOM_EXIT_BUF_LEN

        self.last_log_time = 0.0

    def _update_presence(self, dists, now):
        self.prev_present = list(self.present)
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

            if self.present[i] and not self.prev_present[i]:
                self.hold_start[i] = now
            elif not self.present[i]:
                self.hold_start[i] = None

    @staticmethod
    def _in_unlock_band(d):
        return UNLOCK_MIN_CM <= d <= UNLOCK_MAX_CM

    def _clear_zoom_state(self):
        self.zoom_mode = "IDLE"
        self.zoom_buf = [0] * ZOOM_EXIT_BUF_LEN

    def _record_rising_edges(self, now):
        for i, name in enumerate(SENSOR_NAMES):
            if self.present[i] and not self.prev_present[i]:
                self.events.append((name, now))
        cutoff = now - max(X_SWIPE_TIMEOUT_S, Y_SWIPE_TIMEOUT_S)
        while self.events and self.events[0][1] < cutoff:
            self.events.popleft()

    def _match_sequence(self, seq, max_span_s):
        """Return True if sensor names in `seq` appear in strictly increasing time order."""
        idx = 0
        t_first = None
        t_prev = None
        for name, ts in self.events:
            if name == seq[idx]:
                if idx == 0:
                    t_first = ts
                    t_prev = ts
                    idx += 1
                elif ts > t_prev:
                    t_prev = ts
                    idx += 1
                    if idx == len(seq):
                        return (ts - t_first) <= max_span_s
        return False

    def _reset_to_unlocked(self, now, cooldown_s=0.0):
        self.state = "UNLOCKED"
        self.events.clear()
        self.hold_start = [None, None, None, None]
        self.y_dominant = None
        if cooldown_s > 0:
            self.cooldown_until = now + cooldown_s

    def step(self, dists):
        now = time.monotonic()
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
            self.events.clear()
            self._clear_zoom_state()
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
                        self.unlock_grace_until = now + UNLOCK_GRACE_S
                        print(f"[STATE] UNLOCKED | refZ = {self.ref_z:.1f} cm (avg of {n_samples} samples)")
            else:
                self.palm_hold_start = None
                self.ref_samples.clear()

        elif self.state == "UNLOCKED":
            if now < self.unlock_grace_until or now < self.cooldown_until:
                self.events.clear()
                return

            self._record_rising_edges(now)

            # 1. Check overlap-tolerant rising-edge sequences
            if self._match_sequence(("L", "C", "R"), X_SWIPE_TIMEOUT_S):
                self.cmd.next_item()
                self._reset_to_unlocked(now, COOLDOWN_S)
                return
            if self._match_sequence(("R", "C", "L"), X_SWIPE_TIMEOUT_S):
                self.cmd.prev_item()
                self._reset_to_unlocked(now, COOLDOWN_S)
                return
            if self._match_sequence(("C", "B"), Y_SWIPE_TIMEOUT_S):
                self.cmd.scroll_up()
                self._reset_to_unlocked(now, COOLDOWN_S)
                return
            if self._match_sequence(("B", "C"), Y_SWIPE_TIMEOUT_S):
                self.cmd.scroll_down()
                self._reset_to_unlocked(now, COOLDOWN_S)
                return

            # Dominance-shift fallback for C <-> B when both sensors read simultaneously
            if pC and pB:
                cur_dom = "C" if dC <= dB else "B"
                if self.y_dominant is None:
                    self.y_dominant = cur_dom
                    self.y_dom_time = now
                elif cur_dom != self.y_dominant and (now - self.y_dom_time <= Y_SWIPE_TIMEOUT_S):
                    if self.y_dominant == "C" and cur_dom == "B":
                        self.cmd.scroll_up()
                        self._reset_to_unlocked(now, COOLDOWN_S)
                        return
                    if self.y_dominant == "B" and cur_dom == "C":
                        self.cmd.scroll_down()
                        self._reset_to_unlocked(now, COOLDOWN_S)
                        return
            elif pC and not pB:
                self.y_dominant = "C"
                self.y_dom_time = now
            elif pB and not pC:
                self.y_dominant = "B"
                self.y_dom_time = now
            else:
                self.y_dominant = None

            # 2. Continuous holds (dominant-sensor check tolerates mild edge overlap)
            if pL and not pR and not pB and (not pC or dL < dC):
                if self.hold_start[0] is not None and (now - self.hold_start[0] >= SIDE_HOLD_ARM_S):
                    self.state = "PAN_LEFT"
                    self.events.clear()
                    self.cmd.pan_left()
                    self.last_pan_time = now
                    return

            if pR and not pL and not pB and (not pC or dR < dC):
                if self.hold_start[2] is not None and (now - self.hold_start[2] >= SIDE_HOLD_ARM_S):
                    self.state = "PAN_RIGHT"
                    self.events.clear()
                    self.cmd.pan_right()
                    self.last_pan_time = now
                    return

            c_dominant = pC and not pB and (not pL or dC <= dL) and (not pR or dC <= dR)
            if c_dominant and self.hold_start[1] is not None and (now - self.hold_start[1] >= ZOOM_ARM_S):
                self.state = "ZOOM_HYSTERESIS"
                self.events.clear()
                self._clear_zoom_state()
                self.last_zoom_emit = now - ZOOM_CADENCE_S
                print(f"[STATE] ZOOM_HYSTERESIS (refZ = {self.ref_z:.1f} cm)")

        elif self.state == "PAN_LEFT":
            if not pL:
                self._reset_to_unlocked(now, cooldown_s=0.4)
            elif now - self.last_pan_time >= PAN_CADENCE_S:
                self.cmd.pan_left()
                self.last_pan_time = now

        elif self.state == "PAN_RIGHT":
            if not pR:
                self._reset_to_unlocked(now, cooldown_s=0.4)
            elif now - self.last_pan_time >= PAN_CADENCE_S:
                self.cmd.pan_right()
                self.last_pan_time = now

        elif self.state == "ZOOM_HYSTERESIS":
            if not pC or dC <= 0:
                self._clear_zoom_state()
                self._reset_to_unlocked(now)
                print("[STATE] ZOOM_EXIT (buffer discarded)")
                return

            # Shift out oldest buffered zoom step (3-frame exit-glitch protection)
            ready = self.zoom_buf.pop(0)
            self.zoom_buf.append(0)
            if ready > 0:
                self.cmd.zoom_in()
            elif ready < 0:
                self.cmd.zoom_out()

            # IDEA_AG Schmitt-trigger hysteresis around refZ
            delta_z = dC - self.ref_z
            if self.zoom_mode == "IDLE":
                if delta_z <= -ZOOM_TRIGGER_CM:
                    self.zoom_mode = "ZOOMING_IN"
                    print("[STATUS] ZOOM_IN_STARTED")
                elif delta_z >= ZOOM_TRIGGER_CM:
                    self.zoom_mode = "ZOOMING_OUT"
                    print("[STATUS] ZOOM_OUT_STARTED")
            elif self.zoom_mode == "ZOOMING_IN":
                if delta_z >= -ZOOM_RELEASE_CM:
                    self.zoom_mode = "IDLE"
                    print("[STATUS] ZOOM_STOPPED")
            elif self.zoom_mode == "ZOOMING_OUT":
                if delta_z <= ZOOM_RELEASE_CM:
                    self.zoom_mode = "IDLE"
                    print("[STATUS] ZOOM_STOPPED")

            if self.zoom_mode != "IDLE" and (now - self.last_zoom_emit >= ZOOM_CADENCE_S):
                self.zoom_buf[-1] = 1 if self.zoom_mode == "ZOOMING_IN" else -1
                self.last_zoom_emit = now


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
