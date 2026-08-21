"""Non-blocking status LED controller for the mAMP robot.

No threads and no gpiozero LED.blink() calls are used. The main control loop
calls update(), which calculates each LED's state from monotonic time.
"""
from __future__ import annotations

import time

try:
    from gpiozero import LED
except ImportError:  # Allows development and syntax checks away from the Pi.
    LED = None


class StatusLEDs:
    def __init__(self, pins, active_high=True):
        self.available = False
        self.green = self.amber = self.white = None
        if LED is None:
            print("LED status unavailable: gpiozero is not installed")
            return
        try:
            self.green = LED(pins["green"], active_high=active_high, initial_value=False)
            self.amber = LED(pins["amber"], active_high=active_high, initial_value=False)
            self.white = LED(pins["white"], active_high=active_high, initial_value=False)
            self.available = True
        except Exception as exc:
            print(f"LED status unavailable: {exc}")
            self.close()

    @staticmethod
    def _blink(now, frequency_hz):
        """Return a stable square wave with equal on/off times."""
        return int(now * frequency_hz * 2.0) % 2 == 0

    def _write(self, green=False, amber=False, white=False):
        if not self.available:
            return
        for led, state in ((self.green, green), (self.amber, amber), (self.white, white)):
            led.on() if state else led.off()

    def update(self, *, mode, drive_mode, connected, recording,
               white_latched=False, now=None):
        """Update all LEDs once without blocking the robot control loop."""
        if not self.available:
            return
        now = time.monotonic() if now is None else now

        # Highest-priority states override normal mode indications.
        if mode in ("E-STOP", "FAULT", "STALL"):
            self._write(amber=self._blink(now, 4.0))
            return
        if not connected:
            self._write(amber=self._blink(now, 1.0))
            return

        # Drive-mode indication: Tank flashes green at 1 Hz. Arcade alternates
        # green and amber every 0.5 seconds (one full cycle per second).
        phase = self._blink(now, 1.0)
        if drive_mode == "TANK":
            green, amber = phase, False
        else:
            green, amber = phase, not phase

        # White is user-latched with Square. Recording overrides it with a fast
        # flash; replay overrides it solid on.
        if recording:
            white = self._blink(now, 2.0)
        elif mode == "REPLAY":
            white = True
        else:
            white = white_latched
        self._write(green=green, amber=amber, white=white)

    def all_off(self):
        self._write()

    def close(self):
        for led in (self.green, self.amber, self.white):
            if led is not None:
                try:
                    led.off()
                    led.close()
                except Exception:
                    pass
        self.available = False
