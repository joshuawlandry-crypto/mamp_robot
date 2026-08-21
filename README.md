# mAMP 1/10-Scale Robot — Bench-Test Software

Python controller for a Raspberry Pi 3, SparkFun Auto pHAT, two FIT0458 motors,
SparkFun ICM-20948, PS5 controller, Waveshare UPS HAT (B), and SSD1306 128x64 OLED.

## Important limitation

This configuration is for **unloaded bench testing only**. FIT0458 stall current is
2.8 A per motor; the Auto pHAT motor driver and UPS arrangement must not be treated
as suitable for a loaded mobile robot. `bench_test_output_limit` is therefore 25%.
Raise it only during a controlled unloaded test.

The software also includes an encoder-based stall watchdog. If either motor is
commanded above 18% but its measured wheel speed remains below 0.005 m/s for 0.75
seconds, both channels are disabled and the OLED shows `STALL`. Options acknowledges
the stop after the cause is removed. This is an indirect safeguard—not actual
per-motor current measurement—and cannot replace correctly sized fuses or a
current-limited motor supply.

## Controls

- Options: toggle Tank/Arcade mode
- Triangle: immediate latched emergency stop
- Options after an E-stop: acknowledge and return to Manual
- Circle: start/stop route recording
- Cross: replay latest route
- D-pad up/down: adjust replay speed in 5% steps
- Square: toggle the white LED
- Tank: left-stick Y / right-stick Y
- Arcade: L2 reverse, R2 forward, left-stick X steering

## Status LEDs

The pins use BCM numbering and are configured in `config.json`:

- Green: GPIO 23 (physical pin 16)
- Amber: GPIO 24 (physical pin 18)
- White: GPIO 25 (physical pin 22)

Use a series resistor with every LED (typically 220–330 ohms). Each LED connects
from its GPIO through the resistor to the LED anode; connect the cathode to ground.

LED behavior:

- Tank mode: green flashes at 1 Hz
- Arcade mode: green and amber alternate every 0.5 seconds
- Controller disconnected: amber flashes at 1 Hz
- E-stop, software fault, or stall: amber flashes rapidly at 4 Hz
- Recording: white flashes at 2 Hz
- Route replay: white stays on
- Manual mode: Square toggles the white LED

`led_control.py` is deliberately non-blocking. It uses the main robot loop and
`time.monotonic()` instead of threads, sleeps, or overlapping blink functions.

Route replay uses fixed speed plus the recorded steering profile. The recorded IMU
heading supplies an adjustable proportional correction. All sensor/control values
are logged to `data/diagnostics.csv`; the latest route is saved to
`data/latest_route.json`.

## Install

1. Install Raspberry Pi OS Lite 32-bit Bookworm with SSH and Wi-Fi configured.
2. Copy this folder to `/home/pi/mamp_robot`.
3. Pair the PS5 controller over Bluetooth or connect it by USB.
4. Run `chmod +x setup.sh && ./setup.sh`.
5. Check devices with `i2cdetect -y 1` and edit `config.json` as needed.
6. Reboot, then inspect the service with `systemctl status mamp-robot`.

Stop the service before manual testing: `sudo systemctl stop mamp-robot`.
Run interactively with `.venv/bin/python main.py`.

## Required calibration before wheels touch the ground

1. Verify left/right motor indexes and inversion with wheels raised.
2. Verify positive encoder counts correspond to forward travel.
3. Measure the actual wheel diameter and center-to-center track width.
4. Calibrate magnetometer offsets away from motor wiring and steel hardware.
5. Confirm UPS I2C address (default `0x43`) and OLED address (`0x3C`).
6. Replace the current power/driver arrangement and add a physical emergency stop.

The 65 mm wheel diameter, 150 mm track width, and 960 counts/revolution are initial
values and should be measured/calibrated on the actual robot.
