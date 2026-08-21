#!/usr/bin/env python3
"""mAMP bench-test controller. Motors must be unloaded with the current power setup."""
from __future__ import annotations

import atexit
import csv
import json
import math
import signal
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import pygame

from led_control import StatusLEDs

try:
    import qwiic_dual_encoder_reader
    import qwiic_icm20948
    import qwiic_scmd
except ImportError:
    qwiic_dual_encoder_reader = qwiic_icm20948 = qwiic_scmd = None


ROOT = Path(__file__).resolve().parent


def clamp(value, low=-1.0, high=1.0):
    return max(low, min(high, value))


def deadband(value, size):
    if abs(value) <= size:
        return 0.0
    return math.copysign((abs(value) - size) / (1.0 - size), value)


def angle_error(target, actual):
    return (target - actual + 180.0) % 360.0 - 180.0


@dataclass
class Sample:
    t: float
    drive_mode: str
    throttle: float
    steering: float
    left_command: float
    right_command: float
    left_count: int
    right_count: int
    left_mps: float
    right_mps: float
    heading_deg: float | None
    battery_v: float | None
    battery_pct: float | None


class Hardware:
    def __init__(self, cfg):
        if qwiic_scmd is None:
            raise RuntimeError("Hardware packages are missing; run setup.sh")
        self.cfg = cfg
        self.motor = qwiic_scmd.QwiicScmd()
        self.enc = qwiic_dual_encoder_reader.QwiicDualEncoderReader()
        self.imu = qwiic_icm20948.QwiicIcm20948()
        for name, device in (("motor driver", self.motor), ("encoders", self.enc), ("IMU", self.imu)):
            if not device.connected:
                raise RuntimeError(f"Auto pHAT {name} not detected")
        self.motor.begin()
        self.enc.begin()
        self.imu.begin()
        self.stop(disable=False)
        self.motor.enable()
        self.last_counts = self.counts()
        self.last_encoder_time = time.monotonic()
        self.speeds = (0.0, 0.0)
        self.oled = self._init_oled()
        self.ups = self._init_ups()

    def _init_oled(self):
        try:
            from luma.core.interface.serial import i2c
            from luma.oled.device import ssd1306
            return ssd1306(i2c(port=1, address=self.cfg["oled_address"]), width=128, height=64)
        except Exception as exc:
            print(f"OLED unavailable: {exc}", file=sys.stderr)
            return None

    def _init_ups(self):
        try:
            from smbus2 import SMBus
            return SMBus(1)
        except Exception as exc:
            print(f"UPS telemetry unavailable: {exc}", file=sys.stderr)
            return None

    def set_motors(self, left, right):
        for value, index, inverted in (
            (left, self.cfg["left_motor_index"], self.cfg["left_motor_inverted"]),
            (right, self.cfg["right_motor_index"], self.cfg["right_motor_inverted"]),
        ):
            value = -value if inverted else value
            direction = 0 if value >= 0 else 1
            self.motor.set_drive(index, direction, int(abs(clamp(value)) * 255))

    def stop(self, disable=True):
        try:
            self.motor.set_drive(0, 0, 0)
            self.motor.set_drive(1, 0, 0)
            if disable:
                self.motor.disable()
        except Exception:
            pass

    def counts(self):
        left, right = int(self.enc.count1), int(self.enc.count2)
        if self.cfg["left_encoder_inverted"]:
            left = -left
        if self.cfg["right_encoder_inverted"]:
            right = -right
        return left, right

    def encoder_speeds(self):
        now = time.monotonic()
        counts = self.counts()
        dt = max(now - self.last_encoder_time, 1e-6)
        meters_per_count = math.pi * self.cfg["wheel_diameter_m"] / self.cfg["encoder_counts_per_wheel_rev"]
        self.speeds = tuple((counts[i] - self.last_counts[i]) * meters_per_count / dt for i in (0, 1))
        self.last_counts, self.last_encoder_time = counts, now
        return counts, self.speeds

    def heading(self):
        if not self.imu.dataReady():
            return None
        self.imu.getAgmt()
        ox, oy, _ = self.cfg["mag_offset"]
        x, y = self.imu.mxRaw - ox, self.imu.myRaw - oy
        return (math.degrees(math.atan2(y, x)) + self.cfg["imu_declination_deg"]) % 360.0

    def battery(self):
        # Waveshare UPS HAT (B) INA219 bus voltage register. Percentage is a
        # conservative two-cell Li-ion voltage estimate, not a coulomb count.
        if self.ups is None:
            return None, None
        try:
            raw = self.ups.read_word_data(self.cfg["ups_ina219_address"], 0x02)
            raw = ((raw & 0xFF) << 8) | (raw >> 8)
            voltage = (raw >> 3) * 0.004
            pct = clamp((voltage - 6.0) / (8.4 - 6.0), 0.0, 1.0) * 100.0
            return voltage, pct
        except Exception:
            return None, None

    def display(self, lines):
        if self.oled is None:
            return
        from luma.core.render import canvas
        with canvas(self.oled) as draw:
            for i, line in enumerate(lines[:6]):
                draw.text((0, i * 10), str(line)[:21], fill="white")


class Robot:
    def __init__(self):
        self.cfg = json.loads((ROOT / "config.json").read_text())
        self.route_path = ROOT / self.cfg["route_file"]
        self.log_path = ROOT / self.cfg["diagnostic_log"]
        self.route_path.parent.mkdir(parents=True, exist_ok=True)
        self.hw = Hardware(self.cfg)
        self.leds = StatusLEDs(
            self.cfg["led_pins"],
            active_high=self.cfg.get("led_active_high", True),
        )
        self.mode = "MANUAL"
        self.drive_mode = "TANK"
        self.recording = False
        self.route = []
        self.replay_speed = self.cfg["replay_speed"]
        self.left_out = self.right_out = 0.0
        self.stall_started = None
        self.previous_buttons = []
        self.white_led_latched = False
        self.controller = None
        self.running = True
        pygame.init()
        pygame.joystick.init()
        self._open_log()

    def _open_log(self):
        new = not self.log_path.exists()
        self.log_file = self.log_path.open("a", newline="")
        self.log = csv.DictWriter(self.log_file, fieldnames=Sample.__dataclass_fields__.keys())
        if new:
            self.log.writeheader()

    def connect_controller(self):
        pygame.event.pump()
        if pygame.joystick.get_count() == 0:
            self.controller = None
            return False
        if self.controller is None:
            self.controller = pygame.joystick.Joystick(0)
            self.controller.init()
            self.previous_buttons = [False] * self.controller.get_numbuttons()
        return True

    def edge(self, index):
        current = bool(self.controller.get_button(index))
        old = self.previous_buttons[index] if index < len(self.previous_buttons) else False
        return current and not old

    def update_previous(self):
        self.previous_buttons = [bool(self.controller.get_button(i)) for i in range(self.controller.get_numbuttons())]

    def manual_targets(self):
        db = self.cfg["deadband"]
        if self.drive_mode == "TANK":
            return -deadband(self.controller.get_axis(1), db), -deadband(self.controller.get_axis(4), db), 0.0, 0.0
        steering = deadband(self.controller.get_axis(0), db)
        forward = (self.controller.get_axis(5) + 1.0) / 2.0
        reverse = (self.controller.get_axis(2) + 1.0) / 2.0
        throttle = deadband(forward - reverse, db)
        return clamp(throttle + steering), clamp(throttle - steering), throttle, steering

    def ramp(self, target, current, dt):
        step = self.cfg["ramp_per_second"] * dt
        return current + clamp(target - current, -step, step)

    def start_replay(self):
        if not self.route_path.exists():
            return
        payload = json.loads(self.route_path.read_text())
        self.route = payload.get("samples", [])
        if self.route:
            self.mode, self.replay_index, self.replay_start = "REPLAY", 0, time.monotonic()

    def replay_targets(self, heading):
        elapsed = time.monotonic() - self.replay_start
        while self.replay_index + 1 < len(self.route) and self.route[self.replay_index + 1]["t"] <= elapsed:
            self.replay_index += 1
        if self.replay_index >= len(self.route) - 1 and elapsed >= self.route[-1]["t"]:
            self.mode = "MANUAL"
            return 0.0, 0.0, 0.0, 0.0
        sample = self.route[self.replay_index]
        steering = float(sample["steering"])
        if heading is not None and sample.get("heading_deg") is not None:
            correction = clamp(angle_error(sample["heading_deg"], heading) * self.cfg["heading_kp"],
                               -self.cfg["heading_correction_max"], self.cfg["heading_correction_max"])
            steering = clamp(steering + correction)
        throttle = math.copysign(self.replay_speed, sample.get("throttle", 1.0) or 1.0)
        return clamp(throttle + steering), clamp(throttle - steering), throttle, steering

    def save_route(self):
        self.route_path.write_text(json.dumps({"version": 1, "created": time.time(), "samples": self.route}, indent=2))

    def emergency_stop(self, fault="E-STOP"):
        self.mode, self.recording = fault, False
        self.left_out = self.right_out = 0.0
        self.hw.stop()

    def check_stall_watchdog(self, speeds, now):
        """Trip when meaningful motor demand produces nearly no encoder motion.

        This is an indirect current-risk limiter. The Auto pHAT does not expose
        per-channel motor current, so a hardware fuse/current limiter is still
        required for loaded operation.
        """
        if not self.cfg["stall_watchdog_enabled"] or self.mode in ("E-STOP", "FAULT", "STALL"):
            self.stall_started = None
            return False
        threshold = self.cfg["stall_command_threshold"]
        min_speed = self.cfg["stall_min_wheel_speed_mps"]
        left_stalled = abs(self.left_out) >= threshold and abs(speeds[0]) < min_speed
        right_stalled = abs(self.right_out) >= threshold and abs(speeds[1]) < min_speed
        if left_stalled or right_stalled:
            if self.stall_started is None:
                self.stall_started = now
            elif now - self.stall_started >= self.cfg["stall_trip_seconds"]:
                self.emergency_stop("STALL")
                return True
        else:
            self.stall_started = None
        return False

    def run(self):
        period = 1.0 / self.cfg["control_hz"]
        last = time.monotonic()
        while self.running:
            start = time.monotonic()
            dt, last = min(start - last, 0.25), start
            connected = self.connect_controller()
            pygame.event.pump()
            counts, speeds = self.hw.encoder_speeds()
            heading = self.hw.heading()
            battery_v, battery_pct = self.hw.battery()
            throttle = steering = 0.0
            if connected:
                if self.edge(3):  # Triangle
                    self.emergency_stop()
                elif self.mode in ("E-STOP", "STALL") and self.edge(9):  # acknowledge latched stop
                    self.hw.motor.enable(); self.mode = "MANUAL"
                elif self.mode != "E-STOP":
                    if self.edge(9):
                        self.drive_mode = "ARCADE" if self.drive_mode == "TANK" else "TANK"
                    if self.edge(1):  # Circle record toggle
                        self.recording = not self.recording
                        if self.recording:
                            self.route, self.record_start = [], start
                        else:
                            self.save_route()
                    if self.edge(2):  # Square toggles white work/status LED
                        self.white_led_latched = not self.white_led_latched
                    if self.edge(0) and not self.recording:  # Cross replay
                        self.start_replay()
                    if self.controller.get_numhats():
                        _, dpad_y = self.controller.get_hat(0)
                        if dpad_y:
                            self.replay_speed = clamp(self.replay_speed + dpad_y * self.cfg["replay_speed_step"], 0.05, 1.0)
                    if self.mode == "REPLAY":
                        left, right, throttle, steering = self.replay_targets(heading)
                    else:
                        left, right, throttle, steering = self.manual_targets()
                    limit = min(self.cfg["manual_max_output"], self.cfg["bench_test_output_limit"])
                    left, right = clamp(left, -limit, limit), clamp(right, -limit, limit)
                    self.left_out = self.ramp(left, self.left_out, dt)
                    self.right_out = self.ramp(right, self.right_out, dt)
                    self.hw.set_motors(self.left_out, self.right_out)
                self.update_previous()
            else:
                # Controller loss is held at zero even though it was not selected as a latched E-stop.
                self.left_out = self.right_out = 0.0
                self.hw.set_motors(0.0, 0.0)

            self.check_stall_watchdog(speeds, start)

            sample = Sample((start - getattr(self, "record_start", start)) if self.recording else 0.0,
                            self.drive_mode, throttle, steering, self.left_out, self.right_out,
                            counts[0], counts[1], speeds[0], speeds[1], heading, battery_v, battery_pct)
            self.log.writerow(asdict(sample)); self.log_file.flush()
            if self.recording:
                self.route.append(asdict(sample))
            route_text = f"REC {len(self.route)}" if self.recording else (f"PLAY {getattr(self, 'replay_index', 0)}" if self.mode == "REPLAY" else "READY")
            self.hw.display([f"{self.mode} {self.drive_mode}", f"BAT {battery_pct:.0f}% {battery_v:.2f}V" if battery_v else "BAT --",
                             f"HDG {heading:.1f}" if heading is not None else "HDG --", f"STR {steering:+.2f}",
                             f"SPD {self.replay_speed:.0%} {route_text}", "PAD OK" if connected else "PAD LOST"])
            self.leds.update(
                mode=self.mode,
                drive_mode=self.drive_mode,
                connected=connected,
                recording=self.recording,
                white_latched=self.white_led_latched,
                now=start,
            )
            time.sleep(max(0.0, period - (time.monotonic() - start)))

    def close(self):
        self.running = False
        self.hw.stop()
        self.leds.close()
        try:
            self.log_file.close()
        except Exception:
            pass
        pygame.quit()


def main():
    robot = Robot()
    atexit.register(robot.close)
    signal.signal(signal.SIGTERM, lambda *_: setattr(robot, "running", False))
    signal.signal(signal.SIGINT, lambda *_: setattr(robot, "running", False))
    try:
        robot.run()
    except Exception as exc:
        robot.emergency_stop("FAULT")
        print(f"Fatal fault: {exc}", file=sys.stderr)
        raise
    finally:
        robot.close()


if __name__ == "__main__":
    main()
