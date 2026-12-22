"""Servo Lab | ESP32-C3 + DRV8874 + AS5600 | Tufts senior design prototype for SAM Labs.

Save this file as main.py on the ESP32-C3. Power cycle after a radio change.
Keep PMODE tied to GND.
Open servo_lab.html on the computer in Chrome or Edge. Choose Connect, then
Connect Bluetooth and the SAM-xxxx name printed at startup. Use on a trusted
bench. The custom BLE service allows one connection and has no passkey.

Keep the page visible. Stop releases the shaft. Check direction with a free
shaft after rewiring. USB control is available in every mode with Thonny
disconnected. For the old access point change RADIO to "wifi" and reset.
Only Wi-Fi mode serves HTML. A board-side servo_lab.html overrides the
compressed page at the end of this file. Calibration and PID keys are unchanged.
"""

import binascii
import gc
import json
import os
import select
import struct
import sys
from array import array
from esp32 import NVS
from machine import ADC, I2C, PWM, Pin
from time import sleep_ms, ticks_add, ticks_diff, ticks_ms, ticks_us
try:
    import asyncio
except ImportError:
    import uasyncio as asyncio

# Wiring and commissioning settings
IN1, IN2, NSLEEP, CS = 4, 5, 10, 1
SDA, SCL = 6, 7
PMODE_HIGH = False       # Match the physical strap: GND = False, 3.3 V = True. Never leave PMODE floating.
PWM_HZ = 20_000
AP_NAME = "SmartMotor-C3"
AP_PASSWORD = "motorbench26"  # WPA2, 8 to 63 characters
RADIO = "ble"            # "ble", "wifi" or "off" (USB only). Use one radio at a time.
I2C_HZ = 400_000         # Use 100_000 if this bus needs the original clock.

MAX_RPM = 100.0          # Signed velocity commands and position travel speed ceiling
DEFAULT_MOVE_RPM = 25.0  # Position-mode speed ceiling shown on the page
HOLD_TOL_DEG = 1.0       # Measured error relative to the exact requested angle
HOLD_DWELL_MS = 250      # Sample continuously in tolerance before reporting settled
HOLD_SPEED_RPM = 1.0     # Reject a crossing while the shaft is moving through the target
PERIOD_MS = 5            # Target 200 Hz; measured period and worst gap appear in the panel.
MAX_GAP_US = 80_000      # Discard stale speed estimates and release active drive
LINK_TIMEOUT_MS = 2000
CHECK_DUTY = 0.20        # Also capped by the active drive ceiling.
CHECK_MS = 300           # End pulse earlier if the shaft has already moved 4 deg

COUNTS = 4096
DEG_PER_COUNT = 360.0 / COUNTS
# Each tuple is (starting value, minimum, maximum). Speed gains output duty
# fraction. Position gains output RPM. The page labels all engineering units.
TUNE_SPEC = {
    "speedP": (0.014, 0, 0.12), "speedI": (0.14, 0, 1.5), "speedD": (0.00006, 0, 0.008),
    "posP": (1.4, 0, 8), "posI": (0.0, 0, 5), "posD": (0.012, 0, 0.35),
    "filterMs": (15, 4, 120), "bandDeg": (0.22, 0, HOLD_TOL_DEG / 2), "slew": (240, 5, 2400),
    "assistPct": (0, 0, 25), "dutyPct": (85, 5, 100),
}
MAX_COMMAND = 768


def clamp(value, low, high):
    return max(low, min(high, value))


def count_difference(new, old):
    """Signed, shortest difference; an exact half turn selects decreasing angle."""
    return (new - old + COUNTS // 2) % COUNTS - COUNTS // 2


def number(message, field, low, high):
    value = message.get(field)
    if type(value) not in (float, int) or not low <= value <= high:
        raise ValueError("%s must be between %g and %g" % (field, low, high))
    return value


def checked_tune(current, changes):
    if not isinstance(changes, dict) or not changes:
        raise ValueError("Enter at least one tuning change.")
    updated = current.copy()
    for key in changes:
        if key not in TUNE_SPEC:
            raise ValueError("Unknown tuning parameter.")
        _, low, high = TUNE_SPEC[key]
        updated[key] = number(changes, key, low, high)
    return updated


def integrated(previous, gain, error, dt, base, limit):
    """Return the integral's output contribution, with conditional anti-windup."""
    if gain == 0:
        return 0.0
    candidate = clamp(previous + gain * error * dt, -limit, limit)
    total = base + candidate
    # Use any remaining headroom up to the rail, then stop winding up.
    if total > limit and error > 0:
        return max(previous, limit - base)
    if total < -limit and error < 0:
        return min(previous, -limit - base)
    return candidate


class Telemetry:
    """Preallocated, 50 Hz trace. Web/USB requests only copy new samples."""
    SIZE = 64
    MISSING = 32767

    def __init__(self):
        self.stamps = array("I", [0] * self.SIZE)
        self.points = array("h", [0] * (3 * self.SIZE))
        self.seq = 0
        self.last_ms = ticks_ms()
        self.loop_us = ticks_us()
        self.count = self.total = self.worst = self.at_limit_us = 0
        self.at_limit_pct = None
        self.mean_ms = self.worst_ms = None

    def tick(self, now, was_at_limit):
        elapsed = ticks_diff(now, self.loop_us)
        self.loop_us = now
        if elapsed > 0:
            self.count += 1
            self.total += elapsed
            self.worst = max(self.worst, elapsed)
            if was_at_limit:
                self.at_limit_us += elapsed
        if self.total >= 500_000:
            self.mean_ms = self.total / (1000 * self.count)
            self.worst_ms = self.worst / 1000
            self.at_limit_pct = round(100 * self.at_limit_us / self.total)
            self.count = self.total = self.worst = self.at_limit_us = 0

    def record(self, now, ref, rpm, error):
        if ticks_diff(now, self.last_ms) < 20:
            return
        self.last_ms = now
        row = self.seq % self.SIZE
        self.stamps[row] = now
        for i, value in enumerate((ref, rpm, error)):
            self.points[3 * row + i] = self.MISSING if value is None else round(clamp(10 * value, -32766, 32766))
        self.seq += 1

    def recent(self, after):
        if type(after) is not int or not 0 <= after <= self.seq:
            after = 0
        rows = []
        for n in range(max(after, self.seq - 12), self.seq):
            row = n % self.SIZE
            start = 3 * row
            rows.append([self.stamps[row], self.points[start], self.points[start + 1], self.points[start + 2]])
        return rows


class Driver:
    def __init__(self):
        self.enable = Pin(NSLEEP, Pin.OUT, value=0)
        self.in1 = PWM(Pin(IN1), freq=PWM_HZ, duty_u16=0)
        self.phase = Pin(IN2, Pin.OUT, value=0)
        self.in2 = PWM(self.phase, freq=PWM_HZ, duty_u16=0) if PMODE_HIGH else None
        self.forward = False
        self.cs = ADC(Pin(CS), atten=ADC.ATTN_11DB)

    def wake(self):
        self.enable.on()
        sleep_ms(2)  # Allow tWAKE before either drive input receives PWM.

    def sleep(self):
        self.enable.off()  # Release the shaft immediately, including from PH/EN brake.
        self.in1.duty_u16(0)
        if self.in2 is not None:
            self.in2.duty_u16(0)

    def drive(self, fraction):
        forward = fraction >= 0
        duty = round(clamp(abs(fraction), 0.0, 1.0) * 65535)
        if self.in2 is None:  # PH/EN: IN1 = PWM, IN2 = direction
            if forward != self.forward:
                self.in1.duty_u16(0)
                self.phase.value(int(forward))
                self.forward = forward
            self.in1.duty_u16(duty)
        elif forward:         # IN/IN: zero the inactive side before driving the other
            self.in2.duty_u16(0)
            self.in1.duty_u16(duty)
        else:
            self.in1.duty_u16(0)
            self.in2.duty_u16(duty)


class Encoder:
    def __init__(self):
        self.bus = I2C(0, sda=Pin(SDA), scl=Pin(SCL), freq=I2C_HZ)
        self.status = bytearray(1)
        self.angle = bytearray(2)

    def read(self):
        self.bus.readfrom_mem_into(0x36, 0x0B, self.status)
        # STATUS bits 5, 4, 3 are magnet detected, field too weak, field too strong.
        flags = self.status[0] & 0x38
        if flags != 0x20:
            if flags & 0x10:
                raise ValueError("Magnet too weak. Check centering and gap.")
            if flags & 0x08:
                raise ValueError("Magnet too strong. Increase the gap.")
            raise ValueError("No magnet detected. Check shaft magnet alignment.")
        self.bus.readfrom_mem_into(0x36, 0x0C, self.angle)
        return ((self.angle[0] & 0x0F) << 8) | self.angle[1]


class Servo:
    def __init__(self, driver, encoder):
        self.driver = driver
        self.encoder = encoder
        self.settings = NVS("shaftservo")
        self.tuning = self.load_tuning()
        self.stored = self.tuning
        self.ceiling = self.tuning["dutyPct"] * 0.01
        self.tune_revision = 0
        self.boot = int.from_bytes(os.urandom(3), "big")
        self.trace = Telemetry()
        self.zero = self.setting("zero") % COUNTS
        self.sign = self.setting("polarity")
        if self.sign not in (-1, 1):
            self.sign = 0
        self.raw = None
        self.last_us = 0
        self.rpm = 0.0
        self.accel = 0.0
        self.sensor_error = "Waiting for the encoder."
        self.last_contact = 0
        self.revision = 0
        self.stop("Ready." if self.sign else "Run Check direction with the shaft free.")

    def setting(self, key):
        try:
            return self.settings.get_i32(key)
        except OSError:  # A new board has no calibration keys.
            return 0

    def save(self, key, value):
        try:
            self.settings.set_i32(key, value)
            self.settings.commit()
        except OSError:
            raise ValueError("Could not save calibration to the ESP32. Try again.")

    def load_tuning(self):
        defaults = {key: spec[0] for key, spec in TUNE_SPEC.items()}
        data = bytearray(MAX_COMMAND)
        for key in ("tune_v3", "tune_v2"):
            try:
                used = self.settings.get_blob(key, data)
                values = json.loads(bytes(data[:used]).decode())
                if key == "tune_v2" and isinstance(values, dict):
                    # The old firmware saved every field, including its 50% default.
                    # A ceiling explicitly saved with this firmware always wins.
                    if values.get("dutyPct") == 50:
                        values["dutyPct"] = defaults["dutyPct"]
                    if "bandDeg" in values:
                        old_band = number(values, "bandDeg", 0, 4)
                        values["bandDeg"] = min(old_band, TUNE_SPEC["bandDeg"][2])
                return checked_tune(defaults, values)
            except (OSError, ValueError, TypeError):
                continue
        return defaults

    def apply_tuning(self, changes):
        new = checked_tune(self.tuning, changes)
        ceiling = new["dutyPct"] * 0.01
        if self.mode in ("position", "velocity"):
            error = self.ref - self.rpm
            base = self.speed_base(new, error)
            # Track the existing drive effort across a live update. When I is
            # disabled, its stored contribution must leave the actuator output.
            self.integral = clamp(self.duty - base, -ceiling, ceiling) if new["speedI"] else 0.0
            self.duty = clamp(base + self.integral, -ceiling, ceiling)
            self.driver.drive(self.sign * self.duty)
        if not new["posI"]:
            self.pos_integral = 0.0
        self.tuning, self.ceiling = new, ceiling
        self.tune_revision += 1
        self.revision += 1

    def save_tuning(self):
        if self.mode != "stopped":
            raise ValueError("Stop the motor to save applied gains to flash.")
        if self.tuning != self.stored:
            try:
                self.settings.set_blob("tune_v3", json.dumps(self.tuning).encode())
                self.settings.commit()
            except OSError:
                raise ValueError("Flash save failed. Applied gains are still active in RAM.")
            self.stored = self.tuning
        self.note = "Applied tuning saved for reboot."
        self.revision += 1

    def stop(self, reason):
        self.driver.sleep()
        self.mode = "stopped"
        self.owner = None
        self.target = None
        self.limit_rpm = MAX_RPM
        self.ref = self.integral = self.duty = self.stalled_s = 0.0
        self.pos_integral = 0.0
        self.position_error = None
        self.hold_since = self.hold_state = None
        self.note = reason
        self.revision += 1

    def expire_link(self, now):
        if self.owner is not None and ticks_diff(now, self.last_contact) >= LINK_TIMEOUT_MS:
            self.stop("Control page timed out. Send a new command to run.")

    def command(self, message):
        action = message.get("action")
        client = message.get("client")
        if not isinstance(client, str) or not 1 <= len(client) <= 32:
            raise ValueError("Missing page ID.")
        now = ticks_ms()
        self.expire_link(now)
        if action == "poll":
            if client == self.owner:
                self.last_contact = now
            return
        if action == "stop":
            self.stop("Drive released.")
            return
        if message.get("revision") != self.revision or message.get("boot", self.boot) != self.boot:
            raise ValueError("State changed. Check the readout and send the command again.")
        if self.owner is not None and self.owner != client:
            raise ValueError("Another page is driving. Press Stop to take over.")
        if action == "tune":
            if self.mode == "check":
                raise ValueError("Wait for the direction check to finish.")
            self.apply_tuning(message.get("changes"))
            if self.owner == client:
                self.last_contact = now
            return
        if action == "saveTune":
            self.save_tuning()
            return
        if self.raw is None or ticks_diff(ticks_us(), self.last_us) > MAX_GAP_US:
            raise ValueError(self.sensor_error or "Waiting for a fresh encoder reading.")
        if action in ("zero", "check"):
            if self.mode != "stopped" or abs(self.rpm) > 1:
                raise ValueError("Stop the drive and let the shaft come to rest first.")
            if action == "zero":
                self.save("zero", self.raw)
                self.zero = self.raw
                self.note = "Shaft zero saved."
                self.revision += 1
                return
            if self.sign:
                self.save("polarity", 0)  # A cancelled recheck must not restore old wiring.
                self.sign = 0
            self.check_travel = 0
            self.check_start = now
        elif action in ("position", "velocity"):
            if not self.sign:
                raise ValueError("Run Check direction with the shaft free first.")
            if action == "position":
                angle = number(message, "angle", 0, 360) % 360
                limit_rpm = number(message, "limit", 0.1, MAX_RPM)
                # Choose the nearest turn once. Keep the fractional target so
                # the acceptance test uses the requested angle at the wrap too.
                measured = ((self.raw - self.zero) % COUNTS) * DEG_PER_COUNT
                self.position_error = (angle - measured + 180.0) % 360.0 - 180.0
                self.pos_integral = 0.0
                self.target, self.limit_rpm = angle, limit_rpm
            else:
                self.target = number(message, "rpm", -MAX_RPM, MAX_RPM)
                self.limit_rpm = MAX_RPM
                self.position_error = None
                self.pos_integral = 0.0
        else:
            raise ValueError("Unknown command.")
        if self.mode == "stopped":
            self.ref = self.rpm
            self.driver.wake()
        self.mode, self.owner, self.last_contact = action, client, now
        self.hold_since = None
        self.hold_state = "seeking" if action == "position" else None
        self.stalled_s = 0.0
        self.note = ""
        self.revision += 1

    def direction_step(self, delta):
        self.check_travel += delta
        if abs(self.check_travel) * DEG_PER_COUNT >= 4:
            sign = 1 if self.check_travel > 0 else -1
            self.stop("Direction saved. Ready to drive.")
            try:
                self.save("polarity", sign)  # Drive is already off during the flash write.
                self.sign = sign
            except ValueError as exc:
                self.note = str(exc)
        elif ticks_diff(ticks_ms(), self.check_start) >= CHECK_MS:
            self.stop("Too little motion to learn direction. Unload the shaft and check motor power.")
        else:
            self.duty = min(CHECK_DUTY, self.ceiling)
            self.driver.drive(self.duty)

    def speed_base(self, tuning, error):
        # Optional friction compensation fades smoothly through zero speed.
        assist = 0.01 * tuning["assistPct"] * clamp(self.ref / 5.0, -1, 1)
        return tuning["speedP"] * error - tuning["speedD"] * self.accel + assist

    def update_hold(self, now, degrees):
        if abs(degrees) > HOLD_TOL_DEG or abs(self.rpm) > HOLD_SPEED_RPM:
            self.hold_since = None
            self.hold_state = "seeking"
        elif self.hold_since is None:
            self.hold_since = now
            self.hold_state = "settling"
        elif self.hold_state != "settled" and ticks_diff(now, self.hold_since) >= HOLD_DWELL_MS:
            self.hold_state = "settled"

    def regulate(self, delta, dt):
        t = self.tuning
        if self.mode == "position":
            self.position_error -= delta * DEG_PER_COUNT
            degrees = self.position_error
            self.update_hold(ticks_ms(), degrees)
            if abs(degrees) <= t["bandDeg"]:
                self.ref = self.pos_integral = 0.0  # Inner I still supplies holding torque.
            else:
                base = t["posP"] * degrees - t["posD"] * (6.0 * self.rpm)
                pushing_limit = abs(self.duty) >= self.ceiling - 0.00001 and self.duty * degrees > 0
                if not pushing_limit:
                    self.pos_integral = integrated(self.pos_integral, t["posI"], degrees, dt, base, self.limit_rpm)
                self.ref = clamp(base + self.pos_integral, -self.limit_rpm, self.limit_rpm)
        else:
            step = t["slew"] * dt
            self.ref += clamp(self.target - self.ref, -step, step)

        error = self.ref - self.rpm
        base = self.speed_base(t, error)
        self.integral = integrated(self.integral, t["speedI"], error, dt, base, self.ceiling)
        self.duty = clamp(base + self.integral, -self.ceiling, self.ceiling)
        # Raising the duty ceiling must not postpone detection of a stationary shaft.
        stall_duty = 0.95 * min(self.ceiling, 0.50)
        if abs(self.duty) >= stall_duty and abs(self.ref) >= 5 and abs(self.rpm) < 1:
            self.stalled_s += dt
            if self.stalled_s >= 1.0:
                self.stop("High drive with no shaft motion. Check the load and drive.")
                return
        else:
            self.stalled_s = 0.0
        self.driver.drive(self.sign * self.duty)

    def sample(self):
        self.trace.tick(ticks_us(), abs(self.duty) >= self.ceiling - 0.00001)
        self.expire_link(ticks_ms())
        try:
            raw = self.encoder.read()
            self.sensor_error = ""
        except OSError:
            self.sensor_error = "AS5600 did not reply at 0x36. Check power, SDA and SCL."
        except ValueError as exc:
            self.sensor_error = str(exc)
        if self.sensor_error:
            if self.mode != "stopped":
                self.stop("Encoder feedback lost. Send a new command after recovery.")
            self.raw, self.rpm, self.accel = None, 0.0, 0.0
            self.trace.record(ticks_ms(), None, None, None)
            return

        now = ticks_us()
        elapsed = ticks_diff(now, self.last_us)
        previous = self.raw
        self.raw, self.last_us = raw, now
        if previous is None or not 0 < elapsed <= MAX_GAP_US:
            if self.mode != "stopped":
                self.stop("Encoder sample was late. Send a new command to run.")
            self.rpm = self.accel = 0.0
            return

        dt = elapsed * 1e-6
        delta = count_difference(raw, previous)
        sample_rpm = delta * (60.0 / COUNTS) / dt
        old_rpm = self.rpm
        self.rpm += dt / (self.tuning["filterMs"] * 0.001 + dt) * (sample_rpm - self.rpm)
        self.accel = (self.rpm - old_rpm) / dt
        if self.mode == "check":
            self.direction_step(delta)
        elif self.mode != "stopped":
            self.regulate(delta, dt)
        running = self.mode in ("position", "velocity")
        self.trace.record(ticks_ms(), self.ref if running else None, self.rpm, self.position_error)

    def state(self, client, request=None):
        angle = None if self.raw is None else ((self.raw - self.zero) % COUNTS) * DEG_PER_COUNT
        try:
            cs_volts = self.driver.cs.read_uv() / 1e6
        except OSError:
            cs_volts = None  # A diagnostic ADC read need not interrupt shaft control.
        state = {"angle": angle, "rpm": None if angle is None else self.rpm,
                "duty": 100 * self.duty, "cs": cs_volts,
                "mode": self.mode, "target": self.target, "limit": self.limit_rpm,
                "max": MAX_RPM, "defaultLimit": min(DEFAULT_MOVE_RPM, MAX_RPM),
                "note": self.note, "sensor": self.sensor_error, "sign": self.sign,
                "otherOwner": self.owner is not None and self.owner != client,
                "revision": self.revision, "boot": self.boot, "tuneRev": self.tune_revision,
                "unsaved": self.tuning != self.stored, "errorDeg": self.position_error,
                "holdState": self.hold_state, "tolDeg": HOLD_TOL_DEG,
                "dwellMs": HOLD_DWELL_MS, "holdRpm": HOLD_SPEED_RPM,
                "ceilingPct": self.tuning["dutyPct"], "atLimitPct": self.trace.at_limit_pct,
                "loopMs": self.trace.mean_ms, "worstMs": self.trace.worst_ms,
                "saturated": abs(self.duty) >= self.ceiling - 0.00001}
        if request is not None and request.get("panel") == 2:
            fresh = request.get("boot") != self.boot
            if fresh or request.get("tuneRev") != self.tune_revision:
                state["tuning"] = self.tuning
            if fresh:
                state["spec"] = TUNE_SPEC
            state["rows"] = self.trace.recent(0 if fresh else request.get("after"))
            state["seq"] = self.trace.seq
        return state


async def read_request(reader):
    # Browsers may split headers and body across several packets.
    data = b""
    while b"\r\n\r\n" not in data:
        part = await reader.read(384)
        if not part or len(data) + len(part) > 4096:
            raise ValueError("Incomplete or oversized headers.")
        data += part
    head, body = data.split(b"\r\n\r\n", 1)
    lines = head.split(b"\r\n")
    method, path, version = lines[0].split()
    if method == b"GET" and path == b"/":
        return None
    if method != b"POST" or path != b"/api":
        raise KeyError("Unknown route.")
    length = 0
    is_json = False
    for line in lines[1:]:
        header = line.lower()
        if header.startswith(b"content-length:"):
            length = int(line[15:].strip())
        elif header.startswith(b"content-type:"):
            is_json = header[13:].split(b";", 1)[0].strip() == b"application/json"
    if not is_json:
        raise ValueError("Commands require application/json.")
    if not 0 < length <= MAX_COMMAND or len(body) > length:
        raise ValueError("Invalid request size.")
    if len(body) < length:
        body += await reader.readexactly(length - len(body))
    msg = json.loads(body.decode())
    if not isinstance(msg, dict):
        raise ValueError("Expected a command object.")
    return msg


# Use an editable page on flash if supplied. Otherwise stream the gzipped page
# embedded in the comments at the end of this file. MicroPython skips comments
# at compile time, so the board never holds the whole page or its Base64 in RAM.
async def open_panel():
    try:
        page = open("servo_lab.html", "rb")
    except OSError:
        page = None
    if page is not None:
        try:
            return page, os.stat("servo_lab.html")[6], 0
        except OSError:
            page.close()

    source = globals().get("__file__", "main.py")
    marker = b"\n# SERVO-LAB-GZIP "
    for name in (source, "main.py", "smart_motor.py"):
        if not name:
            continue
        try:
            page = open(name, "rb")
        except OSError:
            continue
        try:
            # Read flash in blocks. Unbuffered readline can otherwise perform a
            # filesystem call per character. Keep enough overlap for the marker.
            carry = b""
            offset = 0
            while True:
                data = page.read(1024)
                if not data:
                    break
                span = carry + data
                start = span.find(marker)
                if start >= 0:
                    page.seek(offset - len(carry) + start + len(marker))
                    header = page.readline()
                    # Each line is "#|" + 1024 Base64 characters + LF or CRLF.
                    line_size = 1028 if header.endswith(b"\r\n") else 1027
                    return page, int(header.strip()), line_size
                offset += len(data)
                carry = span[-len(marker):]
                if offset % 4096 == 0:
                    await asyncio.sleep_ms(0)
        except (OSError, ValueError):
            pass
        page.close()
    raise ValueError("Save the complete Servo Lab script as main.py on the board, then reset.")


async def serve_client(servo, reader, writer):
    page = None
    line_size = 0
    try:
        try:
            msg = await asyncio.wait_for_ms(read_request(reader), 1200)
            status = "200 OK"
            if msg is None:
                page, length, line_size = await open_panel()
                kind = "text/html"
            else:
                servo.command(msg)
                kind = "application/json"
                body = json.dumps(servo.state(msg["client"], msg)).encode()
        except KeyError:
            status, kind, body = "404 Not Found", "text/plain", b"Unknown route."
        except (ValueError, TypeError, EOFError) as exc:
            status, kind, body = "400 Bad Request", "text/plain", str(exc).encode()
        if page is None:
            length = len(body)
        coding = "Content-Encoding: gzip\r\n" if line_size else ""
        header = ("HTTP/1.1 %s\r\n%sContent-Type: %s; charset=utf-8\r\n"
                  "Content-Length: %d\r\nConnection: close\r\nCache-Control: no-store\r\n\r\n"
                  % (status, coding, kind, length))
        writer.write(header.encode())
        await asyncio.wait_for_ms(writer.drain(), 1200)
        sent = 0
        while sent < length:
            if line_size:
                line = page.read(line_size)
                if not line.startswith(b"#|"):
                    break
                chunk = binascii.a2b_base64(line[2:].strip())
            elif page is not None:
                chunk = page.read(1024)
            else:
                chunk = body[sent:sent + 1024]
            if not chunk:
                break
            writer.write(chunk)
            await asyncio.wait_for_ms(writer.drain(), 1200)
            sent += len(chunk)
            if sent < length:
                await asyncio.sleep_ms(0)
    except (OSError, asyncio.TimeoutError):
        pass
    finally:
        if page is not None:
            page.close()
        writer.close()
        try:
            await writer.wait_closed()
        except OSError:
            pass


def wlan(ap):
    import network
    try:
        interface = network.WLAN.IF_AP if ap else network.WLAN.IF_STA
    except AttributeError:
        interface = network.AP_IF if ap else network.STA_IF
    return network.WLAN(interface)


def start_wifi():
    ap = wlan(True)
    ap.active(True)
    try:
        ap.config(ssid=AP_NAME, security=3, key=AP_PASSWORD)  # 3 = WPA2-PSK on ESP32
    except (ValueError, TypeError):
        ap.config(essid=AP_NAME, authmode=3, password=AP_PASSWORD)
    return ap


def serial_response(servo, line):
    seq = None
    try:
        message = json.loads(bytes(line).decode())
        if not isinstance(message, dict):
            raise ValueError("Expected a command object.")
        seq = message.get("id")
        servo.command(message)
        response = servo.state(message["client"], message)
    except (ValueError, TypeError, KeyError) as exc:
        response = {"error": str(exc)}
    response["id"] = seq
    return "@" + json.dumps(response) + "\n"


async def serial_console(servo, poller, source, sink):
    # Read exactly one available character at a time. A longer stdin.read(n)
    # can wait for all n characters and delay the control task.
    buf = bytearray()
    recording = False
    while True:
        started = ticks_us()
        for _ in range(64):
            if ticks_diff(ticks_us(), started) >= 1000 or not poller.poll(0):
                break
            ch = source.read(1)
            if not ch:
                break
            if ch == "@":
                buf = bytearray()
                recording = True
            elif recording and ch == "\n":
                recording = False
                reply = serial_response(servo, buf)
                try:
                    for pos in range(0, len(reply), 48):
                        sink.write(reply[pos:pos + 48])
                        await asyncio.sleep_ms(1)
                except OSError:
                    pass  # Host disconnected during a reply; the lease will expire.
                break
            elif recording and ord(ch) < 128:
                if len(buf) >= MAX_COMMAND:
                    recording = False
                else:
                    buf.append(ord(ch))
        await asyncio.sleep_ms(2 if recording else 5)


# Servo Lab BLE protocol v1. Every write fits the default 20-byte ATT payload.
# The UUIDs, opcodes and snapshot layout also appear in servo_lab.html.
BLE_SERVICE = "493a95c8-ae75-48a4-bbf8-daa9dc384cbf"
BLE_RX = "493a95c9-ae75-48a4-bbf8-daa9dc384cbf"
BLE_TX = "493a95ca-ae75-48a4-bbf8-daa9dc384cbf"
BLE_OPS = ("poll", "stop", "position", "velocity", "check", "zero", "saveTune", "tune")
BLE_MODES = ("stopped", "check", "position", "velocity")
BLE_HOLD = (None, "seeking", "settling", "settled")
BLE_VALUES = ("angle", "rpm", "duty", "target", "limit", "errorDeg", "cs",
              "loopMs", "worstMs", "atLimitPct", "ceilingPct")


def ble_snapshot(state):
    # Little-endian header + 11 floats + count + 10 bytes per trace point.
    # Rare fields (settings, faults and notes) follow as a UTF-8 JSON object.
    rows = state["rows"]
    data = bytearray(65 + 10 * len(rows))
    flags = ((state["sign"] + 1) << 3) | int(state["otherOwner"])
    flags |= (int(state["unsaved"]) << 1) | (int(state["saturated"]) << 2)
    struct.pack_into("<BBBBIIII", data, 0, 1, BLE_MODES.index(state["mode"]),
                     BLE_HOLD.index(state["holdState"]), flags, state["boot"],
                     state["revision"], state["tuneRev"], state["seq"])
    offset = 20
    for key in BLE_VALUES:
        value = state[key]
        struct.pack_into("<f", data, offset, float("nan") if value is None else value)
        offset += 4
    data[64] = len(rows)
    for row in rows:
        struct.pack_into("<Ihhh", data, offset + 1, *row)
        offset += 10
    extra = {}
    if "spec" in state:
        for key in ("spec", "max", "defaultLimit", "tolDeg", "dwellMs", "holdRpm"):
            extra[key] = state[key]
    for key in ("note", "sensor", "tuning"):
        if state.get(key):
            extra[key] = state[key]
    if extra:
        data.extend(json.dumps(extra).encode())
    return data


class BluetoothLink:
    """A single BLE peer. Only the normal control task can issue motor commands."""

    def __init__(self, servo):
        import bluetooth
        from machine import unique_id
        self.servo = servo
        self.conn = None
        self.lost = self.ready = False
        self.client = "ble-" + binascii.hexlify(os.urandom(6)).decode()
        self.name = "SAM-" + binascii.hexlify(unique_id()[-2:]).decode().upper()
        self.out = self.parts = None
        self.after = 0
        self.tune_rev = -1
        self.ble = bluetooth.BLE()
        self.ble.active(True)
        try:
            self.ble.config(gap_name=self.name)
            uuid = bluetooth.UUID(BLE_SERVICE)
            handles = self.ble.gatts_register_services(((uuid, (
                (bluetooth.UUID(BLE_RX), bluetooth.FLAG_WRITE),
                (bluetooth.UUID(BLE_TX), bluetooth.FLAG_NOTIFY),
            )),))
            self.rx, self.tx = handles[0]
            # Append while the foreground task is busy. A read atomically drains it.
            self.ble.gatts_set_buffer(self.rx, 1024, True)
            self.ble.irq(self._irq)
            # Flags, complete 128-bit service UUID and complete 8-byte name, 31 bytes.
            self.adv = b"\x02\x01\x06\x11\x07" + bytes(uuid) + b"\x09\x09" + self.name.encode()
            self.advertise()
        except Exception:
            self.ble.active(False)
            raise

    def advertise(self):
        self.ble.gap_advertise(100000, adv_data=self.adv)

    def _irq(self, event, data):
        # Never parse data, access the encoder or drive the motor in this callback.
        if event == 1:  # _IRQ_CENTRAL_CONNECT
            self.conn = data[0]
        elif event == 2 and data[0] == self.conn:  # _IRQ_CENTRAL_DISCONNECT
            self.conn = None
            self.lost = True
        elif event == 3 and data[0] == self.conn and data[1] == self.rx:
            self.ready = True  # _IRQ_GATTS_WRITE

    def release(self):
        if self.servo.owner == self.client:
            self.servo.stop("Bluetooth connection lost. Send a new command to run.")

    def close(self):
        self.release()
        self.ble.active(False)

    def _execute(self, op, payload):
        action = BLE_OPS[op]
        boot, rev = struct.unpack_from("<II", payload, 0)
        msg = {"client": self.client, "action": action, "boot": boot, "revision": rev,
               "panel": 2, "after": self.after, "tuneRev": self.tune_rev}
        if action == "poll":
            msg["after"], msg["tuneRev"] = struct.unpack_from("<Ii", payload, 8)
        elif action == "position":
            msg["angle"], msg["limit"] = struct.unpack_from("<ff", payload, 8)
        elif action == "velocity":
            msg["rpm"] = struct.unpack_from("<f", payload, 8)[0]
        elif action == "tune":
            changes = bytes(payload[8:]).rstrip(b"\x00")
            if len(changes) > MAX_COMMAND:
                raise ValueError("Tuning request too large.")
            msg["changes"] = json.loads(changes.decode())
        self.servo.command(msg)
        state = self.servo.state(self.client, msg)
        self.after, self.tune_rev = state["seq"], state["tuneRev"]
        return ble_snapshot(state)

    def _receive(self, frame):
        # RX = request ID, opcode, zero-based part, total parts, 16 data bytes.
        # Only tuning may span writes. Never apply a partial set of gains.
        tag, op, index, count = frame[:4]
        if index == 0:
            self.parts = None
        if op >= len(BLE_OPS) or not 1 <= count <= 49 or index >= count:
            return
        if count > 1 and BLE_OPS[op] != "tune":
            return
        if index == 0:
            self.part_key = (tag, op, count)
            self.part_time = ticks_ms()
            self.parts = bytearray()
        if (self.parts is None or self.part_key != (tag, op, count) or
                len(self.parts) != index * 16 or ticks_diff(ticks_ms(), self.part_time) > 1600):
            self.parts = None
            return
        self.parts.extend(frame[4:])
        if index + 1 < count:
            return
        payload, self.parts = self.parts, None
        if self.conn is None:
            return
        try:
            reply = self._execute(op, payload)
        except (KeyError, ValueError, TypeError, OverflowError) as exc:
            reply = b"\x00" + str(exc).encode()
        # A newer request (in particular Stop) supersedes any pending notifications.
        self.tag, self.out, self.offset = tag, reply, 0

    def step(self):
        if self.lost:
            self.release()
            self.ready = self.lost = False
            self.out = self.parts = None
            self.after, self.tune_rev = 0, -1
            self.ble.gatts_read(self.rx)
            self.advertise()
            return
        if self.conn is None:
            return
        if self.ready:
            self.ready = False
            data = self.ble.gatts_read(self.rx)
            if len(data) % 20:
                self.parts = None
                return
            for i in range(0, len(data), 20):
                self._receive(data[i:i + 20])
                if data[i + 1] == 1:  # A Stop discards anything queued behind it.
                    break
        # Limit work per PID interval. If the stack is full retry on the next tick.
        for _ in range(2):
            if self.out is None or self.conn is None:
                break
            i = self.offset
            n = (len(self.out) + 16) // 17
            packet = bytes((self.tag, i // 17, n)) + bytes(self.out[i:i + 17])
            try:
                self.ble.gatts_notify(self.conn, self.tx, packet)
            except OSError:
                break
            self.offset += 17
            if self.offset >= len(self.out):
                self.out = None


async def run(servo):
    server = usb_task = radio = None
    if RADIO not in ("ble", "wifi", "off"):
        raise ValueError('RADIO must be "ble", "wifi" or "off".')
    try:
        console_poll = select.poll()
        console_poll.register(sys.stdin, select.POLLIN)
        usb_task = asyncio.create_task(serial_console(servo, console_poll, sys.stdin, sys.stdout))
    except (AttributeError, OSError, ValueError, TypeError):
        if RADIO == "off":
            raise ValueError("USB console could not be opened on this MicroPython build.")
        print("USB console unavailable on this build.")
    if RADIO == "wifi":
        async def client(reader, writer):
            await serve_client(servo, reader, writer)
        try:
            gc.collect()
            ap = start_wifi()
            ip = ap.ifconfig()[0]
            server = await asyncio.start_server(client, ip, 80, backlog=3)
            print("Wi-Fi:", AP_NAME, "| Password:", AP_PASSWORD, "| Open http://" + ip)
        except (OSError, RuntimeError, MemoryError) as exc:
            if usb_task is None:
                raise
            print("Wi-Fi startup failed. USB control is available.", exc)
    elif RADIO == "ble":
        # Even constructing an inactive WLAN can allocate the ESP32 Wi-Fi stack.
        try:
            gc.collect()
            radio = BluetoothLink(servo)
            print("Bluetooth:", radio.name, "| Open servo_lab.html on your computer.")
        except Exception as exc:
            if usb_task is None:
                raise
            print("Bluetooth startup failed. USB control is available.", exc)
    else:
        print("USB-only mode. Open servo_lab.html on your computer.")
    try:
        while True:
            # Time each interval from its actual start. An overrun yields to I/O
            # once and resumes sampling without a burst of catch-up PID updates.
            deadline = ticks_add(ticks_ms(), PERIOD_MS)
            servo.sample()
            if radio is not None:
                try:
                    radio.step()
                except Exception as exc:
                    radio.release()
                    print("Bluetooth stopped. Reset to retry.", exc)
                    try:
                        radio.close()
                    except Exception:
                        pass
                    radio = None
            await asyncio.sleep_ms(max(0, ticks_diff(deadline, ticks_ms())))
    finally:
        servo.driver.sleep()
        if radio is not None:
            radio.close()
        if server:
            server.close()
            ap.active(False)
        if usb_task:
            usb_task.cancel()


def main():
    driver = Driver()
    try:
        asyncio.run(run(Servo(driver, Encoder())))
    finally:
        driver.sleep()


if __name__ == "__main__":
    main()


# SERVO-LAB-GZIP 57669
#|H4sIAAAAAAACA6S72ZKrSrYt+B5fEbXLrO7Jy9oJEkiCPCevFa3oW4GAN/q+ET2U1XfVe31ZuWKt3WbmtXPqhq0lIXCfPn02Y44ZIf+P/y3uomnvk898aur/8fEf77fPOmizv/+UtD+9byRBDN6aZAo+ozwYxmT6+0/zlP6M//TL7TZokr//tBTJ2nfD9NNn1LVT0oJhaxFP+d/jZCmi5OevD9+KtpiKoP55jII6+fvp2y+zfk6L6e9RtyTDn8ROedIkP0dd3Q2/k/y/I0hABMl77FRMdfI/rGRYuk85CD//3//n0yKV9+X42Q9dmUTTf8DfB338R1201eeQ1H//qQCyfvrMhyT9+09xMAV/+/YWNk77exz83z/prt+HIsunzzNywj4fefKpzkD57lP/LvSTnKe8G8bPf8unqR//BsNZMeVz+Neoa+Cs67I6SYG6I9x+TfvLx8cjL8ZPDtz7tLp0WoMh+QQ3amCcdkziz7mNk+ET7PfTEuRPrU/a74Pl7wO+fTrJMBZd+3n66+mv34X9mPsWE3V9AYSESd2t3z6DNn7fDOqx+wyWoKiDsE4+V6DgZ/DJkcZnMP3t4603UHuMhqKfxr+ORf3XbshgjZM/Pj5+/v//8/Glv86qn5ymPj5lgWZVi/29+p8/f56vn1wSDnMw7MDCyO1/acEP3WRJhZLZj7efsg7s+7NLv2z5D3b8/Dewwb98vq0PnDlORTPXwQSM0w11DII0+QABC6zYNyDS3lJA7AHzdUMwFUvy+fbpL3E1fvsSMffvCP5a7etpNCRgbNd+JGkKHnypEkRBnDRF9OUZEIXZXIClIyC8ad7xUSTjd68BgUD6AvQAnkqHJHnf/ejeu0gHkBFAzeqzaD/XvIjyr/XGzybYgeM/R5CeIAS+fN+8hYAPYGQfDFMLbJ8X/cdXBHRA02H868eXsYAxQJiAoBm/NvBrNH6XDLQBgmdw4xsw1RwX74umi4u0+L7SB1gR7GQownl6zwIK1/tnAEKza7P3OxC6fxm7
#|7abPsatBiO7vm82Y1Esy/vWdWR9fi30DykY1WOM9sd0/QTYUy3ejvzcNnkdB+1YnBJlSvxVJmjCJ4/fVn9QAisHd8H2570EP5I2/JN0P+wJb58H09WhIRoAfSfzxxpzxV3Xf+36r+2dNvpT+YaG3tX97Pn77yLsVxM/wpe1bCFAYAE4S/Jbi7xW/fPD5hbwgOn5Y/bsxhuQ1F0PyFX4gfn7zBLgXAH/+ghO/y/+4A1q/Fwv6vt4/wNgvA3bR/CXlKyDfy49v206/6t59wU0x/H4DICwYlhNU4SFoqvXx0x/w6iegQwpi563NWwwoBm/106IG6/+6y+8O/g1BP3jgh2T4t/Ev/0z3twEjMHMAcdMEQ/V23wiSKsrf5ii+ovvje2SABbt5iJLvC34DgVAAB//Ar++e+LHlr/wDW/nJ/OHZ7xCgAvf+fg9vK313+dgn0Y+g/r74Z5BO3+H4I/q1FIxA8JdjwF7e0jVwu2iD+hds+7N93tABcOKNesBMf4R+kPl91yZfMTR+/D56/2y/z1/t915T+SX7/smaf0qbBmDOW1oQfyXV1H0DT+tkAh++fbzzYw4BCE3z+8bnzz//AhbvuPhCmA7UDHD7K17THxv6Venvdz7+bIJv7wUBUWizt1AQv03wPdLA7TdM/hKBfzTGW/ePNlk/k3Yphq592/i92e819h+3OBZZ+86x5L1M8r4CSZ0BfGze11MS5W0BGMbHOhRvL4LlvydcD6R0X1v74hK/WPyHu/6gE1heZ01FsCyQCJ//xyetqcyPpNCToSnGr2IG4hPITcDmwOqAnAAs+gLtd90AcJwl335R+sfSXTiBJAZW+AjeNftXy/5h7a9J87vmv0F3//Y1EgBv8iXwC/Z+wPD+7Q/Q972GAGit/4DSIO9+/fhFFMbfL/vx27IgIr64zQ+DpN27MrxdBqwVF+9AHv/28XH6y6eaFN8R7B9c2XbDLxFTAM8XYB5A2xlEyG/B8w0k9OevkQMm/DmoQXL/UtR+lAwgK6lT4JTz
#|X/7nM/+pQX+R9kvp+K/Ui29/KhhJANDh7ZCPdwgBZ36vnIAiLMnnb1gB4Bgg3Pea/ju8+8J4AHvfa9kvwBZ//rDnG30mMOfnABRQkBfJNv2CdvncBO3PAMrjLzL3JubvnOiGtzG/NOiBov1QvNlMA5QEmfHb8DelfvNcIC2p4/Frm+957wWAiBDYEzCx70j+h/Ldjckvc37UX4DyBQDrN3X/Da1AtA7AOygIje4fnPKvfQKmfT35A05/vHH6e7kA6oyfydYD6xXT5zudQQPwzqXfJeCPzPtFk6gbQD3v3wELsuzPKPqjqIARwPs/oLl9UxZQOd958SPygRmbL4O8NX6XiDdI92+e0P4OMN6bfldM7C9fjKD9ofaP3f4TAP9Rcn/0Dr8b+4c8fDM5kME/2MMXC/lOC5vuneJJG4O+I3nLCmJANabiq4zuH382Oxi6RUn/lc5BVLXdCmI/S35Y6Qf8gXG/6fHxz3T+HsJ/UHr4nibf2cOf3fPxm3uAbS7fbfMnfPsVjoCo38Dp2z8rQd8+mnn8ssTvUxb4AZAk4Lh/pBTfQfBr0ncT/qG6/pmD/T4vP/8V9/r4z3Kvz3/BvT5+415/rjKPd5VRyXdp+WNXFyYAMd/CZxAM7y0tXQEYffr7gvwL6vyCzm/u+vHWBuT7m8oJFi2TgsKaHw+e/d6PWRr3eJIm+ylYn7qpOQLDMp8/kRb4/NO3z6fw4DX78QlGmKT68ECD8Emq3qckqMy3D9YFnZZlfWrmp6DossAy3z4FlZZtRlDvnxSYp2rvjk8RHkDoQ/ua+kOUwIJ53AfQhebBR5ISZOHhffvkhIf6lskBoeSnTpoPgbZl0vzUbVPXQONIqgwQqwoqZ4JVWIVVHx9AK1rTPVO4849vYNID3Pz2+TBJhlVIU/r21lADWzY/v4b8FWgJZHyyDvu2AE/K8id4+vGrjE9ekxkwmmKB9iToJL+rA7T/st+3T4ZUyDtr/Sb3Pez7Dj5+s8B7wp1VWZOUv31aOksL7wtgOsFk
#|6ceXrYC5weblLw0Bp7BYwwY3wLiPH0sAH/Ds1xJAZxL8o9+h8fm1YxXs8C3noZmPX1V5Chb77ZM0BQuo8MGZGlD37UIw4+10G5jw7S/1h75vt7zv/WNAgFHv2R/fN8iwpAwEWm81/mHsXz8+/zv88X++8+PnNIiS/+vHVQMqw9++/6Lk379urckbTf6GIcj3zyAV+zrY/zauQf/v4xD9bR7qf/v6Bcz7Mbx2afrvIWgjrti3GCHuZkZS5PuHzhSSxL8uTQm8XLqY/Jc/FG+yzh1cZNjXx/X9GpGsTVpIbDxOQBTNvIXdO/DCBrS/hmxvnlTHyEhSvHyNX94vCq1CorDp9o7vb0nH+yb7nkpl7q0lnFq1DccA8lLl/cj4el62/rgi3vmUR+/Pp/dd+kseyk73h662nqu+F8nOX/pm7xfha+o9HpOnB64e76kBCh5J+0O90tQc3J3cfw9yvsZ/TVUL2+wVp3s/eytVfdnqS2hFXQTGOOdTzL/HC295lPq+DEp3NB9+eCdKD6hGfWnNPL9UrW64gRGT5+Zv/ajxN/tlJO+R+f2Sh08b3IO+jPD1KFnnZ3XloztxvJ0iKF9WeHxtSoeOr/lft7SAj59lsm0pcxwnsFvm+qUqE3JX1/m61OK74JZwBOMERVeM9rW098NE4IcvIu9MVd6dgeA7DpGrJt9guIDPhKdSDSkUWUavdC0YYZiIW+mBCPKUvCjuYubHVObdPRI3SXIH4XBnPRJCv+TlUfOMVoWRwH97Mx8UeM+YgPWxLa/uou1VLMmQq3JUvETiKYrDzuozJdlJZLWlMIa22J3afNOk9lKhRbFMFRFh2axXGDBP5xf6rJBAHxVhJplEWJtKqONG5J4syB5FjmmjkWUoS4XwlAozs8SQMtkznYHckQaOEkaKh0iIwkeOHAcj4qVjlJ+PwVpZQfSeSnWWngb+dJIVYnLUh8Lk7vh0qY0ytdh05l/zlwYrpvkqRPSKskJpZNnp1J4ngmZ3Mn6e92la4VLX7NmIdRXa
#|Ub1RnQHiEEdkLHY3T4xzClYvPwt46i/lQfvhEJCn6KXIA6tleMpfSq5Hz0Z1T+6YP77qaRma7qZBEJK8XH5hzNbHSiTZm5eh3N0E2+mpyMDN21OyHq8MCksNIQfV9li86cmypwWpE1o6RYdTgwo8C9kENFWHIKNnCZXEqrPOWxhd7cpSzca+CaWkalVrx9hquTW7q/DGT5fCpHrZKmxU28dwgRj1Pof5vKC81NKKfhbC0Zsj3lt7VwDxCfwTl+UskQ1r5AwRH8ZWqSarpKW3nlzSqcwqlRjsHjsOvqDuRmddsvaaUDyp6ko3zzmqvZA2zg4XP1zXOGFkBOVScb1dcEZXzG2tRVpk61J5PrS2UNyh8AuvCDciqS9RXlu+TPpjwpDQEwkpDZ9R5lG28T42KACMqxbNgrkIFmEHqRiojXs9ieX+uo3Mc3jUjcOTVUholSkMF+vcXyV8Ztx+jJ86z2zKNaSKY2s7+gYL1fhLLjEjGRv0QaorRa8sQroINRj8HeQzLa4iR3YGPWVyS24sAActJCEQ0oYBU3eEHcnHTlkCZ2fPhIrxO2/4CdVj97MRjdQJ5wsyuQGIELg1r2gxEnayEmm7E+O1pekUl5SsT+iXIWHZaNEIKQfG7NFEpMjr1jCg7JAG8mLcVd1XjGMyTAP/K6bKtDC7FswgaKiBvxiE1GuTlFjaM4ycClheMIqcRlgVM8Wcm1lfMKecD9kksihKotgFeUimSrLX7nHK9YWjOtswzZ6TIhvNbY57Yk5hPi0Aa1grnALaXaOL+0zDk3cbb8qNuDV8PLjBc1+ma11OvTPftGIv11s/nlMhvxOjJ96wdesMQ+5HhII4AYAIxVP5TkpOz54ErT8MpOIEqyo8xPJ1ROjuTWCrTOCIkiHNUAiHhuer9+VCNH4Tt+iCQrcbujwxoSKLaakqyDg2bl4r3DivkmlRfq28Kg21yatp2Ez1LO1AOSxOsEfEBoW0qm2ZMa27GGXzfRMmp67sOOyPkLcequJ1u3zSi+RqDJDO
#|1WuRePbLSoZ9CKTQgSxeTU65aXl6/bw8Od1M1kochbXcBb1COlNRTWHNHplXBEF1VKsEzS/fitUOpwKtL6v9qmyC0r9G10ddBuHwWLvQvsSte4qfNx7dbjS8EdC1Fa9JK/brHi/sijZNcqXXET+gw1v4Cfae9ArmeletHcQ1ZwnpihvOhdM7+MJ4WnKNMIid5z67XKmANiyGo+1+7q6j0jcpbXFxeiO7x9yyi+4+FiMOIcF7tgBfAiS2kfiYA/VxM6Z8tVpLpUZ4tfZIOy4ofr3Yyp1C754cP08Q7rn8tr1kN0AS/NaYtOcJCOEiAkHZ4nH0k+rb7ej3xEXqr48Dxn1t0cbTsizuUo0zT+bHBYlPzWLCBHa9VPHu88YuT3d9EUyE9B8ESXHw/iK27PYIOjTYsvkhy71VNc+eYF3bu1xTAM+YS3tzcZHxAGmsCyVB62TkUmNlt9IvsVm2xfSp5HMD7dcHKt5fLsfar9SL7lWVyqKO8zzyWkRpeC5bM6I33oTK/RK025gcnWr7ydywsfV4EDisGMRzk0O0TJ309LT6Z0l54nS+DF60X/DL+RYcVnhR8wFfrJsUlz5RTD12U9IYwtkni7hPatIbwjjScdEczQTbsDefZRMTt070VFWcHTMrX8XQ+ir05swVhM3zWA/dD2s6Z0H/egVzeUBCCVvE5JxrRiTOmfGSHJBtz7SGCVI1VgeyO9gJFqQwEkofkiQFtpMyFxeHfcObCcNODmZgESrddyZkgsczVQozjkCPSp57RsbgOLfbSrru0ksYtEXveuKFc+l+aZJH7LgT11HPiEFRh2luktnXrG1Aj5a0XfEpmrQ2Vqek0oYQUVj5RjmiSQnIoNtWsNaXclwyP2iUeOzHSY9VK+kOVMp3Hn894QHKFPvZGOjOVKcgQ0Kn0xpzctDHoxTr2vEDCkW5B8TaT4vjc1RDCpzMZf5U9WN3p3ys72C793a5rq1Ii68PtrZDtjwLUdWQkNAVr/WaIqOs04S1I1fulD/2pHbrXHui
#|++NF2YRb3zdbvbVPuykrfr8KqSxDWcA5NzQUtnvH3OamEITxQLTKcUznvnZIEr8KYaiKUiAmie1iKbDq63DNLhD02P3VWVf54pX5JYFfhqAj404NiKJZYik3xbp6FhNUD3Yb+lW86j0RI8BK1WVBW5h3eHkmaLesoTRJcLcBLMRVpkXnI7UbUSYdwxa9IVeVic8IpLAwL/cbbijptu0rN415eH4qCgGgMlsdRhEpsH4PcZPrHqfteNhtW7sOTmjHSOjt6MV6ML02Ep51GPFOiHDfqpjdyIG+xlfXrcWOH9iGRkV6syk7829q1mnlchIEPAhj4ZFHh6QFhXE9+cdNXzr1oWbVvGvdQ74OaLL1wRk+pYxwpfKCzceTSEr+wOvlfcjJnNsCDsoiOFz9YQxurgBoVy5UDXbzFgtBr/TrgR/KESG4HfI05p6I4nqKBs2VFzLFIXQ/JtgMR6VyVlznPHOdbgkjpgMlTvPGe6rD35twAoXOw3F3Y57GMXjW9YnGiirTihPTlw0AGx8vV3WDg8Ua94lZ0vT64LxAYTPA/2/2pqt85DIb6t3BZrzKSlezuBfUfWrYc0Wxp5i/Q/Guv2gjCo1ElLck3Ykx9KL+vBzefg4R+EmK45S9AOiVkb33LxuQWX9nnfEumg9C9DeqFwJdPtceFJxfBcnFIJ5TaU4RRiuv6Zgp/DV4iFy67ZwJ6NArF3bNDdchZxiAoYF7A/lpQi+iXBt94SsO9kiZhzAs0VzBbh/3Bb3pQ1/ds8O7K8xKTf1elwAP9+tFTPrtbqABhl1jaVAldysqIW822Jzo4ShyN1XvuS9WhEgVkLjDiUGtTzHGBpm/+BvjzePCta6jeI+HOlqKXQ2G9TxunTRjRh11zI4oMCEEWFAhEy4uVTFUr9JIiWV1g7EJ3n+UXSnVV9CzCgPA8h1QXyXk0rvVJV2E1hhwGVSEW89XSYteMjh7PJ0Dotdn+cwzRCcpy6SXuA5EX5hBW0C2VjFc7gVbi+ORJylRU0EmLVp9WVN8
#|nvGXeAfXEPq8mKJ9OWDlAbO3SdvPmFY+rOwxstOIyP0Fz+pRFHmJPw9dalSXi3fhy6e7jMRxFhR6Z0haabNX9aQiU7DGXpKw11gvip05iY9elsUnqBvtVOkZZRtQ1ebUZEaM8dkRNnt273G4tTAI9fRercScYO91wsJ22ViHdW8WKm8mdc5F5Im4jjnonXJ9PgDDk6Be6pDQKifhMa8mfln32Wjgk8E8TY1YW7k8XIEVCi9twppJDUC8n6YUjwbN6lJwHQlj9+M83wOrl41FrAInmThtBC0UaipiqLs8ckYeGi5diKlcoruWAjq9v8bx+qTCqQpv/lkgsb0vrc3yrhyJI1Cs0Vf+3o8XoUsbaXntI1J7Zq6mTj+1FNISVH7NNbMUoJJ1y4qqZuVQg728P09Wz716wV69bqyoNcTkk3GmlavKkSGnxn7gJvkomtrtchK5UX+sWJPj5HrUfDpu8p51FVXLC5I5UEYoj3rrGmj1g8stCurL1Ka8O1AKWxyHEzIK9ThNlOtg4yQ6zmMKCKLMFxmA5OEh1zB+cBJ+Qananei5AUl7Q/LLOovPHcITP/P10n2MPHl78dSQGGrtIKIXWef1ShJIrjnPAs1C0NypBKArqC/jFJFGJ6XHEHmSI+2WORO1zrfV8Ej2TDKHxc+BkXI9llIUoyoo1og7cF9urppln2K9G6fRS3XmdO5gFyKJ8TRA6QTKz6SqhBRz8RF7gtxtMp+0gFCd9+Rw5wzwGarsBhxtzE4NfVzk9DO+OqM/tCyPoBMeLQdr3PXUqD0bqY+mqsshFMNgtsyB0QQbTXyERGF576dORY3bybvW56G0LrGnPjYPKY2n0DevLLnOBeMVktDcnBhCV7yXTuUQhYvTnoNuv9yu/onzzw7F8rbQLufzvgu1aSdVHFDLkGV0J9pz6c/n4SxYr/AJubI9WBV09S1RuDnkKoq2e+f8GyZmUEU+LCLdiuFUW6iJHPRt5K1jtuBlR7YzJ8ZXTYB17xQgRkGroqbvHI0ktH1P
#|Ty9NCx+toRLmLa7VNuH3ozk7pybWsEucyX5zi6t+iZDH+dnUKEDaTp3S1snhrY7ay9mSTNqYZSmi/R00ksQgZPI4uaYbea95Swl9HoYSx7TahUCbppsGDB3rlciesDUthgcTnP7whu4UTy93ZFR95ZJXcH29lvhWEXwxkucxVdEF2Q+LdnUhfFxcISAFuNrL+El1OZ9JkiReJ1PqJDNqkcfwWnOZrKQw4f2QevFRrFc928DLgi1sMHYL/YzNHQqQV3ztr8Kzw4MmFJE0a236fhuOULJvPaHd3RnDOvweRFHmJiTahNEDgjgnYZ9mDNPxfrIZvp05bI8cuIeeaRJGI03jOG8RN8xAbLLEwsHTGNEHLPZ8BpgUq9glx6PLkQdGVO5l4D/9nBJ9bZR9pRGMrT57otAxyQV/BVxGlPIQaK1pzSK83jQ3hXvptSqivO4ogaCr0e7DcBuD96+CLu10j8L2VB26olxZ6EayNLrP021c1Fv5Sh3gCjREpsfTxZ0Xnj0fVIHUZ9wtGaNeDcCF5ifRyNs23Xlxuy0Izg8YnpCvIn6cYu2K01NwigA3wW8Ffj9V9/BZ33mLMjfFkYHWzeti4zRj8V5snJSaM9SejPTBft3X51k+5eeuvoT7vTkmg+lo5EljzeYcfei4txtsWyKX3BFncuhogzrDe/mPZCF9W5UGSDgn+OyoNGHPd2S5AgpeSNlc71up3ThdhnlTT/hTNxnEbFtQARXpgHCCvJIOeSbIV/eKjdc94OnCjTeTvVusz9rRfVJfen/MfEGbAju+LEdyGfk6Xyv6wqUHKsb0tF5NfAwDYtDE1/l0G86v1mW7yZxxlJaeGyKLj6UojYlYknM4ntGH3k4TZQeqA6UyETlFsWpMfmk6XixIiY6scrNRvOhQlnwpZra7PO0KKyc9Efkk+AtNoN5THE8abJyQCqCLU8WDtJOOcZ4HltivG+vQaSFam/gsX4ISD6Pqnm5OzZEwMwo7Uz5E1YYrx2UvmtfO0Ua7VenugAmz1osI
#|HWB0XUkYnG5fp6q0Q5IWYxzVTqVOLATysA/RwQHR105SUURJVyC37QToUTOO+QIAqc1rDJXhlI3dp3mDMEYubuvlhjPcOZlYAvZST5gtXjhKgjopyk0mSC05CG0X2e557UbkyYlcvPZz5cfyRpCxUkDXXJVuwPQR5sy0wcQJMfv3eR79kzoMLjLN59PZdkybzcOBSx7zZAWilkYWVnsAOHepn8+FLsptr10AXxim/mk7qPW8Jg4y8Ehy3gW2X+FXqRRPzCDD9HLVbpb3LA/DD551DBUtJoynBwa/EHvA8pKyqunVtX2tVmcK2r0L53JpKlCMVMTdcUdP06G9VnoWZhiSZU68uIMKrwuovi+VLWFSx82YnaA8W2DBORXcddNSRt8EHNfvCzwOFPvyiRxBb0nzwuXD2BhO0umbxN0XLHBCd7uct/p+xQ11fuJXjV/oQGr31oPoqi+0HYZf0crADz/Ds8fVuez6jShTDC6iC2JJY6Gi10dSiELVUUZwVl5Pt5Imk61b52ozC+KSyNgNuSQi2z0zRIT2VN01DLFpjizD+Vdee4HfymdByvvEJk7QUwvDtknDpkRQ/YGgGmgydKVCievJRY4SRn0niRvzDN2uEKajqOy6YZwHl5VmNV2SjqqV0KrqI0Bkw2CvuYfYo8t64qcHvp0jASTordKiCno6L5glGpatlGFiK0xszpQ/xeVRW75wccyATDKmKp2kb84TwmFYmshPbRgxQoVewQpjyyt6eNZdlBtVZYsmKE1YK6Gjw89+uHTnKrJA44RQ++K7yYlIH24CIdUAzYpOdDu6zWlbzbjPFo5l5KG1yvNijjfgQ8lE3ZygkFoqoNHeSzsOXv54qrnsTPgBe1bzu9eYMCu80Y65I4HV7OLY+WBjpTfDKpMcYzhDaonALfOQaFN5WJQvb7OLxgeKkXR3u8Pa5TbEZUxa1zUkKrpLHkOqq0MeydRNXZw5xJNTT9nNsV0OMyueiz/OFII9hzRi3X6WrKKxzTmyl9Sygim7nJRb
#|lzWF4oXtneAu7TXGyXNA2L4Q5d0V3hfp5UKNve6X5wsuhevzeAmIi4CmRmGjc9mawZk5nHt4NC/5fJ/uqmrF+oWrQt/sIhaRw+RcYhZSHv6ET4oI0OJVasleIxlxIvALHj2hKw2t5jizJ3/0Q34HhDRPccOfGDbmNDPiitrFkgdkaBw58jNOSuROubS8PldTH7XrCQpw7iWe2LA+9ze2yTuiNnVf13OvFZfz/V5TIqKGZKfLg7c7vD/0Dd5Xx4idS8EujP3UsHED5SofT9d92nU7YBSEL7nkhNNqgqa1f5p2avXkHDRM3UsXL2w2qr2olFVIBSWaCas2+vUDTQmvUq/YkVFbinHPgTHOTzjLWgp+CYOq2ldnRh6LMmcPoHuu3WSdDSZ4u7RjNORtfpLJ4aqOtFLVc3yEYjBE9FzgwSkJbnZ7txs4tsTbVDQn0OLCGm8+/BiljCQAVOzUXooAvflT2lxyL7gQGiPc1MwXKu7owMeuW03oODN6SAvbmVDw0xiuxHAqU9CxdLa0KUwmUMcjQSh3kkz/lnQhKV6QrLvpr+qMhF1mL/fX0SfKMR+DTIlnvCZq1ObgislD6VizdixZU1bMblJed/IRRywuODdMCmo3bC71dFBZItao6ehd2nqviihmWaTGESpzlD3NJlUrpOwOZJaB5ogZdiYMg4QYaop8XF/RUfc+gWTZaUZRCiGIl83apnB1GmoMtWlVSRtwB9Nuu3OZHDWVCfoKbSNgmvvEUnJr6no1mqaKzfg2mWMYboLOepFo3kbtZeCEWIPeMWobAhASzV91SMS3NjyS9JQyCeUVwuXhPhfWjAMi5nwq9bU2YU5Qez7HBuFSiEyeoGO4s8Fqe1NlWHDDHOayqrp3nNwdsavofrYpFc1UmCRWBPKmO4aCqsJixyROfviiTOkqQcYiFO3V7G3zSV4qscKtHJoLmzolglGuz4wlmHMkOdj8esy+xqoWhtxAy6d29K2eB84aMy66s1fhsR8nH0tPlY3ESeS+oEOlaam8
#|noKWNkbpDJUQjhIHe328+rq4eCeWp59U/AQ0/7GKuJw8UTfOPfK4uY/rLF7OEU1WM5IMWYdFB/Q8TVH58FiOHQstjhjj5BVsVAtxdmN1r25goCEelxf02S4Wa/PP07DzCQfHta1bI+7miup1HMYmK1RoekOwT5yY5WDW76UBZRFk7abY5T4qd55vsmqGXe4HH6ahiCsoc+LGS7tPLfk8VsruvfmahcoqYNgxvkLR3w6GKF/POG53ojxKoI2cuuWJXhcZs6BryF6QlvdkE3kOgk7SYzbwFBOrIySb3S7KZ4iUV2/IaJx98bkTTQLi4FTqod2ZrE7tiuXGFiBes3MDVXCW5LZx7NZJYxNPOVBscX1SZzR0/HKQfYHbKptos5MluhdY17TdCoUCvZwv5/aQlkEPsatp0pg2Qu0Vmmx3Jkd3jp7O8BDxl9Qerist8pBgt5RUbgcH7U1qJi3s6PJjon24enkXqpWJx2NRlVXU0V2Rm/YY2jTHuD0fL4h7a44gGGGFTkE7kqQJMS40rOPprZKgRRem4kLDamvPklInk7K1kXkPpqq4+dfl9pCa0XLNNHsKqVQ98NNjW9J1Q7qwYrZbO1SXFBpHpAlC/nwqM48m3ZyLQyYaMygVSO9eOFC2A1aYzjBynTCAxQXcSQNt3fYXPhBGwnJmx6D3VMUqt1NEFVQRyO4up1MtehN3QHoRXHlSyEYlb4ZRQREre/J2Gy/uZdZb3IfJrfRhDtDKA6TIvSJfIDV1aaqGfm9MMnWVEwcCytHM22xfS9nebwyzTMxYS/vdOe4SxsvwYuL2CCXzuJoHO/cuc76pALkfKrdFjmEwGqSAzY+s/DBp4bB3FbNURsZ39xT2yyMIIsJwKnFuGv42iLWGoU/qaKVbbUn+KRAjI4ZTfbdK4vRC8o1PrtTe78vjvl2KnbALe7slr+nkJObzTr/87aax+bjI3B1DxO7gtcIS3BAgGb/5dpHARnxPFQyrLjGou/XpkduW7kOyilF3z+arcLRUXdfKvm5r
#|FcHOTpqgpzgNl4WzVVdTrlFmMkJ1bUX7XHPI2TNP1rAPadD5diu9slTG0XX12VcW4Fgz3RbxlTQNRauQTJuVSBHLQ7bhom/7rRidW0GUt2FX8ucuCaSZvorMovb7prMx2b4ugX9TZ/n2CBIVywNxWAFGP/PI4VJ+szlrn7Kud1w+GBFvwYiii6Or6MG7xnl32tnIeEPEvqgGmBpfLX0mcMeR1XtXEzTvZs8TXvrolbh3Q3QBrZPLV/UUyT1+sQSRe0ZGagZqNcKO6ZUTq0YIT+GNQibYg1jlO+lMZ2m/UE7n66DBaVilSGKpxoOOwe2cbS9P9nZuT61ygRncW6Mzca0h2960qG4k6XIQyeXcEUXDyNLhqqfyQYT5EDqyX2rMA8pXT8knl3cg/1knGIwSInw9VGyAz+ZyRneov8ValJyUR3S0xOLU5rxqOWEvtO95VtrjiHuUNxG9legpJ2D/MPFkDmcpXgRHTpd89MryicTVjvTWZYETCYLDRUPjl6embdmcb97Tws7E8FjQGLrdjRw53RAJlnVNSgglpk4BX+qyr8rlZcXhmCp0zVp3FjufuiBqYoSYnYM36lQntQtgZ+QDlulLfUzKIaHnC1GN7nMkD0OQWJJA9wupbQ/rqo1zKFsbOZ+4O604o9s+GbVWIhWY76EsuauWSyAs9/7oeW7uZDQxLw3gCDRW81QoakSwdHaG9Qr/OrDTgL9GHieqEInh6/3SG1Da1AfolLBJDqIRO4khW/E4YCb17p8epUnhx8WkdRelbu6ipcu9KUzfefTnh17E5pG5q1oC6nopnoR8CrfgtAzogzmTBxrfq3xTqZPKBFjXNaOSMiBFA1JGuOWOrXdAkZorPO0+MW7FaYxuq1GaYTGm4fnJWI4xx0XuFvhdQEn4KSANhp1i1ztvsYBRbTIzlKYb5L7fiQAUTik1pTJI7PNp0hSnGxIYwR4uV4fJA/dGNDI9/4EhQj7yEzHQrhxccSnnCG9cEO/+wIRszwpJd6n6wPTTaWl51FLT
#|pmIWd26JTXCJtQCUtmulqcbSyam7dVbCHqbdMIIRnpjR8VzjRv2c7HSA2LW+hp03PresxJQXf50VaH55INS28MG1WDpU7i2hDFHpB1qIwhKNrfjQxJhA0AvkBkMsUC4e4EzBBl667jjZshnOzC4Oeh+hG1rKrqyjm4pb0Jtcj1mUzeE8DZW6cF3aXF7PlXITxqy7juop5P2Y95f77crC224YmQ/zMFHyt8hoMe904ILfYsfyLE48uRFyc3rOyIIME9gGme7SXOInlt6qjPO2EmSQkw/kU21PjWolFuX4p4r3eKju+/XOtrz1kvlFkr1hceg513QzvpWZaPTXooWMkFrvs3EP6KfEKTeWCQaHKKPXoDWg8eJFjg9ORSFeWU7z/Lsqredigcyx4NwAlMAOQYjHiXrtTq22IyX3lDa2cAvfEGgeMxndRCa8VucZx01ouAx5wDXQg+KuOP8gjhkvZKw5F6nsss66axqBp5VzQVgFDyl898fheHmsSCQJiY4mi7KbxekzOodddyrQ3uvJs99PT2ikx5TeI2e+8w/OH55Ji7OdBep2ucGjehe6SpHmJ70jt1qg5LIu/EnU4TpBVpwakVqOE1p73UJ7DvJtehEPqYb1tEfzWIgF3VRv+ewvcbF0j/XxtC+9idK7zhdnFd+3XHSFYbmRkdgS2Va9HoUXsgrpzttzPOm9eL8TaXOa5esNfs2gUYnGmOn6Rbqc5Lo2CRVLms5kMkT0d0/Mj4e4JpEI0d65Xe6opmoTY1Rl+SgP6pArHyLHa3P0ixNFPNdLrUcxPhp3ImNf7uYxt+L6aoMlQfvlxXQXpBmSVmzvaSKKo8CZO2UppsDZ6TO9TLZiwivntVmWNpK+lmXv357OGTkv5e3pNxumvq7leSO5VqrLwtPYEC8KHWfc5lBm8uv7XUTFniQSYY08xPfuQnq6QFWKJ8humrmiscSmYnEsZ9EvdTJjRrB6TDnkVuBKiKV0gWvxbIWS08uKLE5VHMJZ0N7RI3IPD2t9kQ0u7d35
#|PHYvt6G5EifVuV3v5VyunFuYznPk3JdYXjc7nCQkfYrYmaYOVb+f1Xo67Vmj0zUV7XYV2Jv4Ou0bxnfF5PCLQVwuTlTUMqiDc8/b0HVO06tHnJ92OTg0ZIfoK7FDnM2149XftpMY48l5zg99mXvEHv09yR81kluvC6o/1GY+8pPU7GNUNYO9DJfL+eYK1clzi5OqKgv8bDv4qkHT+TT2MKHcCFHXUqiFNHWcQDm6+oKjwMj64mAPkSEmeokWFZHfv2/pkRmMh/e74b2/Oyp1LHWsX1+MpWAYJ5n1+/d5md++rEt/ffXVIEuSZEnRIBGS5LBWdrzjSdiOacD4MRANkzA2PqyuPVB4cS+M0WVHhrrTVnCnbEulUScveTYHDMubGXO7RgNG3TJEsdhgfpEDQ9fSw2A5BOBeIVvccxqsuvWDBpTYG3zM6RNO0jtZrO50XNBrHBM4qNvqCUVyyWRlX7QIacXuTE5c7TVLUp7BX3mgL+2RNZRdl87pwb04IU3REm/kh1fQyEQ+PaptMXdEbpbfPOFF2a6IGjMD3Y6DaBBjnST1CcBHsKZ1oe/5sHOtdROxNPbbu14yPJxWFgXv7E1pz2UsEufd2C4P5Ck7KY1t8OBG15uhXb09laEXDY9OTg1amC52cl7QF473N5mvprvpBpoaT/HwvOfnBvFCU5z0mq8hZKvVIKido3bE1OBfjAotIHCXZyL3/Zj0iZUj1rhpKPk0yZ6DzxkdnMxp8m+LxXPV7IzzU1xm0kNxiUZfsXLHa0e65jqOCiZ0vCj12h9nTwLqtt5ddaNEFJ5enL0mDkKqKSbynghX5zXwYwyFA9f40SXcYWg4sMfRm4CjiBQ2OdL6QOI86G6ydLPvr1ZOE+tqnI7AHqyELROTf6WcyFf5S5qUtPUS1rrK4qVWbuVFn+YW1jwBejVXFTYZat6mBKrq9IKZ7YJM91rcUMaSwnNlENlFtNCr7vi3q/jMY61zDukGSl2E7Wg+1I/nToYb8VyTuuHg4FE04ouvKy51
#|9sZOrUuKXn31MVAiKWkypkgubK5p6RtPXEcuG8Wj3TM0KLugt2uHXKp5hjFkwgenGrepWF54mSTV3RXOBp9EjsLHdgfn1zg5OctVigMIL7Hz5ShM0AFGMKXA3dYGeiiFOFrD3igFcuptUYWQV7e+nZoZNyIztwV+DZbLrN7RoxeMeK6V/PqU8Hsrg/7jyhDiVGqHMzxjYUt0xfBPi6zRjpQf8BSCvli73xWJv5+duBewqxL0GkFPIA7vY6CO6TXEJi0QymqcBxZfY4ichGRAB1QjVm6vl5bl4dsE+icmSkkoD7V75UAkv5BylmjIiL0qEZNevKBI46uH2vbumVT+TDh8u8ZP00mX5Bo2/PjEmFSJL6emxpwsLHe0j8epVAMTNm4vNvXvz9a0DwK54IeRmUfFaAuH1pbqwn0hENiWUh4+FyzrBaLxumR6hJ7EAFmmC6Hqwq7NUNrF5/nk4vBgehufOYHcdir8/rJ3uqjMREF9bjImuhtx/CSo8LafDR+LZB1pQ8w+Cjtb9yZ/bho26tr9fGAUZ+UXMsZsye0Dos7U/rK35VFBKl36A26prMkujHsmuhZSFAmwJCOfUGcmL5imCsO2ZYOMDVzk8M0KiOrlcNMy0ARvshxLksknmqMbR9SS6EKe//RrbAjSPKQV7J7Zz6edXVbUqbnXPancxR+RM4HBey451vWhlN5z31fJVArelfk910tvXSJ2LG9J9FgbRagXTTUPoRonMamLjdLODw6P8uGsaMxM5t7xir0FwfXHgGurj7ZZjD6EcSlUaMzztro4pI9OiHBF5npmvQS668lrUciU2+0mlUS4h3R0vnnEhdL1ioKV/aYJ1XmzisAYVmm9L2ZwQCxDpUVM3LbselxkWO4XwHhmeDnNPaBgLJu8v+wdhIrrqWqJKkxc3HzpdmdiGzdHFTJ0TBgPuRdK8wzI8yS+Nphh2Vku6bveyfeSpug4r5+puhGrw4iAOFxJHuUls710/hDLIdQX+/mFVXhhCqdkdGU9baNAuUgQ
#|giuEMRw8PLUDBh/1a2OeSnLNE9PPLykWJgz6rHWosw0lNJwR9GFEc8WnpPYvqlxLWrejRPKMl/OIj0GcsNo2Fo5ky2FSiDLRDRB8OEG8URkDWpn1BVGXRWYN0NXhfNgdfILQCrwes8KdHCTF4ZMRXGF+xe/ytnkQVOYRgzaztYUZEqtqcqAoQmTJShxXLQoShoIjCtql3d/goCYolr/AcTbVSxRfJaEW3n8rD6uUKEC3c9z2cnOolIpOLCSnSlhjGzvhbKQ9T/SiNnzlnv0brriQtuzkcJNKPJdh0oOFOywnsBAEnNw1GH+9d2vg+/OYx4Y6MxVRuHnVbY/ZKupq3bZZe3GjqZ6p5Jzd4DX2SqxMqDvgl01rM+3GTzzZrmpMkKHfxTjgk/UVORcw0ED3c/XFzVlrYo8aO9eqd961m6L0ZWgs237Tl007rcpRBpINPeaLiVPyRXVWbshARhhPOVn1ief7fTI1hJSvC/ZAEil+uPDZzpm+fNRKYkY7cqf9hXZJI/BzWFx6A3XGe8WENUr2mzqccWahJ+PcyZUGP4ZzgPHIvaWRu58BDL8FBAl1KjTdfj2PolEFcucN70ydo1QRAeiJQ3FIns/IlnWI3oUqPZKXlOWAAXfiSeniUwhG/jLf197nWMTMo0iq2jvlobn93Xoqxt1vrKegCUiRUFbJMxRYqzHzlqQrImP8g6U2sfI5Kge8LPMADSY5a/373//y45j+v/239+mr//aX//u/cK7r9r98rivpfj3XdTf+0+e6jn99rut9pOv+yACb9F8v5Eq2v57rOrL/1LkuT3MJMOfHua74LY/U3+eXWMChx/X47VwX+S/PdW3/+lzX+yV4T5VWv9UkIv8X57qevXz5F+e6DMb807kuZf0615WolJD/dq6L/N25rj0xHv1/5lzX+xH1pXpsDIy9oL+e65LJf32uy4XXivF/nOtS/uW5Ln/BTxSTMfqXev+zc12qfNEhBEYIT6aKX8911WuY/1fOddGNHqz4f+1cF/efPddF
#|GjKNsV/nusryJK8n0s4n4ginXTIdzkCC95+RDbl+CjQXEjS3nSWBMl5XSqTzs9iy5vl6Tcg04lWEbZ01zlk73lhQZ4asp5qXoMYHsq4ag8N1qh6H3a17fPBafS03zQVFMk64cSEldz1nZq7SLwa+TBzhso8QM461wvekl68Wmm8SSlgQ7HlIWsn3s6crPj0dtKJBQhhtO7myxLqxt1ZQmfnMJKAaXMkmx3rdIEq8VehMdszJtZPH02fwVePteZGgWxdeL0UTKp7jOkpUX2bmLLHuzEitXD3o8GKwutzDw2ZYDYZiqpBHWe2TzNmGcX1JY6XUdDbuxy11VG5bS/spxR5R9PdcLKTcYpOV8iZ6Io3hHM5cvhPYtQp2XeJo6lLkwXNv7kloga3MzQjhNWZwsWcXnTgj7+9tABc5uEFhLXfWNKyjPZNm9ROqMnfjxBobpJaME1FP827inZ75J8fd4ThlJTq/0RVWiN790Ul+cNmdfBQZ33ZOahwzbkYdV/YlD0u7KvjG87RdCRWA3s1Xrglg0LPYiIW48CfAwfe7I1Yj1WyYwlxCc2Rv+y1SNS1GpT2M8HPaXXYsv4OieTJ7vO7OfjrYjS4N86oGk/b07Yg2F+RqssVSy0HbDTumJs128vBIZ49+vMv6PcnkBS+s/ReE1FbqRMoKiZKsTD4UKlnvPRkJ1BVkEFmRdJpJKzmzDL2qFglw5JIZEshH1jesjtIq7k46AuUDckF6FlUr92oNNWpneXuNcepG8hcyU2kuA+lY3Gh9FXWjftGhLeJrV9M1K9Xr4NCrLSvZFNJYJ+/GmjNcpHTrsTOAmoUGqJapp8IrCjO5rWnGJWV6RevWm8ZsI+hAIJ6BV+NOgfLEroZPUTgreQZCsT77ZM3cvPdshAH441G2NazbpoTsITxaShdYiLTpzdg5rrMb6qFzOgjNzblynvKFL6XbiQ21uekzIa59Bb1e0Gt49a7rxo4Degf9gRBpdPMRVO1VuSOEKxcKeHOtZE7bsUS52Ood8khM
#|nY2SyR7rw8grJti50Y0nGnRd7HkrxiZ0mYngz0zBigo2nwXMDBBYX+rUQV3VE/taf7V1DJSASwKGF4sTjHrHjeXqpeLVoAVguTGxduvVOULHSSTTxfW8+XQHes6nfl5PkRTr5TnvHdR8rFSumoLJsvpAhKxpEArn9zdpAB3J0ME8IoYUiI9IYg3l2nWvbE5ZVcAHcV/ObjwgfTWkAC09Ws2FBTicqXK8XtgLYxQPk2oFpN6RvbcrExci6KI/3Vt9sV9cMdT2JO37C+VE5JCVFjrd6vzkumh8087tgqqXsb6mi34IINE8iNaelnH1nNYHHAkreT1cnsOyXAVunx3haoOAKTKDKpShOEMmh7/wbdmbyr/VtnC7J6wQCoCk91u8zW2nGFHQP1VVUp30ZhcRMR0JdNW4kWhnn3FLliLCp3j1tP+PtTdLchxp0gTf8xScCOmRjIJ7YN8i6k9p7iAJ7jtL/gfsALGvJOjyv/fznKTO0EeZk4xhIQmQ9Mio6kmRDCcAg5mameqni6kZeqeQ88iOu9pavWQwHEBLBWXI6UpaQAJv6IvxttfbGYNw7ERGCslzLT1tZIRftn2TmkcBrS7UYKnz5/aWJHhzc5z0A9vEnYkK4aIKd2V8F3hz7IIZzooFZisXpEs2imkjYGkNCgMVI9TJoI+k5zbaRazYOLTkyB8GLLUH8qUjm0NPD+GW1R3CqwXU3vFEiEwkA0i5RA7cpQFrbUqYusao73cjbMWfZrJCKpw8kwV2Rvfnxz07gdOBNzx2QichmFA0EUDYOTgkSZsWB+yETu2j3Q7x437SaYqOftqNZ6KCiwpmiTBktglYbptIFKc+Q6+Dy1lPFuHymLbiFWGnWirO1rNImR1N1EwuC9k59TFxTe9VCRlZgRhgnY6GMXy3q4/cKJmHaIdBcNYxh4sghT0dtg+HLfAdOkckxbamC4cKvlqg+Hy1I5YJhMPGmhA3iOSPF8bZThKCStoIo80hHTAGKurdqag0uUXHp7SLOPd4EZvgyCTh
#|eeqsNDdNtnnoirRxZqON74l8uBAlxztrbZQfsNAMUzjgk+0HRtg29d3uRDAHoKqQBfBVZW6HKIsp7i7c7TJERxfvQKtCc+R25iv7rPGS1W16CDbt7cJDy4VbQns2RNeWHwB+Q3QR62L783JwEnoePyYwtbMSISOMfa4ZLY+iMm+aROiFx6Q77Fvb8bI9Oc2sDrzci1J7H4zc1D0KfX+JM0Y6HI4cD2egwabH7tlkc1Y0cbdPneFs3N3u1gQqLXYrxyU8ezQaCNAAP9tE0xh5vj/SA2Y83xwmcUBzKLcR0qO5sjaOvt5vZm3oFAfBySM8fTRtccdVeLB9rsXtMWYfLEJW6vijVnu+Oxy4+TzY872N3DttWy3g9Ma+5y8tIKnSQXbjPTrhhtPJ2Y67cyHxB4LOO+fFeAmQgFsfPaCgvRZOzpDt4oI14xTj1VWCrt0tv5ssVei0VmYq5wVqLEd9AoZCFQ1ETlXluRoosAstpihFNufxeBWqs2MPF3bw+TxrHy4rVZ3tFlSKYLtxUwnPW3vtn3vSlt4nQYrGKTLYRdaaMQX2CPlsEnMdXU9Yvz+E1B0/sZlkto+xcMwQh+OZoVi/l2j4+DhHOu0W5UyscHvmuTWPDvequXDs0VTjRmjbTddTDxdMTuHwIZ9uF6dRNBdjWsB3sM+xKOdPBinvHFvwWm8tD6FIdS5bprM190Pc2wqQgfmR7sz96DBY9BM/mTX1i0hdxukg7JDNUTCQ2mdqyrZ3TkeZXtbsbLUm2Wgbc6Yr9lh916YgaMJsdSD1KWLDHSRND0inCSOdUe9AAfgFYHBeymI66E82g9OW2BlN2FbgraAbSyAeKx9bYCLbNVzzou7pMTcig10Pcx0yUezDKZ11OMi34S3pMq45weSUsBYQA0duxz+Yx02vYzePvZXcVEyBd/ilJvVEh1zhwO3cbWasrhF00zl3qePOwIFmxuk1lFCWCtxg012YQ2QonC+dBS+sxjNJ9Du+TUOesDR28aWP0hCCoNFisba3Q3kZ
#|7fCxj/UAwmLyfGcb+5VLSr65xOIw8btH7SLhw07XVnE2sMkOaVAHk5ZWy93OQV3u6Pn9/WoPjQkWOrV6NKzYHSvdz+l5e8lsrO4UC3i7yQ9T1+/qZ6qZtijAjfCRW7HWvLe1YB+nZZGx5+yWF0lLWS9XO2NtuoYWwYtUOA7MdNRGoNHAH4b8hvYoTvLbghgufULDeySBeesuL7XXYm+QQOq2G8zM2CMhPerra/dAIYAZV8Pu7AKnqJXyw9ZsSTKWPGJNcxhPgpEB2CIZtlneDPjTVDOt0TYM1dYGbgasr/d30nQzGSRoPO+NTNu2hySwOXsnwcU2u+VmK+pjYzw1kLUDE1SUpalY8sxLSc0SSGR71HAHnewW/N7Z2TZrOYI0Dg74cb45bc72sHdQpuvRYbQdIzPdi9TucWZMj0TELZSWnGJcuBiOe9PhgJOOTV4facN1f06t5c0MkuW2lR5OB9Uckat+NF+bHAEjnpKeOuRx24xNq0smUb8JTIr+UZLwSULaTWvCKV5PXA9ST/bR2cb3mxM2AnIa8fECGDPITqYxtalL+07bD2bEbIadmYNMtFZQ2nPkZuxM3RahSXQ/DGetaV8PFwjEKmorYQa4sfI7R2xOLBZ+MuHbo95SNv3JmUTHril6o8FyoUXYyUi5VCVVR0nChGvDCCqLXrw/H4B+sOQl3/KPqwkZHA4CrNqT7m6RHMjxUfLDdHPoW+K6tVmNaHbgoZHXnIxXVOKPTMUK6Xg3Gwd4K7hsrF6rt9XGh/WqdXGNsIvim2Eob8eWPplvWsugHfgxFtEnnOyg83MHYU7NZCubIgdZUtwRFjwDYXsm2YwQ82K3tuToHPe54IiLtI7FDgAyekvGsxW5xMRAcVLSjgFm8wPeYLSYPqmKhi1W89Wm6cPb83GMCvhFdXnzvLAm8cbuaR2zi48uA/acSINj6+IxAxU4MCu3c4j7rEseugdyueHpVQ/Y5b7EmbGNtdwxPPEJf2ZAHcoA4zw3EzqypDlLbuXQOm03dgyv
#|O1DTGmEzeiSyWw5HcLjNscyRtzoQLagzD3OaKjXujPhLOgXe/3BEofPEd1jgldG0J2I2z/axo4GInDe67Hw61Za9+JBwC5OdWpDQX0/ZWG3Gg6h3Hssa7vVZmd8DgT63cN3gt6Lv4Ydoyo23oxRS0k47AIwv2Ac/DpmLgmDzTqARG3XSObbkoQ7c2UEA7xaGGZlT73xquSOVVznttBn05KTHGtzk0u6H3AGbcJdwT1BDZXIOp53Dyj3BR2XiQ552MRfaZnCRk6V7QdZpGA46SK8L3EzDbY53fZVyRFlnnMMmCZpL1beOW1mK+vFgijaZ9rm1YdVRs3ted2wVmNlKoPNT0dqbwx2uQ8rsrC0WEOH5EDZBlodRZ5DgQ6+d6MeuhbHptDXS0FPc2cMb+XzoL7qX2cbZbQKv3ZpibI8EyIpryJkZHBV0uqIUm/Xb6mrap1wcnu2Ni7PoRyg/7809NpYvA701k6adLTog7A2+wndjjKBhfTdAY3wGfLPTIDhBa08ToQ4wVpOZLhKOkw73S2B3b10s3hKn44E2aUHfUva6t2bs2a7bccarzgoarxbeRRJicy8rY2WR0tCe645ddblrA79YQbtnf7PYalsS6yu9qT/T6C3vOntqMLiE6WQyNeHlZbBkrIiTz3tGnIdAVcGR5KxjRuxHTZzqBK2JONqpC3+TSmd0AkRZCcTFJR2vyY634lKIlwzeROerKXmWQqvJXujpfAWMKWtDmWts2O3QpDTBdeYiuIMVFdDK2Gxxi76/gaeitDPXeC9JW1NjOui30dlJYQbeJDKUXWvfMjeb3rm5GK6cLpigptzbwfBoueQ3qxmOSwo8WuGSoW5WG4abiC1CwvTuTHJiDrJXBrZf8iJKsL3lboWzykSaDlgLAM5Ig7EOeehvYRiKksscZY7QbpNstlG77wWjaCirG/d0GjFD1pWO3sxAhcEEvYRDRj3O9tzheEqt9SGRxhMOivz+uaOkUrjpYX3WRPcjyD3QhrI6NLN95rs1Cx1b01Vv
#|ce7pWGs9Ac7Uuceyh5MoIzDQS1wHWOtILNLHUX+VbAx0tfHP5HG5NEVKpU4HbWP680VrMODntk1P6MPIMKYaC8Hu7JSch7QyU0ZrNvKVcZuO9MQGmMUzSR/u+kqKuoE4DOJTEiz4Vrq/qE2YnY7aYQTcs+5igEXbTZNkSdQ9dPex1x1dTPo8MIPBeIF5/Wxr8umyxkdr36ANXnZPYxgJUTuCtRjxUW1NE8KGk9e7Ae+LwipW/YhWycE01o3DyoeG5C5C4U0rCvhzMuTDM5cI9OAyOnYQnU32HiX0L0antW1Z7fNFNBhxYm9aMj9tGbshtDrwFnhpLOMB0PoX3VoT2HoEjy/tHgJboYkud+k+minptB0NrWF8UY6RvUV7iDa8iFy0a++USTekJALX0WQU70xBa3LbZXu3WWAYdOTj4S48J+L+KCecAdtM/9TqE84C10+qI2lob9K0IFw6CU6LmS5P6iK64LIQD5Nj/zwkNhcv1Xc+NFMGgrsCbtRqFrgm3ukhOG64G087QIalTJb4ZoVTrU0LMCSXWJem2h9ECYeP7OWMEQ/cqjlXGG7nh36HUBGYjnvMxlWWNpfsHXOMN4WDtlb43bm3agdMd9CeJHRzEc1HvjnuGH1qRzA4cB6kVBjMfF0/4irDO8h66a55aRDhltVu7WaBeiaXtnJcu2oyM1zd0ByfCJvyZnIK0rg1njS7wNhXm5PweFanM34/SMYLsTtQuDFP90mmubeMFcElGq8s+DaK7KDNij5xuzT1qK7oJFtfa5NxFz56Tb83W2kX2RLnurvutdokjPWQJdESqBEVT4mJ4JFGf3Y+UvSlGSHh2ZmFs/ladyFAODsz8MVlNJ0h2sW+LNEplggbjE4TMOaOK/OejV+W2YEnUH8CXUTxbCNc1F9yQxxl2kcKQRiG540jgh8mHasFtVVpRWEmj6HdyNy1LxpEos6COoUtFIrbo6ardRZbdcIuCSaBUzds+T0NsyetlA9ae35CEohC9QeChrfZ/nxme3hEH5GN
#|AG3UbnrChcva5ycOsBQIaoqrOhG1D8FhctyT4xUBzdYhCpGMwB08mqRorxdx9PlEyYMoQlNKbnK8ohmbcJACW3uK2ev1eOwI04hXp06TBtVMHOZwpv1E4IK2RWjQhYs7q84IUU+z1QpZxi1Vhl26Jc2Qy2m9n28CItwvue6g5XQuI56cov5aVHGC9I4tSDhvRstFRCaXiwmwShowDhLPOqFkB3stVmbYgo5Dv0+QG7IfYP1DG+iVzbYnCQO4vYSnG8QN1yOtefbs+WSTThGBjsKLnejTlQ3MrLZl8Qv5zG3sMXRAgAACbk/0AWlDcuz2NjE1PbS5kDPG52SJbXusa9Gci0reVu71W/rk6O+1YTLvYxCqo6R13PTHaYhvBvQ8tUbjkdjpHFnTha29u2aA/7Ib26LJDGCNdvtEv8dvHNHXg5HJ9JrJbBWtUDYezrrrrqwICMNtgulq2hlgnTMvOGGHHhu2TbX9zgWzzzikDVvucDBqCtZ2CI3UxDMgdrVbb3bqsG0ha03FmYEuE6khtOPNJHbMHttRoC43mXe8oJOY2DqwXVEcXLDNRFQ8i8Bst9eG1stpZ+d2TSQKqSkhTAyBO/a5jce2DW/saS2bnU8iAvXmzHpIUREaEsagdTqtBK5zQaZRN4ZUwtgk2xbfjEaXkekfmeSwBkbD6cxKXV0cjJemH+6gJTALIJWVA530ibUBOHcJsVormAAL7oJdKHWByI4ieMezOx2YE4GYiGOtl2Q72lKeHiFNCT+PYmHj4tyI9hRX2UMKDoAGlnaHoZnKI251YfubDopdkqOx6gNtN3McOW31jqOhKUzGeGvD8YNwlGx7q1EvaAvIyjG2RyUlzqc2DjFM77JAmrG0v2BNUXP1E78eAFd+eGDNaKpu1ovherlwQy2Ez3g45vVQ7x3a0NTzJpAn26ERqKJPBHunR1oG3AJa0Tow0OQQiTalAyePOosqxu/7MSqEOJ5to0SwYLcSsION+is62tv6YDPnFEeZ9I6ije/OruqciS0C
#|z6KYC+Mg3bknKuyz+EY56b0ZTHma3j2L0DJAd2d1Bg+HrdDci7BlQpTnnlZhL2Xb06Nylnz8ktIsSgNzs71mg+Xkclb7KxeKlTEjW4cwXsdbSOEpXgl5Ch11FoxiH114rIY01uNBDR3i3JmeVsdeF7GmAX06yOchbiVHidtEGNrb9EfSKYg5E5m2Tuko8c1UOvqaLiJLYcJP0CUBJzA2x8nudnrUhOkSxZjRLGJ77fXRHB9ca784LNFLQEG8RhgjvTl3wiENB6zePhqdJA72u55MHJMuLC1VTelEkiBj2Oiwal4m0yEqex437Pf3u/2KpYFVEh4hyRq2R9sNesTMJFZc4Gl2W0DT88FqvEyiLgUdAYptuvNI4lvjC/DODgLfH8F9/tKaMRyQ3K3kbOTFfBhEwDVMwvA0Pjsrqj0Mt466j7hjW+1AnmVN2COx8oaJHSybwCDvj7r8QDaHHmPQMTroKrOueDLbyhaR5O2oLY1ms0U3dCDmxMmiIWJBPItbLG3ZSY/xV/bSEI32QepDXWMFbVhuIBpzamoNJ1OqjYisZ5Pn7hpyaaLl0Gd+aK7pzerSMf2kG8gdsq9Y8hkCVove6vZ66oUSueNUb8kI4lwcZXrx1KM/jzYcK2tTRRgk5zkJvOzkTE7O7aFt2kqHt4/decALkUBpGyrum3E80o1BEi03nXDdZHQohTqSOllt1DPmjA8k2h2P5tqGbvbUIc9yVtMyOuF4e9pOVWlut4fkFnFFYuLMl2OnN5hSXczy9SMck+GAMvkuJ5y5i2aPBh5QsGYP1wfWIt61p4a5NhypSyEwZYyZkUANIiXVFhzc4TB3Ou/3p0CLxpbAmyIp7GhY9WgMwmYSMLM7e0/j8MmwhSZA5cNpq4mf9hCw4vBkr88wwibjy34xGWA+sjxTPfssJ8JyJu22g2iHaNhms6EukW4to619bPV8AGt7zjP5YKs7NtzmVZydahw92XrxZOBJx4vYFxFtOo+GfYRTF4PtxEom401H2wB2Pm3O+LIl
#|Wh2HJyKJjHbdFe2z622bm8r0UeDnIiviknQcIpskPkUKrXYIO+3y/mTBUvp0yzrMHKfh057sdrglpgnKNjlvsfZIHY8hb7ek6QPuL831cbZKJNOgSVyFTeu4Q5bY+rCNd4Meqw3cPraOgQPRS323zaFteEbPYMaUux3gCig61+qt0sWa0uf7BYDQga/5ULPfPiitldLuO3Ti+evVzl4eTbS1IaTY9Wf9xD+e173mqjM+MMG5DTdjqpVg6myi28RJC9vN4DKejwOoCTD3MmnikURsEw2FjF0zxQQkuEAHnoU7OAGpO2KrnqYLr80TWHsOt/vKJtjjNqpYms3PcVPtEZREQ2s/6huoBTftlecPKbuz1xaHeLg4UZDk8PIQYg4GrLfbwgaiYPscqjPnTC666UB2D3pvEprOKjA3WGCIZ6PZlil5yB4vzKKNTo2ef0A1YXiUVHaQoDoznA7483kz9rvrUIpbm8t4DaGy1uR9XtltyclR2JpjprcdMbSGApf8ElM8lro0lrZP7Hx3GvrxyLbn+mE486lpG3G7e9KApqZoObF1NJDjKGgfhK2gtqlVs9vRpy17bqiLi0aN063JEz08GFKTFg9ZbNPow5o6JZtdHU2Hk0Bp+RMrJrl0Nbd365F7NKgJI5EUDvmcbQzbG6TDiq0mOvVSf2SZrWG63CKIxPEbaBtvevzMW4xN0xtuQIWmOVwMHMDEjoNGMj8zWH7cmy2gZqzRCdAmI7azhHaRoI1Sw7WnYpvtjFijHfHyND3sI1MdQE0AtqP1sKOxRwHG255rA/xbrqBpMAou9DBahTPNVuYBrim0PrskuAMBq3wgI4tzjHETeXwOgam0liVPg5PWmTk6U5LvrvTVgXMWrCY1JYRD2g7V73WbKo3wY1LhA5lMx2kq+supr66G3XhEcAQYaRQPlyI8GS4lBDrKwTGaL1B7NpI9R6HW1mrgcajvdtxeQkPo1onbiJx4iy0srMccsP79izJQAw7WxCkKhdiME4OzcFLpSIOmq2Gb
#|ikdKelir6HyEMP1ti3F0skUNUnI3HJqsYYr0xSJgaUpHCT5sMUpCEbQr9yVThruSZuoypixO/EzdpxOT6+gkxI5FCj8ybKLimL+3dMHhfWQmHMbQzNr7G7EbsJMUJ+URg+/YiADlQt5DGCju4jtNp4ftoechk5DeMA5+WEnbFEb24ZzQJrOjwyZO1ON7aFuY7HwSSBW/pEftIKVG5Art9TjAO3OBodOJe+6dN+hJ0BZBE9Vcb3oyWxc8WJ3Ss7EbhL3Qtplj3D8kckCggK9XzkBfhZQ30sx45ff6TdjebrbdtjVZhRdpQspqEOgyL/gpz4mM7Wioa0b8psVO1moUNcXRca8hAz+m7SAE5pd4dMmtPEUCZpYabXvkRyktrsUdS0+G5pbrK0ayG+p8PyWRsQV5C8WITZvv7cfUdo5sF0tjvF0kCH5aYM0dcvTH8gm390aygHbDNRxiYNrPduzLzmopXLxQHR0MLPBOKrPeAm/lGG+WwiyQOZfiaDVVlrFyPneJ+KK34Kbe2/c7GzGZsJeEBuauGDMxz7o7JTlOAlpaMLpPkfre35PcKRiiAjCm0TjGIg8je7MTpUdI2t25wHqedwUhXiKLNideWiM6CfRDMCI3PCdDjDDjhf4Jwbr0hRLavYkCbviYOWSHFjCoEyg+SeNVwI2Avwt1vTFHXw5Hty23fGBw971Y28QcIuqJiMmEgBMWhVhzod+PAF7pGw0a9IBdMx0wQbLrKESowLo8m1G0tcoSmMwUKFetE8oQiQlKH1vobLsL9eO1amjeXGlqAeO1NGPWWmiK0mthTaStw00fkfRZuIuHMmGOsQ6rwInCmafWbHBUVX0MHxPm2IEUAMUaAjU9Ck+4U3iUqA1+EQQahhX1DBFQZ9m3z0lXDaHYaPJz7Ji0lN2gNXa0viOsjqvxSh3z2HYky+mASccmlp3ZQ4b7LgDQ1VibRalmdTBl1A2VgFxAxIHbjDo7Jt1ii0vTW4ywrj9dy4IrreSYBVcy4iibKd3nTot4vFZ0
#|XNIps29L+740NIcDP7Bm2IRuHXCqa2RHXzgjpJ8Eq3ZHTJkjNlOhM7tCgmDQYpllE4P2M16d9fnhbiL1pj0P+FKr+XHuT9uhu7OBLXBuHs/d2GybNBi66Wm2GVPxicTsndRXgzDeG0dddiczg9yYrpGM+/0+3Es2y7AlzFhDHXOee0bm+IIilCOPrAleP837Pbl7gAZD3Z7tB/0zNJ+c+oYYDR01PdF7Zd+R+6PWPCWwKJZQzAzZ7VZtBeFxBwuXqYayuzNO2i4ET1OqvUIGGHLR9LNtDjgbD7XVamGonWFCu7G5gs77dHPcILwRtmKyB8HrAbB1NjE85gXYAyxJ99feJp4TI2d0WOtKbPaTfgTRPsZO4p3QTpfHeMyPNrjlHVWDhVuUzp+O3aTVdLYOQ8wxbpgIu4tOCdNeR/A1GltNlpvTgR4q8WwZRsloPQ2xhWtxywE633VISU8Py4nuoyawjzQezAS3UxWDsUbbFcSezYmS4KGHaR464GhgPy6baH8XMJMO154pw/0R7lCYQ80twulj82RNtOeLZS8hu7BKaeFodNl29MliAYbvuB6E4mS+H1y2A74bnc60HhDLhOh3qKY3h7trtEXZLaTbPU5JbAtPnY6DX7QBDYzeDskrTR7d9fVgiPW30CkVVYcbqIwyJld7xSdPLeJyQdb+4Sgfm9hmxQrnMQIvpK0tCKooTloLJAzwy2lhrgbGcNlsOZupMHAVr3MJFGZMh4vUw5s9XLKS/tSxUtiMgVYbCtTewTYHZTU6KvpZ7G2pKTUlp9HF68XbHiULwaE9NF3B2A7JrhJclvS2HcloiO6ltrcOCeSwn1wcGfID/RQ54hoG7lbYhjeLmaKuFj6ZhEOeUBFvB4drNbZE1OseqFREaeDLET1yQ8wv5jX/0m4OZnA/g5Ys17Ptt5pSlhPbbTZVGM7zdPN8z9M9JVfLslK7zUG2r6u9bk6azZYyTNHtGA12vfV6dpmu0Ms84QRFXh3Zvg3Pj8As3B7PbtBbyMtos5zz
#|hgcFm3RgNCO+R63FCURLMTc/wtokNqxm21sA/7w70lpdX2939vOmOdHazdNxjrUlgCtJAk9pkkVJkaXMue/gTHyAEieZQQf0oiYKZO5Hg/NslCZtzGLOUqwaPhrQEKxYlm/RECWbG3/sHhbSmkQ2cZ8WKVIxD6hAXMb2QlyOlFl0iQbkifaXkokr+wtqQ6fepZm2CJLfwgMbHkHqoK0s4dFZBSb9XpmjvtLBp5y4wpFoGfQua/DvTvagxXRlepfUIGmrTZtUAE+XwKagEHNP0YliUxN04QkUMQX2H4TgUTPuyepuK/rK7uTMBJPqd1bnYGMTULKlZ4MxbipxcPCi2Bie5mRv3sdb+7lCQNZl1j4Y6pzkQu6YHiLGp47AxXdWa9Z112vWZBdxpFMTdatoFB4FwE81JHdzYaMVY5w6sbllssgag3ZO5tZDtgHFN+1I2M3OVhD3yIsPfNBRZIXHIRrCuLdcH6jY3oszKJiJyi4V12mwFVx2xbO41EtGIU7tbH0zVoCoo5Yf73TXScnFsWWeL+piZGwvCoRxrXZL9E5NX9zyloPavjUUhjKc7KGhsRtvqATmj9Px+bTZM6OD0BaFId7EcLoHRsWmNFiTKfJsq2NFVBZQ2NrgY3t73jKylqb4wmitvfYOSVYr4JSfnWjtQgN46qM6wFJLBiU6JL2BOmigbLZWSPM0qUFKy7N9M3EPhxG7V9iYUoDDuB8SY1+lpgvmuFnFfrrn8P2irSoteA0N0N5uJ3UgjUYljyGxqQWAkqf7DilMO8IY5kfiHheltUnpzJGFNN2eMoobQGan1eq2xQEwpC4q1zS2K9jWd+iaHCALnp5APZRTrURpOyPX8pFRj4s6KXfoIIIge1uBMQE0W2QkwVsgOYd9YE+T9nGkeNNwwXAQKXaEi7YQIXOyQIdwd3zml0OV2J6gUwd1ydPBtsbBJIg5aXpqyyYNdOZEXOrUqc3Ys7OjIrPJJNTnHKp0vAEDHZoye2Z3K0Sey4G35c/deZSQuLMwISLc
#|hzKHmni47Yos5y+AbpsEze2RTtsBz3OYsVdCxNg2e0okaqQ6Pk7bq1awSOaGYKuRwV90/8StU/+w7F8u5HAORYR64I8qPokn8cXAqKGqraJmSzDFcJKukjmjEeTu0hE8b7VCudWGJgap5+/Ph2BPIKZtpB7RV0WfR1Z7ooULlmchRtM59b3TeUcPs8xD62KJwmzNEiHBTzRMN8Ybl3cml3PH76anOZP42nlMTQILRQ20u9yuuzoOCFly0BTa90ilOZmqxKlN6Vi0lI7QcTkMxWZPt4gRE45n1hBYcsEFGPDQYkQdFEieXgiHPDrcgVtwVPu4Gx1Cs91Wp+fZZBpNVkFzoKz8sdKyVmTq4LxxwFYeutySwO0xu0waEMPI1+mNKcendoj1Z5sotCQ+MtzeRsfx43AbHnx56AjqYWmS8AyCWsqaPHaHk+5hNXF3UjLS4UGYXg7OReVNbLVUNh12B+/E9iKeziM72W5IVr3Ebd1fp/Rkhan2WlXH7twYJ/N+NIJdYX/cjp2LMD478S5YejOmKzg23ErO08F5uaMOBARcjHOIYAkqRk5nF/p6PN4d4kNrYBFIyKPQxpmsxtCJxAVOxwj16JsTpL/R9fPhMpYpx+M7s+NWmxBtYIAEZ7u5QqVLnAIwFp09epiLuAR5obIG8g8QeSor0YA44Js9R3PKuecYwoo9z7bkzlZX+A4ncBFPpRaKLy7cojmTTM8MRVGRequTDZlbVIyThU4cE4c/WwLsk7MDfZKA4U3CFE+Q0F6PoRAoZEdXe/A8RilqcNE81jbXhk8d5IlnylyszUKDOvu7MaUle+60nYmzuIfqhqnAvqJ6u9SbsOuEkgkSdRQ2FZJkQdvpgRwelW2ET6lRJzltdkh/oiLbGTFJaAI45N0No9Awn20HY9wNM1qwxkrjrLiVrmBB70kaP7DIttqiZ/FewJpKG9HOjjicr49sMxkOaW47gE+dNSNi0BwlNjM14cyRbPGYS63D1U5dY4qJYwZ8QsdEEsFr55A0acqY
#|DTYMx1mjncftXKnHU514ssVPPWXvQq4qEfweHgD91t7OTmtvmQwisk0bQNixg4wKsIUZKrvdtDsHLl54KT/awXh3bc/U84xAzlRn0VcXcxKG0nYL8JtIjKTogDO2HwwME6jeFsLNTHUun/jU8vrBfDbWUnccdk4dDz503HGnmRwt3aMsiHZnGyT/Tkd/oh36LY3o8/O93DruucOZOVl6t2vH/NjTzXE05MfW0QTlmpKbwjN4lm0ZCiyTW2m3900C1LG3W1q32V+NgNBnFsBwf24ebPBHI4BkU735vtkaAiLSMYW0wHA3cWt8HLjjfbsL3m5f1qdlviPoeT/VH//2Ibrn99C4GI72Q3QDWQnewZ1//fEjcN3o44/G+7vhmD++oixOkdjP93c7+1bdj68kTikMCa4jRbB+fEUQWmYIcCn4sZBdCrKIgsvsq34/vsqSQisiuAyyV2UEZ0nkZ1G1F0c/vmIkzUoseC4qupAYbvDjK02TiESBW24c5WVEhhRRFdwIdUFWfiAN3Ds3KPD/VxTFSZJAxDekgYJrrHJP/uNff4iunH7YQqAZzg/kpyhIpha4sQMIUXGVUYWf+SfcfyRC8Gfe12/5trEfKOmdYfQ7TpZfV38L0zBS7PfYeAsFJ3wHzqGhgtrjKHKdt7wjb6GSfVT3o6jQcHRQJCpqKy9eln8TPt5Pimga0XskeO+6oelWtoWt+Lb8jygAzXlCoDjRz8iNJf1dyL8O+cMWHMPLPhEOLm4VC9+Lpx/XbW+GY2Wf21Qt5fwz+weMX5DNKPJTAK047wboVPhDyr4eGfw8xmFkqOl7+Tn7621N8H4w3vlpf90fjYJjQGVSHISAWM818jdKTgoE2YjDHyiYk59e8bFfMHPZ0FYnotpD23De9fLLbGA2f+bP8i8I/ri/0fiOYuFbzriAGdxTcZ0XzRg8v7yOyA/dTQCFipN9bFT+qM6/Iqu0ytwKZgOXKLeSt+oK+rJPse//BCR9u70AhrgoWnZeVlQhtqKfridIRpT+
#|+E5g//pD+KjyVyYtoAIdfdOxNx1/895UQ4sD5a34kKkSvcnWmyzf+LVSVHwLo8B1tLdypsPYzj4E+vY9+94qGNiPx9mxlAhMxXuYUQPG/f07gpGKndVYFAVCr/zACO/8Lx2r3kGzO3jlDkqDO3+ECWiixkBXFhMtVzL/9cd3YKk7H+XkZbX8PBlypBc/S8Z4V5LsM7s/HNdRyjeAMv648Ub5CoGAV6qsgGQU/IduyLLi/PPG21kt/5dhZ19vFpybcP1QXSkO3xMjNMDsFKL2cK8QvIebwmOhYoAf7v5HJIiGIyvnf9YffACgyiTtR4ZLoWsZcuOrqooIpv4sn7wDzAUznBW4kvo9L3gX2ip3Iigjs2iJTicdyOnPO8cDsc4+cY403rPmkAZAXJwgSAz/mX03911WJDfIgaEc6WpzdYm4NV7crpOA0CQt3N7OUala4EpVjgHovd+SLKsKeXvPE8DwFP0AVVIiXYdhBQMwTNVK/0JoJUlFFPlWWhYcDVBd1i4SmEwQdZBXgZgjD+V/UT8ojyiAmq/Aer8x2h09ZSMovpv+AzQZ287PkkNRBEn0yoUMrioMjOMZR2eNqhaYvYKRgSjmn0q+NaMFhvwz+wfghO1liPNetAIgVA0aQhy5DfDjFXLXp00gBaHGOX80KsTQRA2OMaBFf17ec6b+QVWZDMmVKZMpVAQhRYpCATN8D9zTmyMkb99FgIvy23cgECG4EIK37xkF3lvJUOCmF7jZV7tbkfP2XRIC+T3rcFZM8PSRktbH90WvMsWD5rL/XVSik6I4ZUO3yj4eVVYGd8p7WTp7LyPyI6+IziApG44cExUgGidAyLVM9o3kKgwCwXqGUPqFFsxl+wp7zH1o3y1FjYpWS3VY3KjiQ/YfxQISTqAEQBuzPiQZ2dn7L4amQinyiqhHysl8FC1Xc6vIzv7Oq/ce/MC+U1fyH3Q8m4N8qaoDJTNLEuVnjbPBLzA1tV5cuZAojLnaWKLfUbIk+YeoAE2svBUXghrlIl9M+Jcv
#|93YBJwJ5yTDpNUhdicVvyikzRcr2sh5ErvdDEizpTxL5H433BpEN27c6ER/5LL5n41klJ/82dXH7DyAdOcc92DkZnmK0TAiP5hFVkcdrBY0CsD4yuS1IRZHbbBWTR9WVJM7eOa1ieFVr+w8hMIR3YK5kttY/oiBW/nkHZlpgkFcD9wAHRAkHAA0wslp5HVSBdEV/vmjv21sBeo0rSjT+1k4rxARjr3h5e/Um/ECfq+BVuQCMXMGWRb8CjjIflRrNoJkOetJbRUO4XBtVpm67YvU5IB7bauRGzQ9LCIEBrxuW/FHOHpWV/KorllcUKe9jFQ7E8sn/ChRgED2OAFBsJaJ/pUQCRfDXp13cqKoyVCOHiN8BW7aiCvArKY2vYC6N7MgN8OYP9Ha7wqHXwcraKamkaSL7tvKjPZJ/qDwT80LFZh8vf1azP9DqFCDPwAJetgwA20F6HUY8k4a6ffrEy7+hzq+dJ2+SVGDRjUkKOz7za3NcKIgoVNF1xLFMTDInp8FmY48WyFsp2agZ3BkIPxYoh7boG44/CDp+G+WCmtwnB+R8VQ0rw6LSeyArZJRwl2MbME8ycMsmK3spBDypvn0PpcC1rI+rjfKe/sjsjdxmKR7dvfMMesG8/SzuA4VcIlSk126WjCCJsqIQjYqXd230oz7JdyHLhhtlvCszXMs3wmKyoPJv2dH3DLXpiuLNrqk7GGaXFSkH9iCqEmDEJWBgae6NhbJhefKAC46KhCCqyhf2bBug3/Hsbs7ud9cx9jwlkIQws8CqM5YbSt9qk1o3yjKr5+p3V0itQUehAIohyJVSPmFXkKAYhGUqrxZYnH3/DzC4/A9VsELln2V9d4IDNwLl/3xnEVnRvlVev2q/itqtyFetVwV1zB3XmCfFlMPmf2Sn8BQv/SP30v75UdZxi8aAm9+yIBNwHkt/PQsBZef//PjKkDKSX2an9/z4SrCsopQRo9wR+4orLC5nYaXoDN5GMVym5HqrV45+bPh6/962SgGmubctkYJYaZsl
#|aEyWqm2zKCXd28YVjKbUettFYOux5eJupV1VJWXh1q6qSgqF39pVVAHFyWq7CsMyOHJtl8JwGsmYIHfRPUMyq7yeK0v0QVWgj643e+XqXGX8yBjtGu0BdrxYj0kB5npPf8ZhJhiFj535n1XRKezQGz2fq/0yYAJG4Vv1hZJjr0qGYXGBfhaCspd54OI76I3x8XeW6Keqo6AjG/5vj9ZVNnZ/NEqQrujx/PeTeXGb4Gymvj0bViXrgYn99nZ177HCuy8ME1K6dlR0gXqwf2C37jWy6EzVBym1IlMf7UZe+K1yA8CX8/EyOPMVuCRm7ij9jhv8bPrfDVfkDuOS4CRC+PFcutT6Dx5yZR6u2kQlVUGVstDj/ZFhC5ryI5sVwQLSBP6CfvwpGYFkKW+Z/pEVsoF+z2JdbxU1BG4RQJV+q7ZSeFTZsGf/gGZq7J0z8xN3V6WhptEMMPGF1VP8ykYVDKSjfDx7LJmSynwvNXvxhsfvLrA/skBg4xoaQ65MhoDKIj0A1kJ4U9o/ymDUz7+pvxSPO8d+HqKTMsH8AIaFVXQ2C0KaSganjMKK5WU50eT1MuNwCaBLPqaZdwvY5f0aHa9Hih9aLSr4+dReNUZcazPzQfL6G+V8FxeeAJ5lLki17W+vOT0vUgBRo+zvtZcKSqIUUy9StFMMyb1AJiAAQxvfvRgo1msFhd1ZIxh/OUjXm7IAMCEIgLDhDQz/KTiAt/OJzKa38Z0NG9lrQtAwHBWIclQdqlvcmQFj8j9NJVUDwVbCRvbqR+R+VJooQ5HvJPYvwEaa7oYRD+r9eKKCBgrhFWfc+YClWRbJQEYIPmFrrDCXAOdlEvizsKjzn1drG/uE+UCdf/3b46RlAF88a1wDTvnvq1OYq7UCGu9lKn50Rmw+LwCBH72sF06hTCrAkHiEfjxH+BuCF9idL01l2uoe96q2W1Or1LMvX1VBaDX2da+u9C5VI7i5l0/LC1fsxyuOJf66nmcvNdeYX8uCkywk9gjJzxG0wjy4lVMsy/BC
#|IwTK6nwVUrzoSOS6mWfwt3G/mydVGsFo9e1Xfufdw8mXDh4mC6ma1k8V3ddxbgKEk5VSNW+91o+GcdO5yI0A9CHoIwsKnQWsvwax8/Y1BALx8cgH1RgP9Uw+cXP3Cjipr8zUDYnbcgBNUeob0iCvAVxUwCWSQLGHgBTLMmhB2/MwoLWyDCOQIvqyNYplaKbs4i/iOAjC0HQWVcgHobYEQBMyRbysO9uySYivelJW9IsGZSIrWdJVX94rZuJxza9CQA5yL9cA8cJtBnUWrFFUVffMKs4PyhRBHVkeu6KRGySWGyp84e6/fU0Uw6qtaGWxDfekvELTq92H3AAVvwMq/hsxnl9Gy1/i/BVN71h9pe8zZC6eNh7FtdR+9EMsowCci+vavCAqVgUvSfRFqO2rFhuy4Dwapb8MkOcCdF3DLs1IgqZomq2vFFGqqALX+Cmw9iLQXYIJXSOp7poAbldZMQv5gTH6+K9OTHm74nhVl0SwF2H7Z27JOYQEjl6VbaqGM9DeNM6S2MMi4xP4fKLobsNQxGvICpMQmeX8LDy7P98BPd8qmoEF5BW/sntl7x+zCZ6YQLG9KH0hH7nbVFmZ/oXD8smAf7YIhb02kCs9YUBPnqerDMWVkpHTXUMKErkjBYk8xPWyZJpvt9e8j1cxP/jfGl1B0hu5S9fQhbAByGrkkZOGEDVsYNl9b0zzqAKwaCRTicIG8MIaKvgf+KLfG/8G//HdceVXPskVzCo0onQ2ElWPp2Z/nKNHJzmPbz87UbfUEexT//jOpoXJe/fsSn8YZave3Le3qqee1f+0WI7XvWmgVKj8TtXzRhoZjzWyoGzjnc70DUYQJIXlJkE2TtnqpShmGqRwZr/bbpKlX1TGRATXD6U/rpLxoEFfEZDJaR6dvbWNlbXlYeb/Q4y/Q1fZeG7LPtgU9XW4avN1OMfYOpxjVXREXthhzzX97cIPRT2/9Mooy4oALyD4b4PtdR0QfbWUWW0gj7aUwpEjQ/XNR1/89mIiWLHyuVJHb0od
#|vXtJJfw+WbPPQFPH9WLkBOFXi0SP6614Rcxx5NXq941RkiyWDP46sa0EhvQjEsTYAhIKrsN6f78DN/Tj06D4Ywz9Po9lukYxZo8rTM9rGVmg69tDmPHns2/3YF5WxO5Vu0XE3AuUMFTkcrX0OUCZQV5Vf760GbE8zFS3Lm8DleUvfeI6U9Stu3jFpsx/v148eeCWTP2XyCQFbgiaNzJe+bto6B2tnqC7RvaLVYHXFvBnK/KVdKlPVUhhwjxES/M0TwzHcULBkDpNxYL8p+qsGvZ6cNZ+RUKtje+gww4wKBT5KRuhTks916paQ7ZYnOmNmodEiIRIE3S9rbLkLQnis+qvk1GSfl/YVxixwpYhEBzlT/Q7SuehiqwFwymzGvLFyuIeUMTXpAasIpjfdcGRrVc4VmAXdceuwpXNwY15qqAwUT5qOYQ/b2m6lVWKyvrYv/7IX/qPKPWUfwRZJtc/PwQpY9l7ZxmSEZ6k4TlB9dkiqQeIqkTW2wPgJQSZuV+89jqP9aGGHz+uGb4h4PSMrWInn7MMFaVafsKjrRO5jXw434CtDniDKcUki/p9e7vivFi9+8i7VUksNOUvSYv02Bafu/korSU5r0T1AXZLJU1VwlGVhcsM5d6ZxzDGNYmbIWmSfKbYdi/v+Xw8j185JKL6QBn1d6NQqTMfgZLsinrPf/99fz8bqpsABNWE3Vxd4b+Th4VV/PtCXJ6tgKo+p5D6KN+9xt9S3yWVjdAWLKuaGIc9rDrjFdlWHDmsm1+/tkYf1tSr1D6PSIlW71YeKHitMO9GAZTb8N+qUPI8XpX28RdTcA0WUKRC069zB/N+F+u6URw4//x4WrvJ5qFBPiSz15PVy6A+qA5YjsDcBMxx655qnBX5rpDJl25oTXjoMuMHMB6OyQSD4Y8mJPlKId+8eeSWffE0/lfySvv7IWxlu9lOiaBqr6EI8xiWurXDlG7OZ063ZAm292dW7A1PTm8kWV+rq8crHpI8ZFahFOk+bNk6aUHde2RElvJ7qad4
#|PThLFovXtYoa4lOm/PdQCRJl8Asn/9fTkaEILv1t8mS1oYpHQlSQrsibB/Mi/16HHxYlXucZPUlJRWqJW3svLMOHLSkFhlX7zSICIwq/kz+S22N5O9/LEO7V9qnnQVOMci1nuWH0qpQiEwqVB4kB4AGjJ3yZjlYdsDAKlEjS6xbD7XVgWydlplw9E/g1O7/MDK4kmb1EHTnKUqC9DB/evuezkm0DsbwM4D4eAp8vJrDu3RNkjfpaBfhv5g1Sr9CiWulz4tK1feqBxnKLTOVluap9yN/JWKZ+R9NV+TZfLqw2+aT2ciF9aCjrY5ZQMbPc6BaL+B9VxCCQJ6V9hT+8TLap1FFkY/zueH8mmfeZ+5vc+Hu7tckpgtqZIVvLFqq4nneob3w/CYFTC0wG17BkJw+5NrLGA9d6a4RKFHtvDWB1NRQHDLwCZgRoksRQTnkQskxAfJn/WY4Zk0WssPyfIlX2lqNSrPWLsWFlBb818uXoF5v9PkuMCMqWygSJm45irw2WK8rZxoPw4x71BTbq3cwqco/quznAZOVx98+3dTzu6MizDTNwjzLT9qk2lKkpJaQk6uMh7Ip+noJU4MqvM73xMnu13PiJULV8ntv6bL7hEr+NTJEHW09SKhKf74/roTv8tfRXir/IlS0MwLpYPaDek46qDlhh8ucJ6hXX7tt1/2Z1x+bTGv1LC7GyefTFbihRlhTy77YkPOXdofV1piIxryKPtR7lI9L4rF/F07J3FdQjby71bfH3ujXueU2cqi8dq4hKZZsnvxc7F39nD1OgAJ8y+hN7A6QDCfoTeQOsD9zVm6lVlQIlTxwqKv+e5TkpH7+sFX9r1KsF6JDlgz2wSXUA7+kJZMXYyGX4GojI91y9CBY8htTKxhp3BVyNuWYZOncWuZb9/qRicgftXviW1p0XL9KOvkdZEmeRe1Rkprx4DqatKIEgrMBmETsAKZoSlXczJ/WavoMgjMLSDxlKOfwrirzMIwKvYzRokZr4MlRTJkkASv5LzuCvFdqr
#|Nc8HpLmqpkS5ZQO9gZ4Yzv3ye66FmmWqUNXfpK8ZOJmJ9aOws+p1NcrtmvUqr3drNV9XSW6Jj0VFhan2NS9ZXtVowAvVmz3+DvSjrMgPwTxFFQkcq0M1UuaJflVpmWKyyStme1nsX320YcqacJJk6czy013rYVs00JTA47xG1BiaIslnJHowNZ7XyJ/NQS8zkyqqk3q1l+ZrKLme8sLwQBn00ZYCTHbbSvjAKS946Reb2/OBeZz8W925Wfa7/kyiBIDxBauMM9iGLFtKJR/55+2QhZxnK1EiIIoSe8tlLgwSqrRLVSVQsljcywgvi1GYJNcrfg+j1FJ+ZIl8efKRCMwu0JWHCu7R2SsRIiggs3lqjRDVBaQaf/qbnaqZSXNPwyvqyv2iT3ZkkNke3dr2Dab6YvQwu/cnVdcAfe2ERLGjBA0df5OVSDCssBG+losrrpHFoijy2jC5vlwPJ9+aeQ3pFZqyLVF1PH3BqU8OdVH5LcPxSmq5fnvNknuJYPVXq7iU7Ts43Z3UcnPb/ZXPDLrcP8hUjqt9PJk/N8vwvnD5tCaVRxDLpA/D+ZPI0uXfWCw5FYkh18XUfA91DenyiBGbR7YQBSdIHJevlPzIj4eQg4fEMhTLFohI9lossyZ/f9Nx+c7npi1WLXU9zKC6WnnvKV4t672VPyzjycWs++b0z1806VUTOOvlkFsh1/qohSGwGtGl9VbjqPtT4VlP5s7My11S2f7LR/Z7qKhx3a9fA7kiOeZa1M3DGh+vw7b57pNf7NG6mZK1YGax+lRUXI/XUdUnhfD+rXT+ImZMPAcjkHv9Tzm3n+3dohGGZYXaJpbr6BTm+eNBJpIqqMKdx4MSZ6tLNzcGeukM1oy6bG3kGkx6fJCtRbZ115CU8IVripQ7GW9l6tkiN7+lmvz6nFhdVjFxI+W2pzIn4FU2BPYQOwVjwajMdSRRnKQp7F9//E9bAYPzZ6VtNgvNfMujEX9W82+R7PbHH43H/aVkJjaVfVSVqsicixp/v0exeg7O
#|7Ub25qvAOZbXeif9jozMlcaX20+fW7qbGp90gKhKDFF4/r/VIeKhP0S9OzWK0GeK8nsVOpj8MJriTIzKbYp8Golq8OXVbOWc+Hp4bqcy/KvchHp9UJhxhXprlFQ8PMvDD/ezGh4C/9WzJojb9eO5EsjTCRHFqL3c888SdROZrG8SRV+Pd0ltHgO6BqD+VQ9Q11XCtZ5rLLO+rlMowLso5n3NA2FvZZDq1mVQyS1Bt46TLyeQxR7nr9ryz08TPIujUO7eJ4aXPSh3lH+/bnO9Vfz24lEt8zpTIlkN+c3PM0vvCa4PabQEiRFETsLrRO9XB3LVij9tRXne2FEV2WtOM1l0vHL0QHVzyMNEPp6fkDNHlaUBpIAuv5z/8OOX9v6/HmI1163LjdrmnLfqlpx7mYe9EeUCEHV7/yNHEOqWIFdPMsn7n2fM/yoFpeDPF0xI5ysxHzeZryIP+mnk9noYTxEhusbkH/GCKLtwAwb2M1xAmarBXBNPJKvi8eQWog7ZfzeF2ZEktdMyrucGPW9rqtR633xThacXmfVkLSadD8njUDzEN3HqodrnRYib1Vgc4vFgd91hkC2JIJ6PSchYI7NlrrsP0Putehy6ePBLRq+FFyvRQ4JFXsJwTmYjZ8Hb8UNVZVdIbmWxuDZlD8vVFROl0G2/WIQuIeFzvC+03ycLbFhFaq/b5AqxzaW0+JWL6mO65bNh9kk8+8YTVwVFVdq87hGrbNiqP3nYUFKK2C/3yD0Iwx106ytu18evVFhpqf16walurebb6UvGKhe3bmE0pDRnG8+zFb1MrngBXNTVDnwGLpb92yWn+tPAPYU/yPx8n2s4oXYiR8bK5FViCwHJogdYUU1R9w8Ufkd/1lCmXCp/wI9ihe8BRh4POHmA1CIp7GVGeePF+TuV2X/7DBrLGGLjpUH3qQGHUn97oNcDfpdU3hXZbT9sLgDBPRX1URZ+LX+fn1LEPgVWa8t3Fbvhl7vYiAopn+20LfWvboDXg/SztFAkX2YlHnYL1M88
#|KZiuUtmrjZ73k7vwKnWvN9x+4lqx1eNI2RKji4jfk0tbzkYdjP9mXb3xK3C+uUiycj+V9hlnfgHexKMxX4O6z02Iz3I8sF8ogwfH4UVaBP5sfyF3pkYq9hdSKdn41WbeStAsq/15y98Vp1/tGiSwp8WJbEbyHU5XXU9U0k+w5xjE1RioZ2vWtkpQnyQrFtmcWPX9Ml+64oTfHuXZktU82NrTbCdLaQlXzhahHw/9oR/eqaSCPb53L5fvb3h7sdXiGgYhrxCV23IViHpS+kW3iGrt+YaGrENx5jUV9TCf72Sov5glo+eDUeSiVx5kGelle+/XOaokhFZJrxCc1cU+UP64QpRl/Od2QX7y2kPBq31bDZBcmbk4CO2Fvq4fkXZHZqr63vVctUpsJ4t13LcQFZHRagD6ikmfJkiUDtXjWhvGvBKLYm9qOaZ5hOuVnYFn1sTdzvhvOpulFf9fibYgnxH04LH9wkMrR/BKy23bxpOL+zce8EtL4G8NbeZzaEUr3vGjYr+zy6tZq0Uzr5Ygeg9m3u1DtrQPn5ys/85MfRqOJF9GUguSXhqnOaM9hLsefLYXWpvEHk+qomplK57U2+3eJ8b0w5z9ZsZd/T35Ke/3lxq2Yv8xuWl5M6r++re312dD4OSL9fHXvlD1rQwZS31c3X3zG5oXox9CeJ+4IF6+IB1mqX6xpMjvtltulcwuv33828f92Jr6Ed3VDPiHw7v/9ce/w/ma9V/gR8Yz4G92dD/4A6aoYcj/+CJ43hdwWTDUX380GvkTyRLC8B9fcgH98lf11lWkwd3MzbveziIpX/5aNsegQXD74SEQ/i9/AaMivD6FQY31MjcsALUAlnMboHitdEZaxt/5/sFcOf3jy/bqOH7JHoMCpUDmOwc8QVNAvZk/En5p1A5N/ZLtOwQ9MIqSGTPfSoLmjL9a+e9/h4v6Pq28TMN8rAkIVFFNu3j+t/VEsQME8LGabMm4qGeVP69W8+8wGIvH6Sqh5mEwslnOsOdLbejaBWhnS2jF
#|Slr42PzJUI2i+WKirvUMHBVM9fX9jKxilmovy+7JKV9+2fmS4nJ590teeRZAqhPJuacG0DdxqDRuTPFIZv7WU0slzxRcnzH2neEzK+FLA0wLGPgs4yEG3FEcw/NQs5F3tD4AhXGR3S06XRnjPMOIzwe6rG6pRI3Yu5FVLQxAwDbCe8ud4vpetqS/IqZZoP3Lbcqzm1lY/UtFPITQAHZdMU95fLw+mjlTN66PyvmosE8ARrv0txrVVZ6yKCisY3/VKgHDi90e1mv68tevpjpUhEDS6+T1DKDshOLMhcdJLsvXp/lXDVRXCR4YP3tyH4V6O/lrj81cx/fGVfnP4jSIPCX01p2s5eK42C+NfG9JlgemBA99e+h1VrxxhamSHe5zk49WtqRWnWg4n+n8Z8YVeaFbEO3LDVLLONqLqQaq6surict1Z9GPTKOFt0J1OLmF+up9aQJf9tqRq7oogy1PEGnFYUW2boBbAn4VMh4bL8MST0007vGKL408SPCPL7PiVvjAArqb8YBwfeORODWftUfRr5zfBXRUVGbaC4H9XwLA2sSWMZlbV65WxH3Ubu/UxyB2ZLfep3V+p+x2fvFAUFzce0lQxs7Fo0obwPJ4aGOhVNrILx7aCJTP26jIzuOFjhYcl1V8x2JYR1+xaF3JPQ4MsPmeWU1Iq6y2iJ3f4rPMcnzCoeIeqGsJfj2+/wlSXGe7ONrkqnoCRQP9eIXQpwerplJFfmjNJ+qqar9kSJ1JY+rGQSN3JwvBzAH7372/rhLgFOntb41IB6APxBoIxdLOAh65vv3+77D3V32urpTkR25mRmCiFZNXnJpZ9qcg8GZnwaDUJ/Xk9vOXB9n4r4oDcA/qA3lwXTs7iedx/oBdfsOdV1JQqfMWB6twfHbiTXb/USxu9//KsnH+rmbDeUGs4fwCIn9PYFUjutHaM6KGYFmNmvl7Uzm1Z4/gZ0S/JcKVOby6Nk/atLARH4E0MoAMdQJBKynITLw8lRswof29MXSBRpPdKL9fVvH90RX4
#|hbiVKTWFyJUG+pWjihWjupqt81y+WFnlx3w/ceVhoR0zeuvs+FBHaTkBQawbRbUBEhzNKs2NWRnjLyT0NlaZAVGBxOdBKLpcCmGWq/Yl3/zVcs//+JInsVP5/1fUMWytzgz5PICBLnLggPhL2ZycDIAORcZ740ZkJsSf9LhIU6gNCCiQN/HXqqjmz//9n99qRpMT22JmKAWKHxtAc2RbTQDNXxq2AGjHM5rDSPGyUQKQl0dS//GFRYrx99xcNooWXrW6zPZaADPPBsz+52I2/q22v6Ov2sTI0qYUvJdtPs/HL9XVCzcoX+m6M1Yrf/ilcd0v9Nc4k47/W7C9n42MIV7hwVOd+YelvpT9FcsaC72meOMcB+8N/L//6/9B//d/fmZZ/7KqmVWrCarW88tB8q7V5ymgJSIACGiU+d8NN8ibzLRUzoPfG9PsQMBsBIDl9ZbPVP5CyajZGW2yogWKkh3SJgAotJVcg1UALJPm18omT7qqi/Rr0c82qjxO539H+PPdQPc4AZgRNw4b+bcCbjjwOGiPQpXX8Qv+fsHMyLUXWes3AfhEloo6b+WLvUt1AMmc3KhCzZVP8n1yXwrBegdqsZTr/Nedls/HMd/pVEaZwADFGUvcselPwLHfqrGmv9r3Z9C3z5Dyd2TzM0nKVawFdFddEJ5M4OzbHiWoL4qL1/L6KxTIeOwJBYDhmjF2PsqfQMCTkD0wfEU9PvN1Fr/4/4OxM7Ot6P/YzeLFecWf8rNXaq7yKMlbZCmXbDuvIFNPWSZ6XZhfgshIKTEh1AU1aqgZGKhZFfktFxi2t5YakZId45jx70UJ3GugKStZxgnLSnLwaQhhA/nf//mChGeGalR3rf0dd2Wf5iv1i65k0YHbfLez6zu9v8lFFW7NulWp79rT3+adklV+ZeaUsYLq3rgrPBiJkulpC9juXx5n/nM7rtZmzZYrg6T/B6bcr9H+lWD8rjT8xYPeAjANPTDjSmnDFRZV4Sy5Dw5KcTKBoTlCJirlXoYSFkvFsKxg
#|O1yUeCx5TQz58lc3CACX5zbWrSxcUPBS6gpftJD7bG9gnTpeAA6jmnUJDIrryGHDVYG4WIqtRHnQDC7e/3x4rtv8vvx/tb3bdttYdij67q+A1WkBMEGI4E0SaYjbVa7qqh27yim7qtPRUfaASMhim7ciqAtb1Bh5OmM/J0/nB85zzlPe+1P6S868rRsAyq4kO+myCGBd55prrnlbc1q8LOyOG5zu2zwrbtZIwyxTAWsc5EqemjyeTrBJKwXl4t3nGeNaFP6ChYb1ez3NPi6WBRxDha3mVFOdCQOUbWp2OFk3JhvN1Hs5Lg8MDxYDZGyS5PHN6/zjwdnf/uXf4MtEGUVU3a/fe7fL2Sb7mDv1xkW5xr7OX99stt44n85IR283we/29vxqo6p5f/0PD6/WeK245xVOI9nmDfLWXzqYN8vlClub57CER6jiwGW12gNm7akx/UQpijfr6cqphfaIt09DBF7N9h0a6kaOYr0n+ew74D01Xn3AU2M6x3zQsLvgdCiArYQXq5k6mqhO7H3IacPAbvY+ZlM4AdBwO1tmuHMWdKRcA5bdZeu8fIDUoGiZVhIbKhQQua99ePsEeXr3/Ws8lNBcw9hcewhVGXzJvgwQfi2/6tTiatN0lNS1RN0YPBoNNr7/A0LmwBUZPfJsP6hvTW+faoOK8v22NuW2KlASPqrOCIcLEa1Yc88WLflu7C+TW9RwTA7KEq/g6ZFq+nNi4H6eL1utZkAvX+EfD0/P3yyOrVERxRBh1nPz2yW6DPUa7zPUxiwZx59Y8RL3pdhIQrP3mPMM4bNX/nri3L9aLlEC5F1JXge15grHJdC1U2u/BbW3oRw9OpTlUrD8djrOWdl3Zqk/YebWoYNbvc7uqRDAVm7OZD3Yc6HEgxBB26sIeoU/FZGzT08uQpSOOkY5u0ry9nRgCZvvWX6odLBeze3mX5JX4pkH/Ae8od+/ob8rWAWx171eIyMxgdOoplN8XdPr7/d3adNzW/up7llpFegvGANpZvNlSppkKgWn
#|ER5q7jqsWZ4h9ScPyOaUVuz4oLifkmn7iLGWLXRol0P7s5ihlTWX7pIKNqGuznBdwKFfbuX9B8bnZ08KYLoVKe3QdW0DPaiYRyvG0N9kBNUUkbr+ajnZakKLf3B+6GRiRnFtHaiu1d2C30vg5qerzdkzH0WwAs758cYfPoPhwLmaz7wUmvLSM2+yHN/MQTKLQdz4BtnRxear7feTYDoJVWnUbKeizoQDGiq9wqRL8dV6OQ90feAr19v3UujVbBaoCqFuiELLQVMB+3WiJiNCHUaIbb7NNtcx3lyht/w0XaAHV8TMuWkHL21DMyxFQtUg4J+/9zr9Vug1+A89qSqrNRDRrdU3GZOLNKG+6Z2Xpt7iBuY68nzYPr438H4gpQ9XiTfLbzHGZcA1wxBevN/g4RaE8Tqnt4Hf9COo/b//1deDvZpv/ivdhuV+dV9H/9xsBefxRasRjv7uCLpt/V1iugUmKsP5zgvsaQEb9x0s17TIA9i7y9ktAQ5Olg/TeQ4UVb2F9SgMoNGjDup7D4CmIPAO/Lc9rz9LOl7Sbva97i/tGfz7puclJ35ERdD4AKU6Xvf6+Pb4u85f3iZdr4O/r5vHf3nb9ZIePPS/68IHqNa97uOX/l+o+iqbQN1jr3+dtH7tei0gJklrHENjzXZ87PWaPa89a7ab7e9O4Y/XHsPrjtdp9uDfdrPXbP9Dx+t7UP+f3va9JLnuzrHwbXd+3Gxfx8kcS+MP6gw5Pxpp7/p0Dp1d997itK479JAk+HQKA6HH7tuk7/Uy6BMDWXhJE0ennzx4eptgXIqnSxxDi0+VoHGhjxCMq+2dZNAn/K9FBdrwB4APXSRQOpG3CbZ7ApJE0s/6nip7jJ1Byy01VznUodkuLEzS/zXh2rcAZ/jRhJ/fdX+FP60mPPzS+7WFr5rJP2EzSR8giIO95kW+KS6hIWr/lw6tw7yN/3ptKt2b9Zu9X47ngB9Jq4m/T+fY8nV7Ds+d6/Zt+7rZJrxotz4LDbT5D/x53zv1cH79Zt+P
#|6EQhVITlSmBs8Ja/efCVXar9ua6AL6ElFEwQrm2CIUZOkY7b9MO8YFCfeqcZ4JYaDoC4Hff/ASfI/+vOW4DXAl90a/oNbWP95LY3bzVPb+M2tcDuLghXzGSXHeMaUgu4wp5+pAUHrIadoeZFRwtBozeDr0kX4XKK/+v5ERo8DaSw495t0vUjMtqaD9QQu2jQlkhOfukDDsBywMbpzQAO1/1f27xAt23aGbN28+Q6Ocb1P/m1GbdxsoBFvV/hD9QE3GFkWUyWhHZJCzc1Yijs0NuE3sxgR89hU9P/U3H0dkBAIsS+g/KweoBDWGGe9JsnTazQI0LA5cnr04fd3kWUxX0Q95rx8RtsIPk1iTvxKY76zTGuXys+/oe+18Zi8KfFA6T0WtTCddLWc4SfLY+w+ru+mlHbwISrXk03NLXTX7rXPUBRICG3PSJxtz39oskDFaMrkjfonnZs2+tmOHO1Z495L8FeacNmsL41j5vHAG7YZrjszb5AivTgtFy8EN1md47NftedQXUqRKciwhMQ5/S7zhvAjy5gNoAGwAGNwYYmLpZX6MRGXaI833WZAnRhpfpIUzvXybzXhOVgACBHClsNt3ITyVL7+mQG4z+BHppQtnnCgELtNaJ2F0ioolJIYfpvqFe162FDeZ0ZwKd5+koX82BT9WYIkGanicS+y+sBp8o/CYXYaEyOExou/zjlH35ESmAYJsEcoXraTFr+s8fhs6ubhShDYX0CdJUN6aiTg3tKfM+5j1jmRz6iin8RTxfj2c0kL6Q8nNqi2/4ab2rg8e2jzzDwWrhKGGzb88mcbHGNdT4dJSMzwLR7QGNID/wG/m34aH3CAHjAUFpdqrcqUydaEGDfOa//vESjkfueHOCxcZpJmqY+wtIfdQftEPo6e4nJSb0JliA+4ByLXcCXI7FcwxQfn6EpIGCATVGnCcxi4J9r3vfCD0Nvindi8vV3H96+SQnU0xgLAPdBXu/Abjw7OvJ+pDjkGYVgnV01JXs7iBUw9xsYMxnxitgj
#|FRL5rl4v1ws27wGXcjeF0aLqgVXnsWJe1xtmYDhvwMDX03qbnHi95Pqka8D6u2TSPT5ulUGUdHHOHLnQG8MK9aHOGESLXnLgrdODdqJWCq9WYlndRx8wt3tLDSC6Si4h/yXFnEXj3cmBhw11DjzpDMfDju7pQQe9DLBUW3fQOz45Hp9iH6Umur3aJtonlSaujq8ueZiqCexny5ZMaQJ9BVQTXTWKE93E5LTbgTFDE5xGU8DSYrB0ulyBhr91Kl5dHfeOjx0QdWEvA0VChgH+MYtBPkoCt0/51gaaDLerh0s2UDXefiLjbeluAWTjcceBGreRHNe30TuttFFe2nbP6yBBREq55w+W6R5/pkwHWJX2dTcpY92xzB2N7g7e9pHVvE2SeRMoGZxbJ3PkxtpE1+A8beLZ6p2WUVbWpndMKNvp7UdZIMRwzAM7ASfE061oCiXxd2XE+WK85L1WV5X3TOdU1VXr7Iyg3bkFHrJ9Auf19fG8CyT/+hjfH5/eNh30mcPLXoKog0vpQnDv6HkIpwY9knGboICjJzO7QyeAFneuTwEm3e+S7l90rZN+7wq2oskgiJRccikFragbOvjWZnzra3w77Vc3en8/tsGpCgdvGxkhWP1j/Fv3XIZB12kF2Mt+//qkP28eA8Bab+h5hmd3a97vNolvQr6d/i031VcIufxIfEVlP/b27CUhB+1jA/DTXnfcrtmPFgn6XBtXp1d9BpK1xMenvMRdRtDErHGnNWlfjh1odBLcnSdqWtcgA6MrjD2zYybP1syOLdoqRKJTXjVVvceLjrheUx0p9pPVT7j3pL73/r7e9fxOgLAC260POJMwGwBlLTBU7bfb7Szbt+Ka27QwKfE6ret+95ekM+vABuk16d9fuv3vkuQve4eUtIDaAWMJBYEfBR7whGp3fznuQ2P/pOtlp1et/FS6p9MeOv9YGl4n7h6UCHL/+rh12wUJlqihB1wviCQJ8Zsgbpn2j9un/WziYgOI+O3bTn/ePWl2+vDDAk+31e+d
#|JPbanPKhK/vWxvy2hSDm0M2zK6AW5c0I/Afyqq0O/yrDv2f3iMede2IdW13129VzPrsaX5XmCAdFH3UhPRAusGt4cdyyXtSSj/0ktG2Ox9P2ZTLOni6emANjkmM4QCz+0dNpadIDez27sCDJuAXSXqd56h0DmQPpotk+HeNiekj3WiSmoMzRPs1I+lWCN0ojZrWvTgASlVMu6dzCxAFJzJ/fOH2bXF/2O8RgHH2k/xBvMdmZtWXgmDru3yZAqk+aSMs7ZkAIgMub2SUAgNcJ5ORj2CIZ/Oi0REaEIbfgDLKmddXrH9fhCCJDDY4kvdIpUz16gRnrtn5Nmie4f5IyM1ZHHhxBajUdwzrmAZrBWJZyRCBHxElIzG/VykI8PJSjrE3YbnWy3sln5Zo9YpDeUmd+A4QCCj0P0owlyrDAIB7UrPQUoeEBRZ+Bz856fkR3egY+ufL5kbLoDh5IYTvotR4j1jZp/0vJ4UVOwXRtib0JPdSgAyQwRFerBZLNegvffkL+QxLlwhcC3xSkqwU8sDNmgY6cP717G/uPpHZloUIGyU5u+wd5DbiAASTVIL+DE48GKRYGNUgUpSSpJCuqY++nfJZnhZlHSwaA3Ln0/vf59nKZrSf7+ydW/j1exvAjGkunOpTx9RI6wHY98TSTwYnpXwPHAef+ATILLUNEjfcTi7jK19PlZNBWg/rjNQZgwkx45CKboUV7ARyevtjXItcEgCi6Em6up4VHzrYAM+ldscMKi4wLXHkU3ONPGC4BpykVPfTe54UHHEF0wI9rnutEXOrYsx9d8wEet9M1OgZ5b755HXuvRFoeZ4vFcuNNyHgIq4tBMwkBZcwwAhkwc8AyXEJHPdDL/Dq7nS7XNsQwBESL1zI50Yv59XKB9nIYTetv//JvCB5xfUU8zsgiQf3AADderxXJpApo04PxXGezq7tsq6FMXsl3S4DJhLyZARS/IFYWUGK7xLWWXpTHIWYqQx8SVUGhAjOvChfo6cnZlfcLpbEeX9MmNfs389h/
#|AkDLVp3ibroZX+cFjWXJia1djKEPC7W38PaTR+4GXIXrq0Fr1lSNW714emGAbZtZ9Oh9Loh6dy0Q5SVZ5xkNFfZafj/O8wkPQfeKLp0IYZgArDXgjsITYQsVpvBjzZAEIxhoNLvpxwV5wMnvbMbUb4pAwtDv6BVEWAu4z8ZldBZASEunjC7i2i3jYT5RbTPjdaBHxOtgg4hygPnK98WP6HrDoN1TINMOMwiHQjvOy8r/9d9xRJ0+/rgp0L1Le8Ui6uGpGsvwgYAUtEPZK3225SbwmkCLMKiBf5GoYxr05vKKszwyekDHAJLxbLpa5RONK7T/C+PVK1BArkOtyB++QhrwxPw5vIwP8vt4ctL11bQ/IElYLprFeM13l4F/wNHjji7UmJzTi/f1JZlfFnBqwLaWq3Ccxx1hgCOF4Wjs5xWGHZnDEw7f4SXQ/SDby01YgQ6w4AHzUDRP1FjyKc6HPMevQJWm33AYFDr90SWBjv98FvjaqcUP4+liITpLVcmnAaONVRm0yWshxZr80w/JxLvI6R39wldk2U+5A/hlrLTj5RxOwk06z2Czv6WoFX4ldJ4pjndbs485HLIpj+VNdqmCisW3ibbvFxk61BXpOYBMbQfreq0fZZeACsLQOLgMBPyv/44682y6GJz7hXA8/ppPAYHABSGatPwuW2PeX+8jHIq65Q/ZCvBnTDt2ucoXcHCiGx8dU2ixMl1cCr9y7m+EGDPJPW09XtT298fpYlJco7MY8LgrHJ2azR26qisi28EZ0cncw19INbZeW7nfmv43zA6cqynScdZR51lv3yiE2PFxqodAHAwxN8SDYAKWcemihekZ2BuErKKa59JNJEQJaPcScxr5jxdOz0xP0DFEd/uHpaYmfSYmfaIlrBTPPLWM5WV1J93sy6z7OOkvHQ55VzGF0ON5Q/QCt7jFiSB7dFqmlMC6mGEJv0O4YA44OcYIHzwfqJu7ED8AIyFbwGAC3m2QyS88uuJr7gDr/i4en10Mn83yDfAK95vvJykw
#|IRQ9xGfq4dNe3sJg06tsVuQREvH3U8BqKom8cYpszPt8E8AmZ/TlV2+zVRBy22gCTc9h6GjcpB8qOP47OCZSdP2IAIuyjx+xI35EOSl9uAeuagv/fRokj9zWZroi7hX7R79CTvcekUfxj0TbqQGbiGaf8h8AqETwovtoG0lskvTh0SGpD9PJoNFgQES6MGLVgMYUx7FDU9URgh+kyUeyB2lRkNfkW3QSyu+JINnWNQyYBgTqYkimZ21DyoGF3SJnIFViWiuuqKrSCNQ8LlJ2RpoW9DegBsIR/Rmc05/o4ZG60V2nLlRoKPEsX3zcXL/otLrOizRNk1HztAXrID2G3Nb0ygvsgqG3II+olF6e25+ayUU8nXA1fr+6Ka6DBbX0aK0BYbSaOT7wUFzAQuH1FLZEwFBBeNnQmSzH6f98/+MP8SoDshLAmmWz93xuoI/X95t8HphzJLRm8xyqerud99yFKLyl8HZFiB/1k8ztrNOmOnLkxMVynger9GwVi1WRKqCpNJRp2ksxnVhbiD9YyEAsotX9gzgp0mB/vKRT7zorfrxbBIyb0SJmXgFHxF5UMI332VX+PdDgj/k6WMBC0GfoGevqF5YTrqn5LXAWmxzK3Jea1B+29CHgpX+e0vbzDg/39o7FwhIonDmTzHvlyezgqZC5nfPczM7b7WALG6AwWKACWnKJrfPh4/QqeH70z787bzVPs+bVxUP/8e+OpjFypzAYKmUG86hbyoHa2c3hSSWNnSvZ3X+Ffjg/r9Sv18u7hfr9Jkeyzr9/opPBtpvjrL6kVzx3TLeGRzdHkdMqFn+y2erynUNPF5XVUFURRbLJhFFkKGeEdlMUUskfn5l6X4i/VYwxGMlIUhoVVyL/coANcy1YbxGzxuJlK+6V6wiTiSS0vM1ooAEdKuliuBluUrOzr4DDCsbp2RjmBp1tZEA2pgXUKI13gxAI3Y497pTAtzEQUjDif4XqQb9EB4GbBibYe5DXdJBhNDccoxwmqUX7YNvZR4zQn/PWhfG8
#|hGkglU9hFmeKS7ZmuEjPFjxDy9kVj15dCTn2hd+gz+ZgA3ZtCvvHIr8OkS0qRDYielyQs+j0ahvIWID2mkOcEFYgwG+J5yAI6K7R8zfA6zXRvEg7nVZLTlSQBNfKkVPxCARynABWAnFGFKzPsXrpE776moMEp+ozLDH+DDXLYfmKBiGDxm2ZWJE5Ho8sS8lXkAJm0/GnFCvR+H3fhiYKB29RKArIyTzCYHoRUTyemxaayCe7PFh8J6PlOpXimBFjvXk1+XOGURJRnAt8YDrz9WUODBe5womUyQ1osGlvbEcUxOFJh8IbIiIuKfYk7ka0/RYbokWwt8lnCER2P7RPaHyZar9pkLChjrheB0ockg2DRWMSczFIUupzXirf+miGRp417KUEki3qCOxy9jLgC/TQlk7Ks11hrlLYH1jMHgfFPYw5qO9XFLIx9THao6/YGGokBrb9jldUowKLfC4ucGH6ggX5URXI07MHhnIuSUFhl1IRB5Jrfod8zVeo7Ifl+Ho2BTj+BNsr0KwNNDKm1//4ch1jxNPdTr85W8ekszCv/gSFYLrWCyjDISrD0qBx2rbKAgT4Dd4MFtpgkCRkzH+HMgOrb0BIw9IcnkFoE6+60L/nUrXE+81z8g3nDlC2YF5yL4XhYVBBYdi6rZAeQYa+EiCJaFLqCglYHtC93miJGho9q+f0Uhrc7Z6beVvnAFX5/OgUabd4Vm59tQQZiovAUbL5A95/heFeTTcGsXAiJbxS48ZPEU4MCmNR/LmnKH6KsLwUVeKkW1rNvXayws5iONZUscJzEAKDIppKXVWIjvCCBRs4rmx2eDUdp/h5VNJ9DXhvozuvogxaE+ZeQ2MZRbRhPBBUh0219qvBurOzl5fwXBBnjmqwS3VPCF+SFE3KMbkxxEqyBo+CtotPyjO5bMIEIIzRGsfk3bPoul8ODudHBCdooHpt9AwDraEacfGx8DDVEAfcApJ0O8VgHqxmiz2/EdApOfI/WNEFpAOSjdGkwaaNS8wagfrFgf8V
#|/1SKNDQ03Cyy22w6wxWNeVarM54CMkhiEyx5NjJgybfxsoIjnrVLhwq761gVueZxqZ0h+UN4IUvsEpu6TQBQHzoESIIwBgh92K1E2iXQJWAzAfsN8C4x6yoCX2WZ8iOqMfR4W+lohKUtoJrHox4PcQ2g6QQhdO7bQSKJUZ/O/As8lIGFqm2JmBybH5iss7v3GJ0xKPniwpFNGlT+CQOTWznr6TzASzJvMOzZ15kizFiUojz6+sbM1xj+G/AkKK3uOSeNIGbiguZxrgxy/vf4t/BRHWbMGf5X8pM/KK26zyoYeHnhKixIu5sXaVWoC2OeTrBJz5R6RfTVcODRX+QqzCfcr+5kjQjETRmJPnguHSsNhZgfcofkZOvNXmZErpAqmoNlNbLyIOlf66thR8qUCXjb/ONSB7NQmKci2vkNgr/QGLz34ZCYl+ZKqG8Pn2/dUdcUlE+GTksd0ZAQ37kAasns79wOtVCziT1dW7POpRdKpuEWACavNoCNMGDYWM4c/UguipVbUGv1WFF9UJgmQEVZQSM76oPi0xeykB4VtplInVzRd0qohaXzCf9xvtZMj+aNYv5k4pUsLqTwceobxCidbepAqmnB2Gca1QNQ2rUXDsgWxXvkhkvFJAYWYhayl6hxRWrMtCaPsFTk1lNrBQQU2WEs4Uj6NolRZaCO1uoRs2CVofQDCgHRKhDaX225xv9hySuP8oUooxXLw1eFangTRSnz2cQhlEN6pZHYfhLu0H4VPvATx0Px/aFFkIePpEvhAleAfQVxYsw0abq8XBDxTHVFl7rvgbqn+X1GX5CeWsiCy7J9UHqP5Q1MfrdTfHWZA6OoRqnm7odkD914H6+XBYm1RjG+vM2D/FZtLFwrKoTklnQ82WUB31VDnLg3PDs2O5GK792EQKkMplJRewtezZYZ3nj3gB/xh/zZsTdaG0Y1ontCGVQhHFV1sBJmwi8fuFmW2lDqSa3p9FoNHyU3uwyKpbrIn5rtEy7yKOhspBzo10Dubgoc2x2csQjR
#|b26hKm6aHAYP+5UXD7+ApA3/yki/oM7Nyo+goy+vMMZoEjO7kl5TRznFM+aWlIhIAAfqUWqZ9he0eAunM/wToxT8/ZySC2zyd+vlKvtI7gdBGD2gsXNAKpBxtkLqxg/s3DB4dblcb96zo8NGtCjtTit8tGTUW63cMyBAbBSWV+7DFObGdc64hvvpHdaw0DUy6xiGoUMXo5WUDTWhEuhWAVC/fp8rbi/d58q6q2aJn+6YUcGGr40EWiuFlblKFsEdzZ8IwWmnLfVYqcYeDxKZ4DrDqIHLOR3InbZQYBHPUTEm68QGUlwjtw+ygZB20S0Zul3+uFBB1Vb5Wjfh/SzOLRSwFSBhObKQUZkcg8gdRg1JsUKFljNkINkmaCZWkftUAXIU349GAVYZ4T/xfaN90h20QkUwt1bJrSoZb3e7ltUcuQOlZc0q8bMwe01FF/F98z582W7ZdXUQtpRakXU5PNy+pGcQjKHfZjJICIvQBy/gggq4VvPb5hab7ygV9VbaVFreuqLxtqGH8KLd7hpTnJbdnu0zGN5HW4UKti13hNfcbHbdOJ+gLpBFilCshHZFMQ66gFQmQkfuM6BHdVeRKm012yj26cGiDM6mVOjIE7oy3Fdq2Xc77oJOjpfYAP1qJC39hRQBZ/SJfjbxGx9WUgIjetN3+NE47uqarE3jqvy72e+FWqjdt2kTtncQ/NhwIno19DbJFsrNDjaOCr+tXJDgFe2VR1dXxxTmc1TFUtvwjrYw42ae0vXJiJhh1CZHGLGCooT62WLrA3PmS4RRv0F/gavlQZGB9MBvMKt7UAo0SmE+/Qb8wW8U6ROesnu+BpqTlxP+xWcddFei2EGb+ramjkPqq73NgZaQtyuRM/YKCeU7DCTwqUHg8cnX0gt+H/pRK0pa8F+ZGLJFyqnMhimSotkh1gsKaCDuRf1WuboILbudeoE2R/MkvkFO8+irglK3+FD6EQZFjTrVtsl8yTUbqVqNv8+3KqAgL8QnjK3nN/7TBk5U933C1ZaIgnix
#|NmZT5qeRr/a7P/BRsDUr9YlVc59MDBFqVbXusRgsEQh9o2Qj4UiFI7RW2Jo3O/c4MJtxyxvZFy0LaA0bqLoEfN0PWOOl43aCDjvQiOWluq8FORgVSsravIVd7y4Oh4raG6xRu2m68Rrd4spsvCcQZAWaDBDyCIXJvDGBrwGFk4gtPSO0Be92SasyM3RUKs/rjfhRzpZrJ7jwmO9x81TlwWxlttNXtrLRsFYE58h/uSoL1KhiZe2mCX+naaAb6UtFYsN757RpiKj7JszX3hhsbvgzKcVGKxVQDdnIH2g1f6LfRovM3biW8ZH/pXHWbhaUkunsZ/prWqX9JhOoixR39nq5yEtRmSSqmm8UAiJc4yVPFHY14PbwhI6VCnE3xaqKYy/IPqiVvLkI24vya5ApyGWaRHy3AcLKWAWiTa1WYAzaP6KmrUBz/dQgDPDmEppSFjfPy9H+h7y6xCcMtMHBZoxs/SkhCSqrnCHa7g6BaB0QN3c7/q3GXtJKet7i3BS+SPm3gi4fjv7I0lG8KliPPrDe2fLwE1r0Z6J5Y/OQQswa1UqdSp9Zk3rud5meLRGBK6CaI5icKiFAZ65ZGuTi5Ikd+X6DHYClSDKK4Q4AacN+cOfkNjm+2YiTC3maYTAGCrIAC+DNlh+nYzi5izHIbezFjnwgeeITNUOrA0i8yxWH6BTbJnN1+HF1DfuriA3jRS0pgh0gL619PsQdOhat5+jhfrB9kcTtaDu4fxH3+4+DByj/OLTdDEWaBZSzDQbrL2B3lUzEtbVqhE3ETWSt4/vwiP5+ikCocMr9qUlWYi62VcUs+23dXI5gDjiXI5iTmovNk+qb5GL8IAdypZ3Rt8x9c8vcb/AwUVMTycMWH0IAczbTBYDJCIkaCFS4SbSvfaRbcmo5UtOcZzfnq22ic7iUNJYkYlFTAZyFL7hT4FF+7zsTJHzVtvHsIzlJiIJzt3uuVB0E4T+iC7zFhptdtKjuImadFqJzALbDXmLFJ5R3K3JsIB66CAnSaoR+fVoi
#|0rWVGcW8IBlN+ek+2kgFXelS2A15RN6H0bb2w9YW41FTp8PfxXF8X4Qc1cr4nslbVNjZJbfwjjeeU3RbOLBYA/oAwS/hZ4SivAP/7+jW6MvOSc/UxliJKZQcdU8HgWpq1G8PTtthhMEa+WPX+tg9HhwfWwMo9UKrHF3XdW1pdRGXzVRh9/Si4K5pOmmfDE5bYXgUsCBKkqr1tZ0M2kk7DKPgmsI9NnGoUFpkT5ROTemk2+PSNGjGZAuenXZEwzlLDg/px8skbp2OkgE9mDpAV2CENBIaVKg2xVFblwGact3QA2oGOBDxNDGlm/0h+Zlp0uDsKNyQwafovgaqR0A36+B61A4tP2zYxCkFZoRW4k7Utmdw3wzuFSF8gSUtMicT2DaDrSKCtUU+pfh2WBo/0hKySdvHEs2FKyHVF2+M5c1mf7kjU84mTZXSSaisFHZj8DR8JhCqqijvrnNSTVZ8kfjgLDaB0ulYVKqeffryQ8mGAXQ4yWeb7E9nrVF82h4gooVRXjqp9As5khC+0cMKWNzpbT4gVeij478opNI6LVdpPQ0cOu76JW0TfsTXtoUBaFwzKJ98SesYdyefI1YNJF9A+6oV+p3BSV/K27hewDmRA6sSAUrYw19eXRX5JoW3sA2byfCL5oU+rG6/IQymkfY7L7i9IRm7YEaN9LSl3pnzfeUMbXyzvs2DLLq0thZelkPeqUxqzfiyOZoBDXHpnkRaV6lqjy4BRFm8HVwCbDPciHGvYytS71NdtDXgFqPJ1rzkV4OWHZDsrd/I8Jj38C+c8F/7jQBfTO5Dehng28lWHrBn/QWHo75cShvwzoGGnMC0RKhxut7MZ6JvevIUd7wmcB+lyodXeUUbyw5+rvVoyFLBEywRkatKdJlq3GHbQIR3M1OzanYD8+nkH1MCxyUygO0IXvwpJZBcIqvX5sI4KVQn6chuOGvxvJpOWHKfTkwkNe0HcYmR4akAvqeAaiL7gvQrhs2Rb4Vfk2I6tPwNzAArGdEWhduP9YGIUIU4
#|+UdaJpwHMIISMg2+VHYe3nOBpQ0PdNQLjNphIswk7ZP89NKJGNFsxxSZNe5hmET4t1cfvqE2gkTntwav4wAbvpm1DVpcgCZrcVwAn70k5xLMCSyRGI3DAmJJbPsckBijPy9i1x+BG3p5hC3zWJQ8jceL5Gx0XIYJT2SglNsPDZBvpov8wEWJozO/RFI26Db1tG7akkv1VkFLgBEhXYnXpqYEKLQ/EO9j2HJ4ODx8ShVOnjaOBWNIt69L19rwJTnNxSiCAlIDWAA78QJ9cJmeXVr+aGKO9XVBi/teb+iKDefcPDzk3tlvf8XGE/MWjgD1Gs8Ia+SshIAyqH+oKcqUx5nDSibm6UsBgXQYutGuA9XKyMd/YV/GJX87vAdhJif0g0wXJm+o37DaYcZC39hGcqtsGMb7U2GecavXDPPyZj3ODfXUUx4p6A3UVCLxr64pK0UGqo72m+NrI9wJ3R3RldVdEdSI4dURarvG0nq3vJlNPPaZ8DJKR2HZV5nLEqUId4PdK8kabzlwERmTtQvsurrm/k2Ahj3aAhWm4vKL/Ksuba8OwlVYRlpBRoSpW85xvhRSRN6XCO2qDXmTnm0c3dDAUY5Ky8pxCzFaHM1wLvxxv99WHYHjoYshDYbvCYPL6KemYnvpE1vMqTpgkK3Qoip4pRRHjbN7JN2SZkAuK4vgmOIsnnPfImTI3aBFyPK+XlwtU3dWmke1VgmfhQ8FIoL3e3CQ/EKHJZ2k1Zfs8Yi9xNrtkZuxnB4t7Th+k+QC6GxNFS1/a6Uy59wK3+BlAKeQm1eg5rt2i6O4rY63pHGUpAG61EojsCMm2fZQZSlETyN3TgB2O4yC3Lds+FaP6h4VXfymYDepcYRQV7wPD4lDwR1DWvPpXBmvLKcJtkfudnZbrmY9A+bX+jjq9E4xVkskfmDOtxYgo6Udrs4Nj27KmKQcEqkR7YSoHeQDp1n/r/8OG+X3YpBTKTZKhhIOAIVpISyrj53PsVU28WrzjwzCxYbKICgskCRWUjGBfBWx
#|SuyjHNXXGlW+mOh8kC0n9aMMoyYhC7M7cqcyMOEbyMjq3MckzJDlQmA3Ki7BNCyZmISaSg+IP0ccszBBOhlRfAV/wDdIKxcQaFCqJ2ua3I09fo1mzw2aAcvj4JluyQ41gvjKa3BwZmKHaDJQvWrG0WwA0D7dbFMnnCEitmcINiJ+fda5xAJLfU3FHuypSsIPX6EhTbKUwNLh0FaZQsN7Nxl7c9bRERm3yGQUQEo5f9p+1Hiiq83+XDb7bqftp+Wrcu5NUp0sLMa3AffiGH60l+XtEljB1dJcbHt0cLVCWP7zs2T9BZwJ6AQIa74N/GYThR4/EhqDmu/PAkbKpjWT0rd+f3t/9TQ/FurmIdKWlPcOXQRBBp9QQHS909U8xCYp12AtZ+fKft3tzCvywbABzmVqIR4LvRJCTQWrHtwWetlOwyX8kdoIO67+NbtnBtq1+HvgIQm0RIDUrnGmXh4CsAHlV+zIaF7PQMjTn6hHvnppd2TcFK0uAFB6hkRhlTvKN9iWTWKBq8GNjLIaOo8AexTWzOOx2r49/MvZzfqpkTn3j202muMjGm6PGVIi4zFdSEZmnEOi6Oeq/oflQ2LJwnDhuOU+qSmyWUZlm6I4L9ZN5+d1TmSqsHxDlrC0G3Qt+GSbk6xtcbMCnjD/muPt4Td9J9zEkURq9+1ynYKkS5ywvu2llccybYvpDJFVHrgcPbrZwEL6qMMV9XHtVqj4zquYMuhFX9Zb/26GF4gi2tKRxI9cLDdBTJoAvyryEy9ebUemEBEfV/MZ38NnBGHdZ3yvpT58CB9QuBNQ4QsbOOHQiu0gigqKnPCEqoIJzEjLp9J0idkPw4FSWOhIPA8C44FFKKJFROzYQKzOMPH7gdbHR6utfvhTRLvufrAYLeL7AdtQoi09bvlxS1AjOXwkyMKKGA64gxthIup723L7NCHD2xhlLMGWFJaIzjhV01SqkYl11+L7CSDQRD1VQDq5N/crmlDsHrXNxgYBb7a61ZhmcXhIWu3r7QpQbILlw5e9
#|km5GF53EC6BoE8bEivOF1sRAMVLElHQsH9fZ5SVyEepcknY5xoJlGFArKP07/alQRJOS+WAFS4jG2kirmGEUEVeNlcjN5EUr+WB/uyI4cIKmxkhpoNH/fcAP8DPKxDlf8S7Qj4wN530Pq3PfQFvLJOY03vdDfL+F99sGmlTU+61weVh/aNnFqWGZrDIQOnAEoLGqSiyBEzIODMXoNyHrgGvTk7vwZeSDs6b8So5K/brmqPzvwFYnptawMk2lctQzfVZdOS7jLJ5BmEVYRsZRTfMOQrINUeQOc1vC3QoOKlpbI3ywTlspNHSi3Qi47FtJ1Tsi5oqIviEyqlDsoaUNtU53NaQJXi+qGU1JpYwUDYuGfIfIQmbc5jIpvoCjz8/K0WrXfO7WqozPVoR6uisVSSE0Kg7aDwpllb+T3BPX/G9hxRqm7Nux9+NihiGaJfzrlIOocpZiPty88XoJPFSBbeI31Plyyppv3r/rtFUEUGx76U2WOqwtphMeZ7MxyjqU8B491DHSLN8JV9lsKNDMt9NZrq9nYPjHzXK8RO0b3sHLBz6qy2s/X282q6L8HSgzXSpGZcAfp5trwAG0WPgSvs6oaXTfI5LgBj6mqtMhJxf5HZuyiZlkd6BsMVny5WxRS3b6QA1nUyBI7ShJwsZrgDKwEHelMtwzY2eqGw50jB66+5I+iMQ4oFgnKDqqVE9f4x+UdfQNDz9SXjccoxF3fKTcJFVIRYmf7EuwPRZQOSIfB3iRMIDFKh/za/R/hbOVfkNfm62UQEQr0haI/MtN2kwiTDb4U36bom2aYgIWl1wJmBb+gRD+6qZQDeDjN6vl+BoamRbFTY7BCWEu+fSWfrLT5saEJkSxVz9pOEFVeAnEjFV8jsoNxoA6D/iD+OB8glHhJ/gzIrFxy6PmuMsYwpCR8n3+Kwxlom1qH9CVxPcjSsSuHtY3C4ofFOENIgwjnLa4NVy9dzn5QMgcoOh3WfEWQ7DKm+t8hlnpnRhxYuQlyL+mNMM0N16hw0NeNRi9
#|ROKhKCQ/3i1QpNZBW98iR0Q3hq1mglDVjinG73NaGf0Ob/LpB6W0IITzh7ZRzZKikD0PlVWNBCMdcY4C48FXl/LjGy5o4o6xFwK9nAC921jeF7ag7kRuocjACLiAuldgtOUwPaRi+hdgu125zWrYkf9AdiQfGeCblFXyi65L8BUJ++5EVYx1QZHbigOOBqAPxIrfoMQOWuUL5AtYFMZf2WwD06ZAPpv1TH7O800mP8vyCJ8nIhWhSIgXlGzx6HeAoq50pHwRnr7+h8oPvrvE90GqU651HNLrhtggddzzUJcQ1Kg2/KQU7ShtcJCHh6UhOvhcsyiIeHvveKpSjguVBPf7pgBeLyeoPDfr53AVfKaX7nTqI96VBYO6NYYNTf25ATOw978gfTPdHh5S3FeDU6RTqXX2iniAvtJs1ywbcJE5R1eCMYw48NBAhSoig0ughy9SirWxAKLw31Mwxfu1qsJTRVG1AwTYUAPbC4xUbD/C+ke3EZzAos6hu6VKd6+8cTCjgtKZDlR0PltlyCUQfwb8U/R/qnCJ9oEITGGGW3Ztvj6mazDHJoLj1WwJWAxC+11TReANjwIV+PBF0mq1wvD3bW+Et5XcZpW9STXMx8TIpvNa9BdUumXj6m5XiRd5qy/wqiouwGx48d0rA67Z8g4tGjjxJj2FL9jr8vYIDVbqQp0GB993G7hhPzap0qh9zMVlf7fjcNnCBgAuWjoDoU+3Zy1A6A1harihMaTP+a8qxR9TKKmVdoV0EW20Yllmw1VLy/hoj15f/FIAuD1LYdZ4L2xUWSMVAVuVbd7aX/lCTQkQaCsrX8AqDZJv0/B1eokcOhKIR3wVbaAem3hlE/OQV2eCt7jUuExtdd3r0T12F4Bp7KwW3Wp3mqrZoVa3VvWtRPpOlppyebYB1irOjX3KDyO5VfQZBbs4jFBsgvRW3br6Wtyk1A1af8AZ1GEPKOMwHpAp14vgMKF083iFgP38niAlijpYZENZcCikU43LglgH/ahESkI3Bo8TQ4Wj
#|MXl+g8c4dKIPu8TBRS5ep8/bgvgCOBW2YqPyC3M1a5+da1iuwctlXaS4VbftnWJP2ILsho46vVOkjI5h6LebhtSqR/ZI6sPlEj5oBPoBM3VQs/6AF6CBlvLhJbz9VEMxmPxTG/43FKvfb0jnitBHmJfWK/yhg23lZbY6qBAjbv4VXrIAacTugUhT6LSspiIhPD7fkZB86sQ0DJQeRu397f/+V8/uEEnnf7E/dUY4gJfaeIqlrZH/49UV8B4/UjAt76//8URrtXRWkc60hpoO69ZdupcVD1Rh8ZLAnAQGG+3Jm4IfWI/C+ZEG6pHyVPtuXGMqYmreDtRWow9PGUPPdca5C9TPlu9XGf9Yagm3YcOf5B9DPYA9WEynhQtByuq2fwz4+cKABB9lPORDezuS278D/3f5+Kp11fP3FP0RpLDpZgs14k4jbrWOX9xy7IxqWYykdzvyJ0A/msV1BsxjgPnY/Mbt0anc/NJ3jkNYAp3O+jOr7f9e8r9UdrnirDhinyEvQA8pyHDlgx2GuELaUd9rUCeskn7rqxvyQYu1lpcZJ7MxWRuQG0bjNqICKqpZP+XEjkKvaTybFnb0qEWZNzRTtg8sxQ/xe83GDSuuCKqTsge8UxQ4Ns3Hs3iCvLw4rXIXmo27RaHDYVGGajDWleD9wqKZdSkAMohwlurGDXWMRCXdF3u7dGfamRgdhhaUqIyBlAKtOEI+sOzlc4glDy0KsUdqQCvNlaipKF+UmTt14SjQ6UqUfQ5jETxLwyPNZiJjB8UAFU3uDZJljWaOH42WixQAIMIoRdhZetqT+E5vyehtbkzb+TxwI2jdGdR3aaAEGGDoVBneB5FwMGQ4p7bikvT7cfCwXs3p46PjQwMrDag/CUyrEfcTulvaBaHjW47Wp3e87JVgyLudARL8NhCqcLrLm02xN75QyX9VBc1UPlGoyij7yuI+xTbVTU7HL7nM8qKG3o69hDkXOZ8WXX6+WRiHZWpzf9QnQyTMWrtda0ylBFQWptJlBK3GRouD
#|mEZid7/wRqNxfGZ/ke51PWaUkehqFF4JXjoAw0Ka+KiPZvvhm7JXZz1ArYSHlCpvwXkJP+gMYAtKOYcZ31bZGh3CJRmhNuKW/UjqDFMONXddmMorVCa+MuHy6FHHDYMhM4y1IhSVmOdhj9PWXj+ND2pInw0a74yHo4ZbwY4BVWg4nC+Pdhzl9yqFE1cpjMgArhMYVQ84TWOa3y+uUN+xHVbSCnmerds3ujgKoHCDsgPqnALL47BkVpbB+MYYXWfvUzYDzDmgQgcFakmjbs9RUDsH/GLiEh1CGN2EateBC1tMKraHyuSf9myqU7GXIaBMwlUgPOVa5JJVCdyvKKqlOa2Eppfr1lnxBg13qVapPbfmSktqAc2xoKJPjtRWho+RZU9xFfaWral0QUlFQ6AjRfITuEEB6OwmRtCwZZi/FVE+tUZL94D2G3gq1hm9kSrTNGhMjGYdElJwNx4DdGafUs4ZyROKHh6V2yDfbebdoPzr7eOQ7yEzGPZlZTALTlqUd9nHPNgsJSYEaqo3y7Je3DH6DJ+0jCvBZDqbQEOW1rsU9FxS7oqT3iK79dTFgdB4VZY1NUKdfDGbaCcrUbBvltrRwiRkq4tMTsMjMy39KnkEqnjjMx1qXPIvRiAVwxJiXj1YAR16XLkEUltqAMreazKYLMmmJ6+Jqm1uFnxxzSkib1VDG8k1ImWcTjZ1aUuWqdXPyH+rDn16Hsiz1cke/GTI2GHzuGU1aIzA+2623BSl73ri3O7rqcrVUVlo976eg60GMy+dRQ7lpj0836ze1MSesWqakQx1FRTIx/BuBmR7+cs0vwseCD0HPnrVA5PBV4koaQkcUzi/cg+ce5PeSxhjUR/YXSsgqcYm0wJpWKUt+8CrrIPUxdhaNWGDrBwIP1POQ2Yk32SXPkXostIUvrw8szN04gWh2ON0IT/dLCScIR4fnDeRFX2cOfn3kaQMR3JVOIlVKd9iTBkNVAis5ezs5Wx6Vs7JoDJB57DJZtB2hOwukS3J1byEo8yjOIvi
#|ESPOL7IDiSGaYNZw6A7a1/3Bb6yFPi4U0JTzVCtGWyI2WtwUdYyuW3bm57nqGg9MTgJMsIDeML01C32YZvYjh0hFgwK8kbit9QOSBMe5GRY79cj8Yof3z8bjfAXFSvnXPU62Tky6ynwumcc9Y4ivDoAXltZ8ucK15jlJ8nKVGJOapZTQTpYY6Cnn8eN2826nxfQSOOs7O085d/nyaDkz/a7OkOMmLx6uSctbqIU0Fy08QQ4Yn7DwOETBQfPS+wq2FlDbzTXNAAeLcZQ5YQcnJKZYtlwDd4yaKXlNGKkGM2JuvL/k6yVLO5Sg3ECBy822urUPtHOpMQzQCxBawaEA4EBSR02gNxWmmy1c3L9en5mUI3M4syYH0NgVVII1myLe5ZSYmnymKAI/tv/+1VvcsgVLLA5WLFT2dZWpHZOP0/z13U6PkCL2fkQ2RTASV8mDR+1BpjKUqNwj4pRG3mYbtWjwGwkKNIlXi9TqZfbCvQJeCrBg4l1Dn3eUM1rLLdgg1NkCEmuPHUwm/YFQK0f7E6ZDofZA8IGhYQAJwBXkpmZMpRZLGEo2Ud5oKCVAiffoD/VwQDT23cHAO2/FraQbeS34X5y0LyKPv33P3+RTEvf0l9f4pZ83Wz2p1Wqd4MfVsqAGk5jrqJfSUote9uTla9V1Wxrp0BdWGLwtqB1oH1pK2i38cgnr9zr/yNXaqhaPapbf4ft2FzuIPPhLVTCoSrF5N95QJarRpgqTm81WXp/0qEoCNR6Vz5HK2UhHg6QBQYr7zQLz2RWBvMrl0QJsyGmEMFNhRAaGC2jBPJ23Li5Ch2OUO4COjrNIJYmv4ogj1gu1IlQAtSIcPfxB5B+Qtxrsr4EacxCSx9vAGlR0s6DsO2J1lit+y83AOPRFiFIFOty1lPsb9pD/Cv/Os3u6pSk9vJGc69FmOYP1gBFM7vLZ7G0B71oRWm5+glEm3A0+vkf1PHvJ0/GMleiJPTb497jgv6z2wu4Wyw0lbs4mW9rYmXVhEo+T2IfxLQpUtvuR
#|ESssezq7BWKY7bL4TO5tPy3v0lakchXBAUFOe1fow4cJQOFIws+AvvCHaCAxAOjOl282M+2qLB0RhP+AVCwt5c8qYl4ibYpF8iG5dO0E4Kw/FX2HqOw77eP+8aBGu+mquGXAgEdqOhESVIZ3NNlEl3BUkc3cTqCAqXpF4GsNyxpVNp+r5hpY+AU19wKaK5ngkbmFDigf8Rm8PjykkmfqdpenQ+bo4WHWdKxT08JLr2naeFlqY7owbTRLjSiNvhgjnCwIuJUCNXuO6GkZd4sY91Tagh8SX6GINerCb4W3VpjHIkYETf3XdP4JNzCJ/SGikEYgRp9hBWOcsWWTW0TNwA2os9ewwQpnE4YIn9CQ0FQh25WKUKmvz9Keq6xupD1XLz3ZpEDEYUunCll5I6abWEjlkeWygbK21l6zTyUK88WmabbJWbvdCh8Y6kMFq/d6AxsdKVUhwBWxIkKNhk4I6/SlI6XudkVVfe5mPH26gL41sl5byzu0vkMTJrHIeh2+BFjIERQ+4BrL0j5adcjRz+5ES++AG1AfD0jcRE36+foFzHg1f9EfOjWoXWtDw2NE5b/H7aw3swSVDd3KODDeubSdqFZTitZWeXxiymcYEh5p/G6n39OQ8YsQelhja6eATJhT0JQSxleBpL6PRmSSGdqtECqpAmewPnLAYFhueElRudVn32r7kdsGGDQECGo7N+FdBFBHRgHpl/5lwUIjxHKdQvEmzbT8WRaSmSemh015fP2CgdO0TpTwaLJpbGLNh7wAfkccyaCLo17UTLQnGV/aFbph1l+9iqSb70tEvbykQsowrKeFCLqVJqOCW0uB0D4LnenTQyMNkjjpvOAeGD4hwPAoiFv9XmMTK97tiFz8LGrxnKuIf6BBo5cAjpB+pq0SQcJAeqnsD+jDDITdCO7WGa4uPTSocFhLnczeN7u8mVIFqzwhnLAEZykSLg1OxSgQkhqXGjjBOZzouXU2YxngvnTn6niRU5xPeVz4UFzyBQzmSQ1RJxXkOQMfBiSx
#|kpPZOUQwqQD6vc4Vqdenij5h5zFHAOfrTLOZIYgO6TVwURXUZACKTNDri/BRgBSBj1dxtxeM7A4tJorA+VjfDIqW1AovdUsfH/+EMicKn8gOUq5IkYRif19byMtCW8Kw4z78uNAMWTSPWYtQ4BElbK979jgQAA7vA7X3hbxeTRsaH3c7+7U+2PadYZaR6SotUSYppdob7uM5VGnhcGqHNaKNNWfQh4N5uSfmCub81/HjxK+aTXqibU2S1e5NTlphE/4ZlMdpDoT65vRh49S0U5ZLHM+8ALElfYjjuFDSEj3IWj1GuJ0HtKf5ulMzaYfROJ8i+IBqD1RJxQxpgWrf6sMOMzgSqU2GafSQ+xlYZBBbDM/Scg9NYMcSMfNb4oLmcXlOJgsO7X2KuZHyrqFoBDX4o7cVe10p4vtoh3uS5oaSzV1rLKw7ZUZuFeCL5ExqnPQc2jpnLe47P/L/Hm+Z4MS8I3IpwyycfJbhx6n5iOka/vofRWhKvMYSEykBn3QL1APyU6p9eA0f//rvVBe3gGqbPwR//XfdMvJeql3uUdWkVtUxBl/5phm/8IK51Bc2EL6/BukUnyiRBY8a+ApdcQ10nSZ1RDWpdc0LQKlv11ORAOglJWzBRgQJsAMEjGAif352YWdyJdUCp2IH/NlQPlRaA8s2R4nv8OsowNsVrIniu4OsaA9H/IOwFXgrtcX4ORz4cpRMlAmFsrR9LoCOyaPDqUJVHh0OtgkjqSbR0YlxOGNOttgeeMozF0MM0SR8HdkJH00YJ0nVopNulMMnbr4lpxjx8eJT0gASxoOws3O+oholdGUyna4RIxpJtgDKY4BRobA8rsfFeXIhWRzR8d28bqvXtrsUfap4p5dNF452iO2mkU6EnLr34iK6BJhq55XoClYk1aUPD6tkAd85t+jKjFqa2KbIYpvu8QkypUil/P2Cwo+kX5Zwrc4HyFhntYv28+eWa5LpGq3Ndqfk0EWgCEstlVw76/yoVVjXn1hBD7gFv7QFUczBJp+HbU03
#|N5hVcblLpIvr0T+3Er2bzBb7CuOXUuHNdLVv5GK/1iYGr5rNHlNsvybbDeu54bWyWc1j738up4uyESjWIMCCXymzox4sAWc1XVS/8EroTKC7HWKRgWe+ejtdYLbYUlvw4d3MfV/bklIIPC+7PJPlmPlSt2nmMq1mcZfUjE/5N2xuVmYPsbMgXTLFn0Xphqn6TOpJPUkxl1aN5+hQhVre58+pjMZWcx/aXePnehzWzQ/xRdswh3yzgsUtK2lG/gegG85N67/9y/8L5bDXkbi1Gc2MuCrxnfk1bWnUug543iP/tdHhZGRXRAMFfdbzFs/vGWYrgG1r0yCgiooSGcCVU30jbTRHmtBda82oZQ0u0YD7e0sgT+Z8DejzPoooXB7GN8Hb4njHGpBCL0+2Ws22ZbQiA6AcnOVhwB6mhkrInxMZLYjVLa80e51BRYTXyP9jNqX1QwFI1QOQU6sj/xUOiHY27Vk8JHgv46LIZLjUFLkaJUQVQBfQy1bTBiwYyy2fStzHkf9eOvYIANSTbZDES3tbJC26HHWMFlbtMhlboSezDU4VuXuZ7ci9o64RareD08go+mEmC3pi8yhMBE2RNaRuk33KlbtGTFyC7W+1RuqYGu++Kirg2yO88TJBA/gOvZV3d1lBfoC7xZJtirvNcunNpqieOprGCPqAxdZwxH8Hvm/fIQOpRk98t9NuC7udjAgnW78tybRn7K1IttRWVbSeJinJHQN11R7AqAQQ5cOSbbyJxWCqeoF2Pivd3R75X/FJkVmd2dCWcdwUhsgoyBcG9LR5ZjlGLtGuPggR9Q1+T8flrWAXsJ1VVAP0Dui33AzWbkGalip/EVUh0ECHja3XwuUaNRsmVlmXEZvO09qwqMJRTjEi0XQOkr7NHowoXsNAVzQVUBexyGdpJe7DyP/5/VcAvT9Om99O/fLNwrouZMT+QG0p9QbKEMmvBJAYwT8UQ20gw2i4oTS1CfrgzFjL7ZiaCGTJXWUC7FLAWwSEyhtP3D8W+35xtTRBOXVk
#|3LuFCStdHmKousC6JewgUPAwitwrFTTjsYrp0XJE35qIGgp02nHCchMAsoIx5wVkvsEQj/MTFgbxiCuvS8IECzdSJpHlGgmmcVaw+KxJPvtuurD3ClQsnWjVZrNbcleY5HO8zU6PxN5hTw6Kw8bA7R4U0XrjRNS+wnt4KdqJUZsR4w+VgB6/KMGIgqbIZytwihVzZKgjkQx1LJahFYtlaMViMSG5xtlKO4RhwARjezZlSGp9L/d0SQbTb+W5iWmb7vfWAPHMqSHP3DcJb6r64zM70QUqyUUMs/LF4NFP0Vv0sU2QIrMvR6cphhKahty7K7FYBL66obBKf5Sva0zSKcGTf+sPrEhCei/Lgde2+JdWDTPwVVm9brqKuTZAbBqzLaGRobmB0LqGX3+7CB8ZXZBBN2c3PqlDvY73UjCuiTer5rDHQVjLPVLBvldUuqeBbj0ZcpbeHbpKkVgR++5i09DUPmTSNHcDlBeVIY58Bo8vRz5VcHaozH3kfyOOSDR+5NKMzpOkYrZ2Ad8HZz6M86//n99QNjm6n1utwRpRPOApTtqAgi+d8yAv9OFLtzVdsnE13yiDSmiID4rT42WN0Fy6k+l4Fuu7mejXqy9nSuN8PdPrt7xeEhp+YL2a1w4ItQ+alN5QwNBqIVKilkqtMnRslgD0NUIX8ll+ZDFFuoFxUaao8bhQF6X/9i//5g+413ERdXAqv2hirfTflfpaMV5tRX2i69J45VqNgnmy6lC0WprT9cmKMmmslJb3ULqma/MxaoV2a8Ds1nWNaR/e1kGCPyAsjuBY5Hd3SxAZ+eW8cDiEt2X41sgY1LhlWsOzyW2J8xibM9FsBE0J9RsV/MVUs7t/kF0zUJtGO/iwDDMz7zB82b69+Hhu9XgxrPRIbIaqDfXyNepUkQcHOgncASaPbmi7eoNuX5OQhm/FAk4gKNMo7bFSvVCo7mPrm+zK+iLYhr3frJib0SXYNswDECmwxgUDWUq6U4HqWtJ213fCrXyxKiJWfL5kR+WW3t9A
#|V+vS5n+uE5Z8pqAUG5o8lk+41UuIKFsCsu5chO5VtYqHOYds/7DGKJ6FK0ssr67w6Dc3Z+wodWVegO65GL7JOWND5+izR+FwCebUcgNtvLb8SfnWhJSykm6gjOvX3+HgsyMigs1mGbzOgcYSTf0iRUAitd8jTc4iTaqi0pLp2x/OaJEQ1G95FSK2sgb2PYo9N8/cZVLB0eC0Wd4V+/InoRW+yUVEC9sgpbi8UlcvglU01UHjkVnG2o3py1RzxOV4ZLzM0iZg3Hnr4qW8yzZBMwnhRejggifB/dgFgRWGnM/UsN3aPUy/imgKlvJjfLMBpEyd/kflnpu9looAxF5l5eHSIxTEYXOLMlgOqsXI6NxtsRaCAnUGIHKuNxHeD+HdYIshnHqMSrg5SCk5pvPB5CHlYGv4tNs9vytlphVuHQNqmiSl7UgCc7G89m56n89+wiK7XaITEFJf1BzQHut0olcvqMVwt+Ni3L1bjt9JQXXz3jS6r8mh3eLe9txDYby5F9jAFqPddL8J/LbcroOvyLN90BGBqYkIA1vpX9AtlKILkpTvEj/eWaB3M/amz3H5Dg8rl3ns8yhib1wbw0Yx4A3whKWMutjYKBl0+pJLlzpu9iiHLn3rDJKeyp7L42kG8qHd1562MGkyiiyLUXvQcwnaimIm0FhC8/YW36LT3eh8dd65uBjAn+QiWp230XMb4xjAkpI/TyiN643Gz1ZKSAxAwKTYKomEUIpaENymt+mZnVD2qN28fWFlvA2PgvaLSrX7dJOecRJddmLahC+spLrhEW5ea8ExUPLrDN2WLnh58QSi/cQGPtw3CEUnKoTmVXRwJOZ6DIuDJvC/z+1g/gjBw0NdM7SInfNeR1+BsWBclPcY9ST1fzfJrvr52B+q94SBlD51G5jakZkqvG+aD027lPbFcYfqHDPIzekaxBnpJ98JHIPjWWKNpL26935AE/QyArK7KJpFvp5e8ZCx7Vez6cdF6kuIlWd1s+z1j9snJ1yFMyjq+R/nPR1Bp4Sd
#|503BtFbEPy4qYEQeIriNKDN6L8IwYI0uL/hl/nG6eAeIGPAz2nQ+LBVob0ODFvCWxm695jEGTuA1lWDuz2lr+OeXaW/450YjLIUluk/ZS7mJjoEv/hwOnXH+Gdj9//2vfuPPDR+9D35Y3vnR6r4B7xPMbym7vJGcOP2S1DPGHDhlCyjsXV8FgVeStf82z4qbtQYpm2qucpARK5pmaoB8zVRl8eZgtxi/HJG9unineSe/9J+Cdwug2qoHdqsG2I6nH56lgA+zaAI7OZ9oDwVnO/O3URIfD9pxp4Jh8tn/3Wm73x6jQ+3vWq2T8emxIKNFKqToeS/qAjW8sOJSUAxC43tVnm4Jd216ayWDWZ3DVC5SRVQfTKM6W+xjFZuQSQqj1TbdMkWRQbYG3JwivKoPbFPFicSq5KN7dtIKrSVZ3UN7EsDXWhZ5bXnIpthCmSi4W4Nu2C+mqP6iKI4PdahgUwIb+Nl6rJEBa+sZRZ24B5u+/YIOknffm2YCidluk3BCE8TlDl4SUklyrLdtnTfGVgcbRu2BmTNWkGbrT34ozVhClLqWaxUdL1eYHWbIN+tX+sIv5yHS7dsprpezbB1k0drm+zbX+SZLMzXXo+TETol8nnRajTV/LIB9o9JhBG+b8na8LOTthTNBuoXNwp7Kd1zcfkx9lUF3fI8pdFsH3ngrPzCnbtLXSXWvWlcnVxmmtn2qxmnf5NL93aST9/PTcjbdpK3a5GS7R2e+nbEzA4Kavez04d9GmrScI/n8PtpepApuicZ2mEnDmgqbbjbT8acDGqXfoGR1OE6/Qf5Xa0pOl/2+0wJS0QdSgYm81UgQndwW0XoD6Hmwf85WUmNR/TVPWx6UwP9CCybt1uXl5XFd8mEbPvXphmV81bGhJwWma4bBmAVrt7v9/qm9YAIXEj8PqOKnxfJSVrrUOp4MqgY5mh14au4w9dPeAcVYawKncL2E+nNggDB14IdXP/3hmw8vj/DjGTeC/cgZkk9gdEDemhjOOz3otJ1Gk87Jnlal
#|vc+MDzuay3nnNtw//oKG2VxK56qxnEFvNZZRs49UMm++c0A7f1koIUClSQM+X4K5Gm8ngUd9IMusrBVV0yoVV6a6V8QQiA7SjhrMrQxKyg8z7vU41WT1xWlfq1XX44p2W1AST5xsvc62fhRAsRfZEc6Lc7Svx2VHlumE73BGa/JnOT/3EeP8KItO++jxyYiLApIVExHBdXxycbF/63OTFI4BNSfuQMf3fnS/7xsMexvaubBlBCq+It1Tn84wRqEbq9/2Exz5cp0dIMucf9m2mM1UoGzvoRwq3sqKxbZdQbrP5UyS/NqmwnVWPFGhKvmnVl2gAF8hTYFTjPNW/KTVajX5k9YxsdRrlteP2m4upTUIRiv4l+VRTjyv7lQ52ZSStjWo0l5xlADoMM/y5CZbtLF6E+q/gLPwSPEAKgaRCQtiza6UeqzmA2Wb0uvE8TF4NCoFomlewngsyeQMwCEXUJX8pyayelmXasKp6XA8RjUgse/2UA65F1wyDKuvj3wJ37rsma++y2cT1n4HfD9IZ2bXw7C8/UqhiKxrGsbRtYJI1lUkqc9HinUhqby4ktCMagK2fDu9zydBJ+SAKrbJWxqcKYP3XogJZOzyjxoNbMdKN3iRA6BmoqLAGH/LJ4rr0mI2t5NlVo3sPB+7vMSirxatbajahNs0N3Q1m67qAsu4TTSDyjvrbJKwNu6sTNgYdGz9b0N8bUeJKKrj3mEp1K7o4dmOErEfq9ad2/NXfVEUTomOVAHzAztfkDKdPAcbjb1xc1T9au6C6QIGPZ1w6ggm8qVsDJxzHBArfOIbhUbjsegAXe7AvxT0bIEXv8nKxpVbX+nD4/DLLgGwMYqcT53VAVrBPZGnaijt0kNaW0HGZ/egrqCpKJcaRejuWvQg3x9D5d70YPvLVNfqmYqQZNxhy5GOnOCLXwwE676CdamBReHK9Yrhl+CVGqrjNOtGn6q4nNiT/xzCindU3aawbvNx9BYd7Mn7w6sPH7zbhGKtFLn388/fvy4ib7lCVw0O
#|WLPKMJ2gRHP15tlmfA3/ThfxaquCrVyiyWVN+Y787mknO+2NT5pZftxrdk+ybvPy8uoEWMjsdDLunHTHl1c6MxdU/Ole1zn90jofTJ3sS+v8uCrSc74JGklgPOt4sUiUS2wiA7uIkfTCavQtZfs6N7FLdOW6pu2amOkrPacoINqRJTIXvSPtD2NX+oWReI9dkikN2SHZ5GjZKMlmyZ4L8EPcFYx9ku9fGW8L7NUoEWb5t+tsnhfqui2F/8m9dqt5ud3k3t0aBHoy3nPYz4jcYyPtKM9hlNApjwKbXOfZenOZZ5vYxNJdpbxCIINN8vsfzTVSHZB09bIVbq7XyzvvG5xV4P+8AKHibqGj0hKmx7a7syJ8lSuyIwwahtpY8UgKwpiDJAWlK47myqxJwsqmMXw5EiJ2dtw/ccfGUaCUDtUjb2lcHHd4wPWSSY/aMuaS4KQhLxWRPEr64cC+k7QEThzn8DNwtSevUC4Lkv4LajCMbunTa2CiKUIdFo4vb66uJLboLYocWLHTDlrRnHwZ5fixP3Xhk7ombRRqlQu+5l61XfkEKmdXwHDbDX9Pn5I2fBPHO9OuzhpVe/nV7uHb2TLTXRBLaHWhPlInfPf/6S7MVeRK47C1TGVVV6EDARWjl8uLiNX1oq+jFaHLXcEDL+GA1uYxCv6XZS8XDS+R1/JytpWSiz9TX+fzeDo5bPd6EeyuaURNXlSL8dhuLkleD6Yvkn6E/zQAiaKuGzyGaymD+qOz5cmzJ0CXhgh3eaFFCnqCkzA1Cc09DkU4UPvqda721YR+cR0zqCQMH4dua8BcJBhDlUsy1F72e/rVeXJxliqKK9/NxzZ/RKKqNg1f6HApRn6/Yo9m4+W8zlcYvk35TWa4u+A1Zqtkz3/2GMIj19m95V1Gw+ZtFskD/Pvj1RUsifXiDQ/O8reYZR+LlGfRuYgW8rPfvcC8u2m/10haL1Qg28VZ0t7tMD67DSaX9ny/GKvo0GaWG8q1ullvnTnASq2zFLtJU7vB0cMjX/Ze
#|ZesiD750VTFPcKhzyWLb7LfL2E7ZRmlPKi6shg879+fZPZ5olgc0PrJDGPwShzGKpYpmWRAGrIaFF8WurZumVqSxOI6t4hJ1yw6tBQWoekQxyRS+nSsUvIhMjC/Bt3OFgRd89Z0ClQW0rGdnnbCZ2OG6nj/nL4dJqK/V63dtjI2hbs3rt93QimF2iyocTaGJPJlgZvbHE/mowpvZ34A68kdJVPur+7Wv2sU4AecXaqM+twC32wXPzQKj97V4zuOf0MXHn3IVU3PDEfqsWPLmVhehjeZwjH8R3vguU0y5UIxjVgS73WpMX3QNvYZpMS5U0qRh3XBEf0xytdA2RUxh0w2nLwGbh1PLFiGeTxwHxQbYVOBF7+CQS/rBtNGte9mveykrdREO3cwFRZkg/wDM1dWUU+MyXSZp0FJIr1Jao5W5nUyC+W53iTpM+liRDkXbgC0pUVVnzxNuo3w2cUYUoXXyYGideWHROiT0TORX0ItWLiEnaU9LQt8hW+EVN5h4Ge+KAo3HvMbC4WHI/fXWxodpeoleK0A68dK5jrCmDpEuzF9xau0WSMmL3W56luK/NJ4F3USDlUheLg4PVVH4BGcwvj88XFA5Zq9ClWvGxnFDaEVY4iQfDuorA29spYCe0hn6IG2ni+GKwhWXAb54kRyHYhjmEnzQG9LbCfGMPzYtNxo8MTQEhyvMuzAFvHWPddWUaqRFbTQUBJodoeaPY5T5MK8qNJShQ08p9SpKcSogT14UGGjZICV2hWezTUYkda/iHt4BpzQtMDsquXlWgOoEBfVD+/QkuSS1JBTpf8hiinjtFhSAd7XO8/kKbw8XAISbQkdnlcugTpkFRTRl6SXmxl6JpEN3EjMT23V+Q9y8HLqVnAdyb5MEbWoAm7M36kgtj44DoGP73SnYBHhPZjm7zSMGUokkqt7TAJcUg2bpAhzzyeoOkFkEk9BNlkbeb5iEYHmzCXSUFU5KYDfgxNjBo36N8fZp6fDnUOKS0XBpPMqVZejEqaH20wcgBwNZ
#|NcXeIuIOWhFDZVCQHoOmFxRhhBg4wEh25q2KthlKD85gdXwX5nutWWEKBzVd1Jaoj4TjgoR8sYeYRE/firV3tsZSREwV/EbNh66LpWkzGXXRr1S9LoujyQl8TExAQxo/oUqRWr9jDHIcZMV2MQ6s5TVMFO0GZKN4W7jhlcwZsNt9EToYxFnf8wjocEaf/p8E9cPsLpvyFt9fKKDRWCG+CD/21SyVlgBHYcw0yF6isEZuIS2rXhImc0BqCkzGt4eeqIjSXxtSvc51BAjtLs2Aqz1IVaJ03iQcj0Tf73M2FRWgu7sm1we9Yz9cycJRUjd/zDYbDBmSr+1x+xFVXC7eYHga3dDmflTfCrrHAt7la3gzHdMhzbKraem12qpPEyc8fe1B4/hiMzRUSNJiPTyqpiRe6IfschRrrbWd4Zh8FWc532CtZgshjel7vrgf8O3YobpgwKvLGQJwZxjPMWzaoEIoiisKKT2FQ3rNdPsyV5GrLzmedSWCuEo4AIcIKlaN1ornnzImL7Lb6UeKdH2pKYJgq4SqeeDISsBTPxSsLIWfRnN68XjxaJ1seNU2Pfrn96/eNs9bzdNXzW8vHrqPf6eu2wvssVQ4sh4GBs3tu9N4Bj9wsQiLRUxRBubkZWot4XRUxl5GAeKTH+VEhUXk0xQdAnKKU0zJk358b+cw4zjwmDUJXgLHn11yEP9sPJ5OAC8xYji3twbY3+E5SdEZoKBfqCjrvGn4vqIViRw5Q7w/VXh/zC+9NxRGX3LUMxzgFDk0y0FXWRynAsKsSWqfrjL/9KyEr6l8cPJZWaGIeOnrGlK0tzQQhRMBRwHCfLhNv6EHHj1Mr16p5gcoGDxGWM+05+mT9flz/BK65Brf6JTAOE1NSBUJ5ZOOmyDJIyQ2nODozbMt7oibhQn+giw5B+YnnUgsBNkkmNdFSzpQXE8W8zB0+4wQy7pUPl1o1ghW3UqoZdE1NmLU0PTqNXXc8Sq1nkPPKRA+pj3gXBGuotiifCwDYeq2vZKWIvb4avgU
#|UbICEPB1M+oHN17Dx5tf7JzIi161L/4mgm9OkzI7Uws36+6+xc6w9osXa4XZ6AlqQOj5yjAAK0p6KsyppBiidv4AQ6WW6whwpcxDmXRax8iwKtcxDGST2YeNOWmeVZib8IEfR9IuJeTEHyE3555Ucog/lno1ZF0qfcSUxlO8uSXUOjCE22ba1vdWPRpvvvnaOXkDMnnZdTZfVOfDfe1sbZZNWqvBqN9y+Hs2a0a+viDI2DuiCD47ks8yPZoxQF6JzKb11/p+K6cg2IkKhCAU9QKcVuNrvLeZb8gNyKMoQPDXoKjIeEbQlVnUbqCb2QRD2ugoYXt2D9X2mMAZaiXhh4oYiEIe29IqStRomqW4J9TCz++/oqQdcpsfzb2zfA3nY34/5euk2kDjLVG9WFxPV7Jzs3HOqULGy1lc3pgIdsq/RQvn2duSNLxpReOrrhix0keCNyB9eLAisLOGEOeN/kOeey3igbAumiwX+WNqM/8wFthg+McJtYsFQytVryd9N1IZpFJCc7sPxQbKzvnINJnXc7r3px55mAG8SbkxbW70/y/MHHaW2sGQNeuUq9IcL7UVQQNhvAF6EFinr4DGKQoFG4l7QiOQcics5f/w0VNGvP9NKGYY+rywgrQjcYQXqaWY56aopyTUbHflJoHL0FNqSWgIk0tq5h6eK/GxKYkXTUaUZyihtkIHBSQ0s6c2jpVwwUEGK2QFYnX5zGYHbGAwFpRK5sGlEIQexJEhk2IRBrcPPpdw12nc1j7/vL3K55Nbdoz3n2Y/UYdEk4wTnSU1q94MubNf63u6UOumuEzVmYS/SUR0uQaMd2RxDQgaVzb92Wx/BbB5vrgpC6lDN0Gysjsvr9yVZ28VSoFoaTpwsysLWXkAvrbn2NCRTYIYWd3JXNCVAp0zBct9yIpPit+zPomewzCqD4+G06GPNahQGgaKBvpI0GOolQ5p7W36R2EZyvIc3nSDU0ZgxnWGetzUHTYWPFxmN5Of0DKUJD3YKhHvlPfTv+SDbuu0b0t3
#|LJBh3YjBNqB28Ddy0rhHGdQgkfG8uQD+VgX+SO+hgBbTdJrwvdKdoKmVNqYOIfGeOSAssbnOkqXuyYEFNfLa0frcE4ui7CHBE6bbPqIdL/visqxG9kp6ZCgy/NyeLKuTS/iNcEQWgMUjheG/WePKhDNFyllStzrMT436FA4u0loapWf4pcpUQ6YdXWqtNtNS20QWCL6iPHBlhSbqLpOuq4BUw0VTgxlr9CBqWTyLzszxEZF+yNLO2v2TbtaRobWZo9YNB87ERtkVRzCiQUf1f1ZPyva91nD6kkwfEl922kg77dB7qCg+BbF2u+cORK6zwl69it60TNHW/CdwzS3TaNqAbl32AF/ZYwuV9DMjK88etWgtwC39aIn23QEv/8ROyy6RDOLivMJfX+uNDASkFtWoQkz/QhGtyDb8oQ4ZJsT1KsdR+0fZaupHD/N8c72cDPx3P77/4EfXRPeKwYMv912aH7YrvHOBAThFBDn6c7Fc+I8RcfYDf7FsFkCpc1/p39EFZrAHgSJOyTjgQfODrc6AUcbLTyXHFh42fqLQAsrQIIXMVxyXXGIVZuahjhw41jOHAqPbAR2vSKa+WS3H143G0IQMws/DcjQVCbdG/AXFSLPDzTk5Qm13UrJNWDHsnqk4GxS6zgloN6PMCuZuQGoFojaabidQyyqDpigytZ032pLtKkiJOpqALSMR+5qmcPpbaDmdpI3GtChu8kl0mX/MFjWZztBH9hWnCid32ShHEKYamFbEbkaH9AEvK3GvfLMlWmWLfDZoR+wYJ55q5M02MNFFtNOFusOkXoxGzQS9SHgKj/X7QExfxXQ+0JFkI9yVA2trRnDYDcyZGKFG0FhaH881VlwMq/kfFEq6m9zBcii22xF80LytILTbTScvgbfMAYMmTsjxw0OTUIVjgtt0T1VJpxPdC3fCQb8MeYUPJQ/C3a6ceYU1iebYclqy7zpLkCB2iK8txTEy9S6wy6giFY9qe2KPzyqDJqvd4SFhGDwbpAsrwR1VwEnuNqpg
#|bJMwmSlGjRT1f255yJ4tgVS9bIy+tLN88pECyHk6We9Xb74xEZN/wNS1rLD3Mo+4cNWUmMS1a69H+wXeSM5PdgxWylf2A0bJjwzvsZptNQiq4akcVQx8i7T2ZLeztMG0rp/zvFCEe1jJnoL3AimzewmWh4d6bM8lbNvhobQVWCEgd7tz25PccgJnv/CLeLoYz24meSHohB4m/5ms8aFZxQWq680CTigYJBu3FrRil5Q4eba8YyMXbrmCo7RM2PCSe8vZhBc0rmI7IxMTR+QK+OagEsN1oK9qHF9bIshIm8XOlqWAvEjyfBX5eaPS2BI4m193RB9mKer8gas4Y89IWTjRAuh7D+Tn//BouQFXTx4WRZSwP1mObyiKIt/x3O3k/LMvx5VSMTjxiCseVjVHkDpSlbbAiLB0Copf9VDzEIoSpBYlCFUjTG3q9BsChfKhGn3K8xXR1WoAqsIgv157FWLQnnLwHB8PD60Lg18ycWkmtBkIBQQi1BaTYalSnusRhw4/syf9fAmczvxFVyKAdeisA13rtKqM2KLv1WE7H+tGp9KZ8aXFWU0WegmAB2P56qagSPyzvAJdYRxwoWrjclPMEmRlTKjd6raTaUo5TPuuLwZtstmnQie4VoHvv3n/rtPGbYl5WDeFWAZ5jy7yzd1y/UknAWd7bn0ScJPd3U6DjYmw4RTBtF8HRwce3uNFj9H0gIyl/2uWXcbXm/nsQIUA4JU9OHstBc29ppdHmd2ozqx9nc9WyMIfnP24ErMymjVxOpIbe7662bDOAnXv+mSJiICJbsNKa/3tcm0XwnQUP716/f2P2MDBJYZnmC7UdSmVNJ1S15NFm/JvEwCcKwq43qWVURNAfPlhuck58IGYQjCkweoMlu8pyOuEASYsANsQiPAXVpT96ZUknHNTDWBK+9JisWuEGsqBGeTHawCxinROR3kDZ8UWn5EVmcAAD0S8r0l3aBF7znHEvZRgBGdMBXs/6FGrOPyWs/ESz0JYRBsA2lsPGJjxtZhrjUvX
#|/tlC7/tmSzq0hj1F6LRmEg+1LgUSmG9avM/HN+tcgtnZDg3av2TkOpgMS8DAKMSaRoz8Py1v/vYv/4/OV1BCY8kn9Y7MV3byigh/onSGsZBpy7+8PEOvlH+E/6M892jWVsniLUdY8rHRtEChFknDBuPLHgQ0+kYtvp+ZtmGRbQ8FzFYfe7SfXTrBMeGLT8gPfQ0SxZxuoH0DTBJ7ozg7PmJahtm+sNR3Hz68e28PVA9tMr21B/f19RJdeWAL7tkMxXI2nRx4GHnGZLIBeKt8KQj30lbxK05ILv4wy1PSUBvg/SY8/XofkkqYUI1Cte2r1Hj7OpkvMWbcGjuiXJgG58qd6daPAMBnL6/XZwYJ5jeUiwFAWJ408I1kZ/1wDdPYuik5aK8LYiOZplOqTKLxGDyIWAljaDJR6j9jTiiHGbVINSphAOPeogU6qONn2XOUs1gMaM3rfFZ8lPBHJaOYPyhnOvJZKxFasYKNFdx5ciLFBKWEGJLLYVD2Twl1dge3A9O4xaKUFKtVL28KAl+2y4tK1ear3FArv03+EfYOHl/NZsYMW2Oyf0Lms5gsR1hWLzULarmmPBmb2Ch/S86H0qv2L6CoAQhvnBSQt28xAgoxuH4Ix9AmqHdwYmna8R2Iej1Ut0p4QmFr9QSUbCAGA1lZ2vmh/rVvZb8MPDVr7QLLHNT/59Zdgd2YdLFXrS03x+0XLKC9hMbaZ2ndf8Mqwr4e/FdXS5FYWTLzWBEayhvPte2hYBAOTX5Tk9V06FjkqHcnwMxNgZYPO/QV8NtF+l9Yx6EjcL5Gf88U29ztHGWKEat06yOr+c9ECqfjSzVvYfBTkhB5CBMTiQqtWbH0UKQBFvgG7QjMW96QrBGja1FJrzXFOyWb9TSfsB7lv8vOgeJvNoNZkH/LU1aOBxaJBqL5YK3NY+h4fz5oU1ytToc57Bo9CmnttXqk6mVmomixc5kfUW9VnUqoMWpo+hL0w7EJD1ztAcEPTaiWTTMiM1XVhJ9pEHbI9C+quavpphRQ
#|HetaIRTp23sQIa/KFg6uWmfncLYW34IHHhVaw3eRyTGcJK1B0kPD2bOXR8V4PV1tzuAXrjH+RXb27Nn/D3NA6x3TIQIA
