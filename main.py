import binascii
import gc
import json
import network
import os
import select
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
WIFI_ENABLED = True      # Set False for a USB-only bench session.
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


async def run(servo):
    server = usb_task = None
    try:
        console_poll = select.poll()
        console_poll.register(sys.stdin, select.POLLIN)
        usb_task = asyncio.create_task(serial_console(servo, console_poll, sys.stdin, sys.stdout))
    except (AttributeError, OSError, ValueError, TypeError):
        if not WIFI_ENABLED:
            raise ValueError("USB console could not be opened on this MicroPython build.")
        print("USB console unavailable on this build. Wi-Fi control is available.")
    if WIFI_ENABLED:
        async def client(reader, writer):
            await serve_client(servo, reader, writer)
        try:
            gc.collect()
            ap = start_wifi()
            ip = ap.ifconfig()[0]
            server = await asyncio.start_server(client, ip, 80, backlog=3)
            print("Wi-Fi:", AP_NAME, "| Password:", AP_PASSWORD, "| Open http://" + ip)
        except (OSError, RuntimeError) as exc:
            if usb_task is None:
                raise
            print("Wi-Fi startup failed. USB control is available.", exc)
    else:
        wlan(True).active(False)
        wlan(False).active(False)
        print("USB-only mode. Open servo_lab.html on your computer.")
    try:
        while True:
            # Time each interval from its actual start. An overrun yields to I/O
            # once and resumes sampling without a burst of catch-up PID updates.
            deadline = ticks_add(ticks_ms(), PERIOD_MS)
            servo.sample()
            await asyncio.sleep_ms(max(0, ticks_diff(deadline, ticks_ms())))
    finally:
        servo.driver.sleep()
        if server:
            server.close()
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


# SERVO-LAB-GZIP 54561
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
#|Nc8HpLmqpkS5ZQO9gZ4Yzv3ye66FmmWqUNXfpK8ZOJmJ9aOws+p1NcrtmvUqr3drNV9XSW6Jj0VFhan2NS9ZXtVowAvVmz3+DvSjrMgPwTxFFQkcq0M1UuaJflVpmWKyyStme1nsX320YcqacJJk6czy013rYVs00JTA47xG1BiaIslnJHowNZ7XyJ/NQS8zkyqqk3q1l+ZrKLme8sLwQBn00ZYCTHbbSvjAKS946Reb2/OBeZz8W925Wfa7/kyiBIDxBauMM9iGLFtKJR/55+2QhZxnK1EiIIoSe8tlLgwSqrRLVSVQsljcywgvi1GYJNcrfg+j1FJ+ZIl8efKRCMwu0JWHCu7R2SsRIiggs3lqjRDVBaQaf/qbnaqZSXNPwyvqyv2iT3ZkkNke3dr2Dab6YvQwu/cnVdcAfe2ERLGjBA0df5OVSDCssBG+losrrpHFoijy2jC5vlwPJ9+aeQ3pFZqyLVF1PH3BqU8OdVH5LcPxSmq5fnvNknuJYPVXq7iU7Ts43Z3UcnPb/ZXPDLrcP8hUjqt9PJk/N8vwvnD5tCaVRxDLpA/D+ZPI0uXfWCw5FYkh18XUfA91DenyiBGbR7YQBSdIHJevlPzIj4eQg4fEMhTLFohI9lossyZ/f9Nx+c7npi1WLXU9zKC6WnnvKV4t672VPyzjycWs++b0z1806VUTOOvlkFsh1/qohSGwGtGl9VbjqPtT4VlP5s7My11S2f7LR/Z7qKhx3a9fA7kiOeZa1M3DGh+vw7b57pNf7NG6mZK1YGax+lRUXI/XUdUnhfD+rXT+ImZMPAcjkHv9Tzm3n+3dohGGZYXaJpbr6BTm+eNBJpIqqMKdx4MSZ6tLNzcGeukM1oy6bG3kGkx6ePA/bQU08meFxdksxPEt9+r/rOaxItntjz8aj/s0yYz9KvuRKlWR+Ww0/n6vX/U8mduN7M1XAWgsr/VO+h1hmCuNL7dxPrd0V9mfdICoch5ReNC/1SHioT9EvTs1itBnivJ7FTqY/FCX4myJ
#|ym2KfBqJahDj1WzlOPh6eG6nG/yr3Mx5fVCYQ4WaaJRUPDzL3fj7mQcPAfTqmQ3E7frxfAbk6aSFYtRe7p1nibqpSdY3W6Kvx7ukNo+lXAM5/6oHeuvQeq3nGhOsr48UiuS2Tbjoax5QeiuDPbcug0puia51vHk5gSz2OH/Vln9+mihZHCly9+IwvOxBuTP7+3W76K3itxePahnMGRhnNeQ3P8/QvCeKPqSjEiRGEDkJrxOmXx1sVSv+tKXjeYNEVWSvucFk0fHKFv7qJouHiXw8hyBnjipLA0gBXX45/+HHL+3mfz3EPK5bgBu1TS5v1a0t9zIPewzKhRTq9v5HjiDULdGsnqyR9z/PPP9VKkfBny+YkM5XND5uMl9FHvTTCOj1UJsi0nKNbT/iBVF24QYM7Ge4gDJVw7MmnkhWxeMJKEQdsv9uCrOjPWqnTlzP33neHlSp9b6JpQpPLzLUyVpsNx+Sx6F4iBPi1EO1z8H8m/VVHIbxYL/cYZAtiSCejxvIWCOzCa5Z/Oj9Vj2eWzz4JaPXwnSVKBzBIi9hOCezkbPg7RifqrIrJLey6Fqbsodl34qJUui2XyzmlpDwOd4X2u+ThSqsIrXX7WaF2OZSWvzKRfUxbfH57LxP4sI3nrgqKKrS5nWvVWXjU/3Jw8aMUsR+udfsQRjuoFtfubo+fqXCSkvt1ws3t5m/naRRqujrItEtHJXnKhBlqfpsRS+TFF4AF3W1A5+Bi2X/dumm/hS41OEPMj8n5+qW1062yFiZvEpsISCZF44V1RR1/0Dhd/RnDWXKJecH/ChWyh5g5PGgkAdILZKrXmZmN16cY1OZ/bfPoLGMxTVeGnSfGnAo9bcHYz3gd0nlXZHd9pXmAhDcUzofZeHX8vf5aT/sU4CytgxWsRt+uRuMqJDy2Y7VUv/qBng9SD9Lr0Ty5UriIeu+fnZIwXSVyl5tmLyfgIVXqXu9cfUT14qtHuvJlhhdRM6eVi3L2aiD8d+sTzd+Bc43F0lW7qe7PuPML8Cb
#|eDTma1D3uQnxWa4E9gtl8OA4vEgvwJ/tL+TO1EjF/kIqJRu/2hRbCT5ltT9vnbvi9KvddwT2FOTPZiTfKXTV9UQljQN73rh6NQbqWY+1LQfUJ0l/RVYkVn2/zDuuOOG3R3nWYTWftPY02xFSWsKVMzrox8Nz6Id3KilVj+/dy+X7BN5ebFm4hkHIK0TltlwFop6UftEtolp7vjEg61CceU1FPcznOwLqL2ZJ3flgFDndlQdZZnfZ3vt1jiqJlVXSKwRndbEPlD+utGSZ87ldkJ9g9lDwat9WAyRXZi4OFHuhr+tHjd2Rmaq+dz2frBLbyWId9604RYSxGsi9YtKniQalQ/W4ZoUxr8Si2ONZjmke4XplZ+CZNXG3M/6bzmZpxf9Xoi3IZwQ9eGy/8NDKEbzSctv+8OTi/o0H/NIS+FtDm/kcWtGKd/yo2O/s8mrWatHMqyWI3oOZd/uQLe3DJyfrvzNTn4YjyZeR1IKkl8ZpzmgP4a4Hn+2F1iaxxxOfqFrZiif1drv3iTH9MGe/mblWf09+yp/9pYat2H9MblrejKq//u3t9RkLOPlinfm1L1R9K0PGUh9Xd7H8hubF6IcQ3icuiJcv7IZZylwsKfK77ZZbDrPLbx//9nE//qV+1HU1k/zhEOx//fHvcL72+xf4kfEM+JsdgQ/+gClqGPI/vgie9wVcFgz11x+NRv5EsoQw/MeXXEC//FW9dRVpcDdz8663s0jKl7+WzTFoENx+eAiE/8tfwKgIr09hUGO9zA0LQC2A5dwGKF4rnZGW8Xe+Dy9XTv/4sr06jl+yx6BAKZB5Br4naAqoN/NHwi+N2uGjX7L9e6AHRlEyY+ZbSdCc8Vcr//3vcFHfp5WX6YyPNQGBKqppF8//tp4odoAAPlaTLb0W9azy59Vq/h0GY/E4XSXUPAxGNssZ9nypDV27AO1sKapYkQofmz8ZqlE0X0zUtZ6Bo4Kpvr6fkVXMUu1l2T055csvO19SXC6TfskrzwJIdSI599QA+iYOlcaN
#|KR7JzN96aqnkmYLrM8a+M3xmJXxpgGkBA59lDsSAO4rjbB5qNvKO1gegMC6yu0WnK2OcZ+rw+UCX1S2VqBF7N7KqhQEI2EZ4b7lTXN/LlvRXxDQLtH+5TXl2Mwurf6mIhxAawK4r5imPj9dHM2fqxvVROR8V9gnAaJf+VqO6ylMWBYV17K9aJWB4sdvDek1f/vrVVIeKEEh6nbyeAZSdUJxd8DjJZfn6NP+qgeoqwQPjZ0/uo1BvJ3/tsZnr+N64Kv9ZnKqQp1beupO1XBy7+qWR79HI8qmU4KFvD73OijeuMFWyw31u8tHKltSqEw3nM53/zLgiL3QLon25QWoZR3sx1UBVfXk1cbnuLPqRabTwVqgOJ7dQX70vTeDLXjtyVRdlsOUJIq04rMjWDXBLwK9CxmPjZVjiqYnGPV7xpZEHCf7xZVbcCh9YQHczHhCubzwSp+az9ij6lXOwgI6Kyox1IbD/SwBYm9gyJnPrytWKuI/a7Z36GMSO7Nb7tM7vlN3OLx4Iiot7LwnK2Ll4VGkDWB4PbSyUShv5xUMbgfJ5GxXZebzQ0YLjsorvWAzr6CsWrSu5x4EBNt8zqwlpldUWsfNbfJZZjk84VNwDdS3Br8f3P0GK62wXR4RcVU+gaKAfrxD69GDVVKrID3/5RF1V7ZcMqTNpTN04aOTuZCGYOWD/u/fXVQKcIk38rRHpAPSBWAOhWNpZwCPXt9//Hfb+qs/VlZL86MrMCEy0YvKK0yfL/hQE3uwsGJT6pJ7cfv7yIBv/VXEA7kF9IA+ua2cn2jzOH7DLb7jzSgoqdd7iYBWOz06Oye4/isXt/l9ZjtLf1Ww4L4g1nF9A5O8JrGpEN1p7RtQQLKtRM39vKqf27BH8jOi3RLgyh1fX5kmbFjbiI5BGBpChTiBoJQWZiZenRAMmtL83hi7QaLIb5ffLKr4/ugK/ELcypaYQudJAv3JUsWJUV7N1nssXK6v8mO/LrTwstGNGb50dH+ooLScgiHWjqDZAgqNZpbkxK2P8
#|hYTexiozICqQ+DwIRZdLIcxyvr7km6ha7vkfX/JkcCr//4o6hq3VmSGfBzDQRS4ZEH8pm5OTAdChyBxv3IjMhPiTHhdpCrUBAQXyJv5aFdX8+b//81vNaHJiW8wMpUDxYwNojmzLBqD5S8MWAO14RnMYKV42SgDy8kjqP76wSDH+npvLRtHCq1aX2Z4FYObZgNn/XMzGv9X2d/RVmxhZ2pSC97LN5/n4pbp64QblK113xmrlD780rvtu/hpn0vF/C7b3s5ExxCs8eKoz/0DTl7K/YlljodcUb5zj4L2B//d//T/o//7PzyzrX1Y1s2o1QdV6fjlI3rX6PJWyRAQAAY0yj7rhBnmTmZbKefB7Y5odrJeNALC83vKZyl8oGTU760xWtEBRssPOBACFtpJrsAqAZdL8WtnkSVd1kX4t+tmGj8fp/O8If76r5h4nADPixmEjP3P/hgOPg/YoVHkdv+DvF8yMXHuRtX4TgE9kqajzVr7YA1QHkMzJjSrUXPkk32/2pRCsd6AWS7nOf91p+Xwc8x1DZZQJDFCcscQdm/4EHPutGmv6q31/Bn37DCl/RzY/k6RcxVpAd9UF4ckEzr6RUYL6orh4La+/QoGMx55QABiuGWPno/wJBDwJ2QPDV9TjM19n8Yv/Pxg7M9uK/o/dLF6cV/wpP3ul5iqPZLxFlnLJtvMKMvWUZXTXhfkliIyUEhNCXVCjhpqBgZpVkd9ygWF7a6kRKdlxiBn/XpTAvQaaspJlnLCsJAefhhA2kP/9ny9IeGaoRnX3199xV/aJu1K/6EoWHbjNdzu7vtP7m1xU4dasW5X6rj39bd4pWeVXZk4ZK6juMbvCg5EomZ62gO3+5XHmP7fjam3WbLkySPp/YMr9Gu1fCcbvSsNfPOgtANPQAzOulDZcYVEVzpL74KAUO/wNzREyUSn3BJSwWCqGZQXb4aLEY8lrYsiXv7pBALg8t7FuZeGCgpdSV/iihdxne+zq1PECcBjVrEtgUFxHDhuuCsTFUmwlyoNm
#|cPH+58Nz3S73pWLLAumIs+6OFSGMgwzDKksFRcSh3Np27XymnYCQPhUsN7D9vWH8koV/Y6LB/HUMQXPcEKihsBrmvHbVKg0gIXoh4fnqhvz/1fZu3W1bWYLwu38FrHQJgAlCBG+SSEMaJ07KmbYTt+1KdZVG8y2IhEzGvIWgLoyktfpp1jx3/4d5rnnq9/yU+iWzb+cGgLLT3d+qikUA57rPPvvss68bzdR7OS4PDA8WA+7YdJPHNy/zj3snf/+Xf4MvY6UUUXW/ee9dL2eb7GPu1BsV5Rq7On95tdl6o3w6Ixm93QS/29nzi42q5v327x66qHituOcVTiPZ5jXy1l86mNfL5Qpbm+ewhAco4sBltdoDZu2xMb2jVL+b9XTl1EJ9xJvHIQKvZrsODeXZoljvcT57BbynxqsPeGpM55hXGXYXnA4FsJXwYjVTRxPVib0POW0Y2M3ex2wKJwAqbmfLDHfOgo6UCWDZTbbOywdIDYqWaSWxoUIBkfvahbePkKe337/EQwnVNYzNtYdQlcGXLMYA4Zfyq04srjZNR926ligbg0cjwcb3f0TI7LlXRo8s2/fqW9Pbp9qgony/r03x+gRKwkfVCeFwIVcrltyzRku+G/3L+BolHOO98o1X8PRANf25a+Buni9brWZAL1/gHw9Pz999HVujIIohwqzn5vff6DKUa7zPUBqzZBx/ZMVL3JdiIwnN3mPuMITPzvvXI+f+5XKJN0DelWR1UKuucEwCXT21tltQexvK0aNDWS5OLGknTNQ6Y3Bn16k51XrbssyZgJ8NFUosB9GvnXKfF/hT0TT7sOQiRNioY7xWVyncjg6su+V7vi5UOliv5nbzz8kI8cQDdgPe0O/f0d8lAF3Ucy/XyDeM4fCp6RRf1/T6h91d2uTbFnYqtyot8fwJQwfNbDZMXR6ZKMHhg2eYuw5rvr6QtJMHZDNGK7ZzUMxOSZN9wEjKCjlUw6G6WbTOSnlLLpiCTSiaM0wWMOQXW3n/gdH3yaP3Ld2KlHbI
#|uFZ57lW0oRXd5+/SeWoCSF1/vRxvNV3FPzg/tCkxo5hY56erZLfg9xyY9+lqc/LExxtXAcf6aOMPn8Bw4BjNZ14KTXnpiTdejq7mcBGL4XbxLXKfi83X2+/HwXQcqtIoyE5FegnnMVR6gbmK4sv1ch7o+sBGrrfvpdCL2SxQFULdEEVkg6YCNuNEwUWEIosQ23yTbSYxOqrQW36aLtBgK2Je3LSDvs7QDF8aoWoQ8M8/eJ1+K/Qa/IeeVJXVGmjm1uqbdMdFmlDf9M5LU29xBXM99XzYPr438H4gGQ9XiTfL7zA0ZMA1wxBevN/gWRaE8Tqnt4Hf9COo/b//1deDvZxv/jPdhuV+dV8H/7PZCs7i81YjPP2HA+i29Q+J6RZ4pgznOy+wpwVs3LewXNMiD2DvLmfXBDg4SD5M5zlQVPUW1qMwgEYDOqjv3QGasiJh4L/peN3J4fXhq86vb5Ku18Hfk+bhr2+6XtKDh/6rLnzoeUl30scv/V/9CKqvsjHUPfT6k6T1S9drAaVIWqMYGmu240Ov1+x57Vmz3Wy/OoY/XnsErztep9mDf9vNXrP9Tx2v70H9v77pe0ky6c6x8HV3fthsT+JkjqXxB3WGXByNtDc5nkNnkx78TtqTDj0kCT4dw0Dosfsm6Xu9DPrE4A5e0sTR6ScPnt4kGKvh8RKH0OJjJWhcaO8D42p7Rxn0Cf9vUYE2/HnTwy4SKJ3I2wTbPYJbQdLP+p4qe4idQcstNVc5oKHZLixM0v8l4drXAGf40YSfr7q/wJ9WEx5+6v3SwlfN5K/YTNIHCOJgJ0fU2FVxAQ1R+z91aB3mbfzXa1Pp3qzf7P10OG/C4FtN/H08x5Yn7Tk8dybt6/ak2Sa8aLc+Cw3U3w/8ed879nB+/Wbfj+i4gCEgNCYJjA3e8jcPvrJ5tD/XFfAltISXDIRrm2CI0USk4zb9MC8Y1MfecQa4pYYDIG7H/X/CCfL/u/MW4LXAF02UfkfbWD+57s1bzePruE0tsOkKwhWzu2WH
#|uIbUAq6wpx9pwQGrYWeoedG5QdDozeBr0kW4HOP/e36EyksDKey4d510/YgUsOYDNcTmFrQlkqOf+oADsBywcXozgMOk/0ubF+i6TTtj1m4eTZJDXP+jX5pxGycLWNT7Bf5ATcAdRpbFeElol7RwUyOGwg69TujNDHb0HDY1/Y+Ko+UCAhIh9grKw+oBDmGFedJvHjWxQo8IAZcnC04fdnsXURb3QdxrxoevsYHklyTuxMc46teHuH6t+PCf+l4bi8GfFg+QUk5RC5OkrecIP1seYfWrvppR28CEq15ONzS145+6kx6gKJCQ6x6RuOueftHkgYoCFckbdE87tu11M5y52rOHvJdgr7RhM1jfmofNQwA3bDNc9mZfIEUybVouXohuszvHZl91Z1CdCtGRh/AExDl+1XkN+NEFzAbQADigMdjQxKLyCh3ZqEuU51WXKUAXVqqPNLUzSea9JiwHAwDZTdhquJWbSJbak6MZjP8IemhC2eYRAwol0YjaXSChikohhem/pl7VrocN5XVmAJ/m8QtdzINN1ZshQJqdJhL7Lq8HnCp/FQqx0ZgcJzRc/nHMP/yIBLowTII5QvW4mbT8Jw/DJ5dXCxFswvoEaPYa0jkmp/KUmJozH7HMj3xEFf88ni5Gs6txXkh5OJJFTv0Nel3g2eyj/S8wUrhKGIDa80k1bLGEdfYZJYUxwLS7R2NI9/wG/m34qEnCoHDALVpdqrcqeyVqA2DfOa9/XqICyH1PxuzYOM0kTVMfYemfdgftEPo6eY4JO70xlqBD/gyLncOXA9FCwxQfnqBYP2CATVE+CZxg4J9pxvbcD0Nviv4t+frVhzevUwL1NMYCwFqQBTvwEk8ODrwfKTZ3RmFJZ5dNyWgOdwaY+xWMmRRyReyROIjsUCfL9YJVdcCC3ExhtChGYDF4rDjT9Ya5E46lP/D1tN4kR14vmRx1DVi/Ssbdw8NWGURJF+fM0fy8EaxQH+qM4N7QS/a8dbrXTtRKoZskltV99AFzu9fUAKKr
#|5Nfxn1McVlTEHe152FBnz5POcDxstJ7uddBiAEu1dQe9w6PD0TH2UWqi26tton1UaeLy8PKCh6mawH62rJWUJlDvr5roqlEc6SbGx90OjBma4NSSApYWg6XT5Qo0/K1T8fLysHd46ICoC3sZKBIyDPCPWQyyNxK4fcq3NtBkuF09XNJnqvH2ExlvS3cLIBuNOg7UuI3ksL6N3nGljfLStnteBwkiUsodf7BM9/AzZTrAqrQn3aSMdYcyd1SgO3jbR1bzOknmTaBkcG4dzZEbaxNdg/O0iWerd1xGWVmb3iGhbKe3G2WBEMMxD+wEnBCPt6IplMSklRHni9GS91pdVd4znWNVV62zM4J25xp4yPYRnNeTw3kXSP7kEN8fHl83HfSZw8tegqiDS+lCcOfoeQjHBj2SUZuggKMnlblDJ4AWdybHAJPuq6T7q6511O9dwlY0WfWQkkt+oaAVdUMH39qMb32Nb8f96kbv78Y2OFXh4G0jIwSrf4h/657LMOg6rQB72e9Pjvrz5iEArPWanmd4drfm/W6T+Cbk2+nfclN9hZDLj8RXVPZjb8deEnLQPjQAP+51R+2a/WiRoM+1cXl82WcgWUt8eMxL3GUETcwad1rj9sXIgUYnwd15pKY1gQsumrXYMztk8mzN7NCirUIkOuVVU9V7vOiI6zXVkWI/Wv2Ie0/qe+/v6l3P7wgIK7Dd+oAzSaQBUNYCQ9V+u93Osl0rrrlNC5MSr9Oa9Ls/JZ1ZBzZIr0n//tTtv0qSX3cOKWkBtQPGEgoCPwo84BHV7v502IfG/qrrZceXrfxYuqfTHjr/WBpeJ+7ulQhyf3LYuu7CDZaooQdcL1xJEuI34bpl2j9sH/ezsYsNcMVvX3f68+5Rs9OHHxZ4uq1+7yix1+aYD13Ztzbmty0EMYdunl0CtShvRuA/kFdtdfhXGf49u0c87twT69Dqqt+unvPZ5eiyNEc4KPooC+nB5QK7hheHLetFLfnYTULb5ng8bl8ko+zx4ok5MMY5hsjD
#|4h89naol3bPXswsLkoxacNvrNI+9QyBzcLtoto9HuJge0r0WXVPwztE+zuj2qy7eeBsxq315BJConHJJ5xomDkhi/vzO6dvk+qLfIQbj4CP9h3iLCcCsLQPH1GH/OgFSfdREWt4xA0IAXFzNLgAAvE5wTz6ELZLBj05L7ogw5BacQda0Lnv9wzocQWSowZGkVzplqkcvMGPd1i9J8wj3T1JmxurIg3ORWk1HsI55gCotvks5VyDnipPQNb9Vexfi4eE9ytqE7VYn6x199l6z4xqkt9SJ34BLAYVjh9uMdZXhC4NYQ7NEUy4Nd3j1GfhseOdH5J8z8Mksz4+UdnZwR9LYQa/1ELG0SdtSSl4rMvAlFyS2DPRQPA6QwHBbrRbcbNZb+PYO+Q9JHgtfCHxTuF0t4IENKws0ynz39k3sP+AVWC4VMkg2WNs9yAngAgaDVIN8BSceDVLUB2qQeJWSRIsshY69d/kszwozj5YMALlz6f0f8+3FMluPd/dPrPx7dKzwIxpLpzqU0WQJHWC7nliNyeBEja+B44Bz9wCZhZYhojj7kUVc5evpcjxoq0H9eYLBlDA7HJm7ZqidXgCHp530WmRmABBFs8DNZFp4ZDgLMJPeFTussMiYs5VHwT2+w9AHOE2p6KElPi884AiiA35c81zHYh7HVvpoZg/wuJ6u0cjHe/3ty9h7IbflUbZYLDfemDSDsLoYAJMQUMYMI5ABMwcswyV01AO9yCfZ9XS5tiGG4RxavJbJkV7Mb5YL1H3DaFp//5d/Q/CIGSvicUbqBuoHBrjxeq1IJlVAmx6MZ5LNLm+yrYYyWRjfLAEmY7JMBlD8hFhZQIntEtdaelHWg5i9C+1BVAWFCsy8Klygp0dnV94vlNp5NKFNavZv5rEtBICWVTbFzXQzmuQFjWXJyZ5djKEPC7W30JPJI9MBrsL11aA1a6rGrV48vjDAts0sevQ+F0S9mQhEeUnWeUZDhb2W347yfMxD0L2ieSZCGCYAaw24o/BE2EKFKfxY
#|MyTBCAYazW76cUHWbPI7mzH1myKQMBw6WvgQ1gLus+YYLQEQ0tIpo4uYact4mE9U28yYFOgR8TrYIKK8WL6yY/EjclUYtHsKZNr4BeFQaCN4Wfnf/oYj6vTxx1WBplrawhVRD0/VWIYPBKSgHcoW5rMtN4Em/y3CoAb+RaKOqcGby0vOfMjoAR0DSEaz6WqVjzWu0P4vjIWuQAG5DrUif/waacAj8+dQMT7c30fjo66vpv0BScJy0SxGa/ZDBv4BR487ulBjck4v3tcXpH5ZwKkB21rc2ji3OcIARwrD0djPKww7MocnHL7DS6BtQbaTm7CCFmDBPeahaJ4oseRTnA95jkWBIk2/4TAodPqjvQEd//ks8LWBih/G08VCZJaqkk8DRgWq0laTSUKKNfmnH5L+dpHTO/qFr0htn3IH8MuoYEfLOZyEm3SewWZ/QxEo/EoYPFMc/VSzjzkcsimP5XV2oQKExdeJVt4XGRrHFekZgExtB8tV1o+yC0AFYWgcXAYC/tvfUGaeTReDM78Qjsdf8ykgEDgnRJOW32ZrzIXrfYRDUbf8IVsB/oxoxy5X+QIOTjTJo2MKNVamiwvhV878jRBjJrnHrYfz2v7+PF2MiwkafgGPu8LRqdncoNm5IrIdnBGdzD38hVRj67WVKa3pf8PswJmaIh1nHXWe9XaNQogdH6d6CMTBEHNDPAgmJRmVnCZMz8DeIGQV1TyTbiIhSkC7l5jnx384d3pmeoJWH7rbPy41NekzMekTLWGheOapZSwvqzvpZl9m3cdJf+lwyHSKKYQez2uiF7jFLU4E2aPjMqUE1sUMS/gdwgVzwMkxRvjg+UDd3IX4ARgJ2QIGE9BPQSa/8Mhd1/jz6v7OH56cD5/M8g3wCreb78cpMCEUCcRn6uHTXt7CYNPLbFbkERLx91PAaiqJvHGKbMz7fBPAJmf05VdvslUQctuoAk3PYOio3KQfKmD8WzgmUrTriACLso8fsSN+xHtSencLXNUW/vs0SB64rc10Rdwr
#|9o82gpwCPSLr4B+JtlMDNhHNPuU/AFCJ4EW30TaSOCPp3YNDUu+m40GjwYCIdGHEqgGNKY5jh6aqIwQ/SJMPpA/SV0Fek+/QAii/JYJka9cw+BkQqPMhqZ61DikHFnaLnIFUiWmtuKKqSiNQ8zhP2dJoWtDfgBoIT+nP4Iz+RHcP1I3uOnWhQkOJZ/ni42byrNPqOi/SNE1Om8ctWAfpMeS2ppdeYBcMvQWZO6X08sz+1EzO4+mYq/H71VUxCRbU0oO1BoTRaub4wENxAQuF11PYEgFDBeFlQ2e8HKX//f2PP8SrDMhKAGuWzd7zuYEGXN9v8nlgzpHQms1TqOrd33tPXYjCWwpVV4T4UT/J3E46baojR05cLOd5sEpPVrFoFakCqkpDmaa9FNOxtYX4g4UMxCJa3d+JBSIN9scLOvUmWfHjzSJg3IwWMfMKOCI2kYJpvM8u8++BBn/M18ECFoI+Q89YV7+wDGpNze+As9jkUOa21KT+sKUPAS/905S2n7e/v7N3LBaWQOHMme68l57MDp4KmdsZz83svPt72MIGKAwWqICaXGLrfPg4vQyeHvzPr85azeOseXl+13/4h4NpjNwpDIZKmcE86JZyoHZ2c3hSSWNn6u7uv0A7nD+t1K+Xy5uF+v06R7LOv9/RyWDrzXFWX9IrnjumW8Ojm6PIaRWLP9psdfnOoKfzymqoqogi2XjMKDKUM0LbIAqp5I9PTL0vxN8qxhiMZCQpjYorka04wIa5Fqy3iFli8bwV98p1hMlEElreZjTQgA6VdDHcDDep2dmXwGEFo/RkBHODzjYyIBvTAmqUxrtBCIRuxx53SuDbGAgpGPG/QvWgX6KDwE0DE+zdyWs6yDAyG45RDpPUon2w7ewjRujPWevcmFXCNJDKpzCLE8UlWzNcpCcLnqFlyYpHr66EHPvCb9Bnc7ABuzaF/WORX4fIFhUiGxE9LsgSdHq5DWQsQHvNIU4IKxDgt8RzEAR012jWG6CrTDQv0k6n1ZITFW6Ca2Wl
#|qXgEAjlOACvBdUYErE+xeukTvvqGA/6m6jMsMf4MNcthGYIGIYPGbZlYkTkej3yXkq9wC5hNR59SrETj930bmng5eIOXooAsyCMMjBcRxeO56UsTGVyXB4vvZLRcp1Ics1usNy/GP2cY8RCvc4EPTGe+vsiB4SJTOLllcgMabNrU2rkK4vCkQ+ENERGXFEcSdyPqfosN0SLY22QzBFd2P7RPaHyZaqNouGFDHbGrDtR1SDYMFo3pmosBj1KfczX51kczNLKsYSsluNmijMAuZy8DvkDza+mkPNsV5u+E/YHF7HFQDMOYA/R+TeEXUx8jN/qKjaFGYmDbb3hFNSrwlc/FBS5MX7AgP6oCeXpyx1DOJVEm7FIq4kByze+Qr/kahf2wHN/MpgDHd7C9As3aQCMjev3Pz9cxRi+9v9dvTtYxySzMq79AIZiu9QLKcLjJsDRonLYtsoAL/Aa9fIU2GCQJGfPf4p2BxTdwScPSHGpBaBOvutC/p1K1xPvNczL85g7wbsG85E4Kw8OggsKwdVshPcId+lKAJFeTUldIwPKAfHSjJUpo9Kye0ktp8P7+qZm3dQ5Qlc+PTpF2i2fl1ldLuENxEThKNn9EX1YY7uV0YxALJ1LCKzVu/BThxKAwFsWfO4ripwjLS1F1nXRLq7nXTlbYWQytmipWeA6XwKCIplJXFaIjvOCLDRxXNju8mo5S/Hxakn0NeG+jOa+iDFoS5rqU8R1FpGE8EBSHTbX0q8GyM3S68hsFceYoBrtQTkD4km7RJBwTdyAWkjV4FLRdfBKeiScJE4AwRm0ck3fPout+OdCbHxGcoIGqC+gJBk1DMeLiY+Fh2iAOngUk6XqKgTlYzBZ7fiOgU/LU/2BFCpAO6G6MKg1WbVxgBgiULw78r/mnEqShouFqkV1n0xmuaMyzWp3wFJBBEp1gybKRAUu2jRcVHPGsXTpU2F3HqogPx4U2huQP4bkssUts6jYBQH3oECAJqBgg9GG3EmmXoJWAzQTs18C7xCyrCHyV
#|McqPqMbQ422lIwuWtoBqHo96PMQ1gKZjhNCZbwd8JEZ9OvPP8VAGFqq2JWJybH5gvM5u3mOkxaBkiwtHNklQ+ScMTFxu1tN5gB4wrzGE2TeZIsxYlCI2+tod5hsM5Q14EpRW94wTQBAzcU7zOFMKOf97/Fv4KA4z6gz/a/nJH5RU3WcRDLw8dwUWJN3Ni7R6qQtjnk6wSU+UeEXk1XDg0V/kKswn3K/uZM0ViJsyN/rgqXSsJBSifsgdkpOtNzuZEXEHVTQHy2pk5UHSv9ZXw46UKRPwtvnHpQ5MoTBPRafzGwR/oTHo9+GQmOfG39O3h88uddQ1BdiTodNSRzQkxHcugFIy+zu3Qy3UbGJP19asc+mFutNwCwCTFxvARhgwbCxnjn4kXmDlFtRaPVREHxRyCVBRVtDcHfVB8ekLWUiPCttMpE6U6Dsl1MLS+YT/OF9rpkfzxmv+eOyVNC4k8HHqG8QonW3qQKppwehnGtUDUNq1Fw7IFsVu5IZLxSSeFWIWspcocUVqzLQmj7BU5NZTawUEFNlhLOHc9G0So8pAHS3VI2bBKkOpBBQColYgtL/a9xr/hyWvPN4vRBitWB52FarhTRSlzGdjh1AO6ZVGYvtJuEP7VXjHTxzbxPeHFkEePpAshQtcAvYVxIkx06Tp8nJBxDPVFV3qvgPqnub3GX3h9tRCFlyW7YOSeyyvYPL394qvLnNgFKEo1dz9kPShG+/jZFnQtdYIxpfXeZBfq42Fa0WFkNySjCe7KOC7aoiT2YYnh2YnUvGdmxAolcFUKmpvwcvZMkN3dg/4EX/Inx19o7VhVCO6J7yDKoSjqg5Wwkz45R03y7c2vPWk1nR6rYaPNze7DF5LdZG/NNtHXORB0NnccqBfA7mbKXBsN3DGIkS/vYaquGlyGDzsV148/AI3bfhXRvoFda5WfgQdfXmFEUaGmNmV9Jo6wimeMbekrogEcKAepZZpf0GL13A6wz8x3oK/n1OigE3+dr1cZR/J/CAIoztUdg5IBDLK
#|Vkjd+IGNGwYvLpbrzXs2dNiIFKXdaYUP1h31Wgv3DAgQG4XlFX+YwrhT54xruJ/eYg0LXSOzjmEYOnQxWknZUBMqgW4VAPXr97ni9tJ9rqy7atb10x0zCtjwtbmB1t7CylwlX8EdyZ9cgtNOW+qxUI0tHiTswCTDCIDLOR3InbZQYLmeo2BM1okVpLhGbh+kAyHpolsydLv8caECpK3ytW7C+5MYt1DwVYCEZchCSmUyDCJzGDUkxQoV+p4hA8k2QTOxitymCpCn8e3paYBVTvGf+LbRPuoOWqEimFur5FaVjLf39y2rOTIHSsuSVeJnYfaaii7i2+Zt+LzdsuvqgGoptSLrsr+/fU7PcDGGfpvJICEsQhu8gAsq4FrNb5tbbL6jRNRbaVNJeeuKxtuGHsKzdrtrVHH67vZkl8LwNtoqVLB1uafo5maz68b4BGWBfKUIRUtoVxTloAtIpSJ07n0G9CjuKlIlrWYdxS45WJTB2ZQKHXlEVob7Si37/T13QSfHc2yAfjWSlv5CgoAT+kQ/m/iNDyspgdG56Tv8aBx2dU2WpnFV/t3s90J9qd21aRPWdxD8WHEicjW0NskWyswONo4Kpa1MkOAV7ZUHV1bHFOZzVMUS2/COtjDjap6S+2REzDBKkyMMR0ERP/1ssfWBOfMlWqjfoL/A1fKgSEG65zeY1d0rBQ2lkJ1+A/7gN4raCU/ZLbuB5mTlhH/xWQfQlYh00Kb21tQxRX21tzloEvJ2JXLGViGhfIeBBD41CDw+2Vp6wR9CP2pFSQv+KxND1kg5lVkxRbdoNoj1ggIaiHtRv1WuLpeW+3v1AnWO5klsg5zm0VYFb91iQ+lHGOA06lTbJvUl12ykajX+Md+q4IC8EJ8wTp7f+A8rOFHc9wlXW6IDomNtzKrMT6e+2u/+wMeLrVmpTyya+2QChFCrqnWPr8ESTdA3Qja6HKnQgtYKW/Nm4x4HZjNueSP7omUBrWEDVZeAr7sBa6x03E7QYAcasaxUd7UgB6NCSVmb
#|N7Dr3cXhOFA7Ay9qM0039qJbXKmNdwR1rECTAUIWoTCZ1yaINaBwErGm5xR1wff3SasyMzRUKs/rtdhRzpZrJ1DwiP24earyYLYy6+krW9lIWCsX58h/vipfqFHEytJNE8pO00A3apeKqoZ+57RpiKj7JmTXznhqbigzKcVKKxUcDdnIH2g139FvI0XmblzN+Kn/pTHTrhaUXunkT/TXtEr7TSZQF/Xt5OVykZdCLkmENN8IBORyjU6eeNnVgNvBEzpaKsTdFKsqjr0g/aAW8uZy2V6UX8Odgkym6YrvNkBYGaugsqnVCoxB20fUtBVorp8ahAFeXUBTSuPmeTnq/5BXl1iDgVY42IyRLT8lJEFhlTNE29whEKkD4ub9Pf9WYy9JJT1vcWYKn6f8W0GXD0f/1JJRvChYjj6w3tn34Uek6E9E8sbqIYWYNaKVOpE+syb13O8yPVkiAldANUcwOVVCgM5cszTIxckTG/L9Dj0A3yJJKYY7AG4b9oM7J7fJ0dVGjFzI0gyDMVCQBVgAb7b8OB3ByV2M4N7GVuzIB5IlPlEz1DrAjXe54nCbottkrg4/riawv4rYMF7UkiLYAfLS2uZDzKFjkXqe3t0Ots+SuB1tB7fP4n7/YXAH5R+Gtpmh3GYB5WyFwfoL2F11J+LaWjTCKuImstbxbXhAfz9FcKlwyv2lSVpiLrZVxSz9bd1cDmAOOJcDmJOai82Tak9yUX6QAbmSzmgvc994mfsNHiZKaiJ52OJDCGDOZroAMBkhUQOBCjeJ+rWP5CWnliM1zXl2c77aJjofS0liSVcsaiqAs/AZdwo8yh98Z4KEr1o3nn0kIwkRcN7fP1WiDoLwn9EE3mLDzS5aVHcRs04LkTkA22EvseITyrsVOTa4HroICbfVCO369I1I11ZqFPOC7mjKTvfBRiroSpfCbsgi8jaMtrUftvY1HiV1OrZdHMe3RchRrYztmbxFgZ1dcgvveOM5RbeFA4s1oA8Q/BJ+RniVd+D/irxGn3eOeqY2
#|BkJMoeRp93gQqKZO++3BcTuMMBIjf+xaH7uHg8NDawClXmiVo0ld15ZUF3HZTBV2Ty8Kbpqmk/bR4LgVhgcBX0Tppmp9bSeDdtIOwyiYUCzHJg4VSsvdE2+npnTS7XFpGjRjsgXPTjui4Zwk+/v043kSt45PkwE9mDpAV2CENBIaVKg2xUFblwGaMmnoATUDHIhYmpjSzf6Q7Mw0aXB2FG7I4FN0WwPVA6CbdXA9aIeWHTZs4pSiLkIrcSdq2zO4bQa3ihA+w5IWmZMJbJvBVhHB2iKfUnw7LI0faQnppO1jiebClZDqizXG8mqzu9yBKWeTpkrpJFRaCrsxeBo+EQhVRZQ3k5xEkxVbJD44i02gZDoWlapnn778ULJhAB2O89km+8tJ6zQ+bg8Q0cIoL51U+oUcSQjf6G4FLO70Oh+QKPTBsV8UUmmdlqu0ngYOHXP9krQJP+JrW8MANK4ZlE++pHWIu5PPEasGki+gfdUK/c7gqC/lbVwv4JzIgVWJACXs4S8vL4t8k8Jb2IbNZPhF80IbVrffEAbTSPudZ9zekJRdMKNGetxS78z5vnKGNrpaX+dBFl1YWwud5ZB3KpNaM75sjmpAQ1y6R5GWVarapxcAoizeDi4AthluxLjXsQWpt6ku2hpwi9F4a17yq0HLDkj2xm9keMx7+BdO+G/8RoAvxrchvQzw7XgrD9iz/oLDUV8upA1450BDTmBaIpQ4TTbzmcibHj3FHasJ3EepsuFVVtFGs4Ofay0aslTwBEtEZKoSXaQad1g3EKFvZmpWzW5gPh3/c0rguEAGsB3Bi7+kBJILZPXaXBgnheIkHdkNZy2WV9Mx39ynYxNJTdtBXGCUdyqA7ymgmtx94fYris1T3wq/JsV0mPgrmAFWMldbvNx+rA9EhCLE8T/TMuE8gBGUkGnwpbLz0M8Fljbc01EvMGqHiTCTtI/y4wsnYkSzHVNk1riHYRLh3159+IbaCBKd3xu8jgNs+GbWNmhxAZosxXEBfPKcjEswv69E
#|YjQGC4glsW1zQNcY/XkRu/YI3NDzA2yZx6Lu03i8SP5Fx2SY8EQGSnn6UAH5errI91yUODjxSyRlg2ZTj8umrXup3iqoCTBXSPfGa1NTAhTqH4j3MWw5POzvPyYKJ0sbR4MxJO/rklsbviSjuRivoIDUABbATnSgDy7SkwvLHk3Usb4uaHHf6w252HD+zP197p3t9lesPDFv4QhQr/GMsEbOQggog/KHmqJMeZw5rGRinnYKCKTD0A1lHahWTn38F/ZlXLK3Qz8IMzmhH6S6MDlA/YbVDjMW2mMbya3SYRjrT4V5xqxeM8zLq/UoN9RTT/lUQW+gphKJfXVNWSkyUHW03Ry7jXAn5DuiKytfEZSIoesItV2jab1ZXs3GHttMeBmllrD0q8xliVCEu8Hu1c0avRy4iIzJ2gV2XV1z9yZAxR5tgQpTcfFF9lUXtlUH4SosI60gI8LULecYXwopIutLhHZVh7xJTzaObGjgCEelZWW4hRgthmY4F/64226rjsDx0EWRBsP3hMFl9FNTsa30iS3mtBswyFZoURV0KcVR4+weSLakGZCLyiI4qjiL59y1CBlyN6gRsqyvF5fL1J2V5lGtVcJn4UOBiKB/Dw6SX+iwpOO0+pItHrGXWJs9cjOW0aMlHcdvkjkAja2pomVvrUTmnDjhW3QGcAq5SQNqvmuzOIrb6lhLGkNJGqBLrTQCO9ckWx+qNIVoaeTOCcBuh1EQf8uGb/Wo/KjI8ZuC3aTGEEK5eO/vE4eCO4ak5tO5Ul5ZRhOsj7y/t9tyJesZML/Wx9NO7xhjtURiB+Z8awEyWtLh6tzw6KbsR8ogkRrRRojaQD5wmvV/+xtslD+IQk7lzygpSjgAFOZ8sLQ+dm7GVlnFq9U/MggXGyqDoLBAkiRJxQTyVcQq0Y9yVF9rVPlirHM7tpw0jjKMmmwrzO6IT2VgwjeQktXxxyTMkOVCYDcqJsE0LJmYhJpK94g/RxyzMEE6OaX4Cv6APUgrDgg0KNWTNU3uxh6/RrOn
#|Bs2A5XHwTLdkhxpBfOU12DsxsUM0Gai6mnE0GwC0T55t6oQzRMS2DMFGxK7POpf4wlJfU7EHO6rS5YddaEiSLCWwdDi0RabQ8M5NxtacdXRExi13MgogpYw/bTtqPNHVZn8qm/3+XutPy65yriepTvwV49uAe3EUP9rK8noJrOBqaRzbHhxcrRCW//gsWX4BZwIaAcKabwO/2cRLjx8JjUHJ92cBI2XTmklpr9/f3189zY+FunmItCXhvUMX4SKDT3hBdK3T1TxEJylusJaxc2W/3t+bV2SDYQOcy9RCPBZ6JYSaClYtuC30so2GS/gjtRF2XP0bNs8MtGnx98BDEmiJAKld40y9PARgA8qv2JDRvJ7BJU9/oh7Z9dLuyJgpWl0AoPQMicIqc5RvsS2bxAJXgxsZ72poPALsUVgzj4dq+/bwL2ZX68dG5vgf22w0x0c03B4zpETGY3JIRmacQ6Lo56r8h++HxJKF4cIxy31UUmSzjEo3RXFeLE/np3VGZKqwfEOWsLQbdC34ZKuTrG1xtQKeMP+G4+3hN+0TbuJIIrX7brlO4aZLnLD29tLCY5m2xXSGyCoPXI4ezWxgIX2U4Yr4uHYrVGznVUwZtKIvy62/mqEDUURbOpL4kYvlJohJEuBXr/zEi1fbkSlExMfVfMb38BlBWPcZ3+tbHz6Ed3i5E1DhCxs44dCK7SCCCoqc8IioggnMqb6fStMlZj8MB0pgoSPx3AmMBxahiBYRsWMD0TrDxG8HWh4frbb64S8R7brbweJ0Ed8OWIcSbelxy49bghrdw08FWVgQwwF3cCOMRXxva24fJ2TojVHGEmxJYYnIjFM1TSUaGVu+Ft+PAYHG6qkC0vGt8a9oQrFblDYbHQS82epWY5rF/j5JtSfbFaDYGMuHz3sl2YwuOo4XQNHGjIkV4wstiYFiJIgpyVg+rrOLC+Qi1Lkk7XKMBUsxoFZQ+nf6U6GIxiX1wQqWEJW1kRYxwygirhqrKzeTFy3kg/3tXsGBEzQ1TpUE
#|Gu3fB/wAP6NMjPMV7wL9yNhw3rewOrcN1LWMY07JfTvE91t4v22gSkW93wqXh/WHll6cGpbJKgWhA0cAGouqRBM4JuXAUJR+Y9IOuDo98YUvIx+cNeVXclTq1zVH5X8FtjoxtYaVaSqRo57pk+rKcRln8QzCLMIyMp7WNO8gJOsQ5d5hvCXcreCgorU1wjvrtJVCQyfajYDL9kqq+ogYFxHtIXJaodhDSxpqne5qSGN0L6oZTUmkjBQNi4bsQ2QhM25zmRQ74Ojzs3K02jWfurUq47MFoZ7uSkVSCI2Ig/aDQlll7yR+4pr/LaxYw5RJO/Z+XMwwRLOEf51yEFXOOMyHmzdaL4GHKrBN/IYyX05Z8+37t522igCKbS+98VKHtcXUwKNsNsK7DiWvRwt1jDTLPuEqmw0FmvluOsu1ewaGf9wsR0uUvqEPXj7wUVxuPgPlJadhvOz/ebqZwBqjRsKX8HRGDKPbPqUb2sDHVHQ6pOQiv2FVNTGLbO6TLcZLdr4WsWOnD9RuNgWC046SJGy8BCgCi3BTKsM9M/aluuFAx+Ah35b0Tm6EA4plgldDlcrpG/yDdxntweFHyqqGYzDijo6UGaQKmSjxkX0JpscXUI64xwFcJMxfscpH/BrtW+HspN/Q12YrJRCRirQFV/rlJm0mESYTfJdfp6h7pph/xQVXQsB+fVWoevj47Wo5mkDdaVFc5RhzEKaQT6/pJ9tibkzEQbzN6idum6MfYyBBRo33+S9Qc6w1Wx/QoMP3I0ptrh7WVwuK4hOhHw8G801b3BrC+G1OlgjSJRR9lRVvMBCqvJnkM8zz7kRqE1Urwedlfg1LTnjBcNzfZ9jC1pN4OBQL5MebBV5sdejUN8iXkN+u1UwQqtoxRdp9SoDU79CfTj8o0QGhhT+0VVvWXQaZ5FDptuh6ouO+UXg6+OrSX3zDBU30L7YFoJdjoDobywbCvi478VMoPi8CLqDuFRjt25AeUjH9FZhf9/ZkNezcwuAGR5YqwL0o3eAXOS2w
#|o4LtwVC9TLqgyO3rO/vk62OpYr0nEXxW+QJPZ76Q4q9stoFpUzidzXomP+f5JpOf5VsBU3W5m+DFDN2E7EvKV4Ci7h1FWQQ87oSHIgj2IGKvjOqUa8139LohNkgd91TSJQQ1qg0/epd1RCc4yP390hAdfK5ZFES8nZ6WqpRjyCQh9r4tgOPKCSpPzfo5ZzufrCXPSn3QujeyoG6NYUNTf27YCuz9VxS6mm739yn6qsEpkmzUmlxFPEBfyZdrlg14uZxjHMEYTjn8z0AFDCK1R6CHL3cFa2MBROG/x2CKXq6qwmNFUcACBNhQA9sWiwRdP8L6R9cRnJMiVCEPTyVBVzYxmNdASS4HKkaeLbjjEog/A/4pUjhVuET74CJKwX5bdm124tI1mG+S69vlbAlYDFfnm6aKgxseBCr84LOk1WqF4R/a3in6DLnNKq2PapiPiVObzusLuKDSNas47+8rURuvtRutquICzIYXe0AZcM2WN6hXwIk36Sl8xraP1weoNlJubRoc7HU2cINvbFIl1/qYi+H8/T0HrZZTG3DRurkLfbo+aQFCbwhTww2NIX3Kf1Up/phCSS06K6SLaKPFuzIbrlpaxgd79Nr9SgHg+iSFWaN31mlljVQcalW2eW1/ZbeWEiBQY1V2gyoNkn1a2Kld4neeCsQjdggbqMcmOk5iqu/qTNCXSo3L1FZOVw/usbsATGOTsehaG7VUhf+1Eq6qhSPSd9KXlMuzJq5WfG20RH4YiW/PZ8TcYrZBEQLSa+X79I0YKyk/Vn/AScphDygVLR6QKdeL4DChjO5oyM/Wdo+QEkUdLLKh9CgUWKnGcEB0dH5UIiWhGwnHiWTCMZE8v8FjHDoxgF3i4CIXr9PnNTLshk2FrQil/MI4SO3SNg3LNXi5LHeGa+Xz7hR7RCNjN3TQ6R0jZXTUM79fQaNWPbJHUh+0lvBBI9APmC+DmvUHvAAN1FcPL+DtpxqKweSf2vC/pYj5fkM6V4Q+wuywXuEPHWwrL7PVQYUYcfMv
#|0NUBbiN2D0SaQqdlNRUJpPH5joTkUyemYaD0MGrv7//rXz27QySd/8n+1BnhAF5q4ymWtk79Hy8vgff4kUJaeb/9+yOt1dJZRTrTGmo6rFt36V5WPFCFxVYBMwMYbLQnbwp+YGkGZykaqEfKFu270YWpiKl5PVBbjT48ppI803nfzlFKWvZyMlaq1BJuw4Y/zj+GegA7sJhOCxeClFtt9xjw87kBCT7KeMiS9fpUfHAH/lf56LJ12fN3FP0RbmHTzRZqxJ1G3GodPrvmCBbVshjP7vrUHwP9aBaTDJjHALOi+Y3rg2Pxv9KevyEsgU4q/ZnV9v8gWVgqu1xxVhw3z5AXoIcU6rfywQ4GXCHtKHU1qBNWSb/11Q28oK+1lq0Xp5QxuROQG0YVM6ICiotZiuREcELbZTybFnYMp0WZNzRTtg8sxQ/xe83GDSsGAaqTsh26UxQ4Ns3H8/UEeXkxHeUuNBt3jZcOh0UZqsFYjrm7L4tm1qUwxHCFs0Q3bsBhJCrprgjYJc9lZ2J0GFpQojIGUgq0Yo54x3cvnwMdeSjXjz0S1lnJpkRMRVmbzNypC0eMTY5J9jmMRfAsDQ80m4mMHRQDVDQZMOguawRp/GikXCQAgCuMEoSdpMc9ibL0hlTPxm/ZzqqBG0HLzqC+SwPFzZ+hU2V47+SGg4G7OcEUl6TfD4O79WpOHx8cSxZYaUD9cWBajbif0N3SLggdC2/UAb3lZa+EJL6/N0CC3wZCFU53ebUpdkb5KVmRqtCVyjIJRRlli1Xcp9im8qd0rIPLLC/Kye0ISJj5kLNakQvy1cKYDVObu2MvGSJh1trtWmMqpYGyMJVcArSwGeX+oqCI3f3CG43G8Zn9RbLX9YhRRmKcUZAjeOkADAtp4qM+mu2Hb8q2lfUAtdIOUsK6BWcH/KDzcC0o8RvmXVtlazTLlpSAWpVatuaoUw851Nw1JCqvUJn4yoTLo0cZNwyGlCHWilBsYJ6HPU5bev04PqghfTZ0uzMejt1thRwGVKHh
#|cNY62nGUZasU1FslEiI1tE4jVD3gNI1pfr+4RHnHdlhJ7uN5tmzfyOIojMEV3h1Q5hRYdn8l5a4Mxjcq4Tqtm9IZYOR/FcAnUEsadXuOgNo54Bdjl+gQwugmVLsOXFjBUdE9VCb/uH1RnYi9DAGlmK0C4TEDH5esSvh8RVEtyWklQLw4PWfFa1SvpVqk9tSaKy2pBTRHj4mWMVJbKT5OLX2KK7B3jKqvigsUocIfx2FIRSegw0XyBbhO+nSKE0toGDTMp4rIn1rjJr+c3aqeip5Gb6nKhA1CE8tZh44UbI3HAJ3Z55VzWvKEorsHZcbHvsa8L5S9u30wsl8wg2FXlgSz9CRPeZt9zIPNUmI0oMx6syxLyB31z/BRTbW6okxnY2jIkn+XgpBLClwxmltk154y5A+NlWNZZiN0yhcFijZ6ElH7ZqkNH0yCtLpI4TQ8UqvSr5KFnor/PdOhvyUfYgT3Y1hCzHMHK6BDgSsTPWpLDUDpZ01GkSVp9+Q10bfN1YIdyZwi8lY1tJHcH1LG6WRTl0ZkmVr9nPpv1PFPzwN5tjrZgZ8MGTuMHbesBo0Rcd/Olpui9F1PnNt9OVW5MyoL7frPOdhqMPPCWeRQPN/h+Wr1uiYWjFXTjGSoq+DVfATvZkDAlz9N85vgjtBz4KOVO7Ab7NpDSUTgwML5lXvgXJj0XsIKiyDB7loBSTU2nhbzaVFU2rKPvso6SF2MdVUTxsfKSfAnykHILOXr7MKniFlW2sDnFyd2xkx02Ik9Tt/x7moh4QXxIOE8hizy40zGf4gkhTeSq8JJdEr5D2PKMKBCUi1nJ89n05NyjgSVmTmHTTaDtiNkfIlsSe7kJRxqHsU9FAsVMUaRHUis0RizeEN30L7uD35jLbQ5oQCjnDdasdwSQdHiq6hjNKWyMzHPVdd4dHJSXoIF9Ibppvn6h2lfP3LIUlQtwBuJo1o/IEk4nJthsZGNzC92bgHZaJSvoFgpH7rHyc+JXVeZyCUTuGdU8tUB8MLSmi9XuNY8
#|J0kmrhJVUrOUotnJ2gI95Tx+3G7e9bSYXgCPfWPnDecunx8sZ6bf1QlGeoVOBX9Vv2TNYG4bmC9y4/2ar5d8C6H03WZMXG625bix0NoH2kfUGIavhfGugETD4JDwUBNoa4TJWAsXEyfrE5OQYw4nyHgPGruESgDBKWJBTmmbyeCI4tNj++9fvMENVPBNwlmjhcpNrvKYY2puSuehPR89WqLY+xGZBsEPhJkHj9q+SuXvUJk5xGSLbLEI5ZE3gt+4vaFJdLzhrUK3Ge0/Aph5mcGajL0J9HlDGZX1fQIbhDpbQCltSYOplj/QQueoF8JkIdQeXEhgaBheAXAaeZsZ04zFEoaSjZWtFnLvUOI9WhPd7RHFe7s38M5acSvpRl4L/h8n7fPI42/f8zf5lMQ9/eUlfunnzVZParVaR/hxtSyowSTmOuqltNSilz15+VJ13ZZGOvSFL/JvCmoH2oeWknYLv1zA+r3MP3K1tqrFo5rlN/i+3cUOIg/+UhUMOVJs3o42VIlqtKnC+GqzlddHPaqSQI0HZQukMhoSoZYkGUj/vl1gtrcikFe5PFqADTnJDubxi0jwfw4tmKez1vl56PBv4iHnyB6LVFLcKv40YnlNK0LBTCvC0cMfRP4B2XrB/hqoMQch2YsNrEFFVwvKTSPaYHGAW24GxhwuQpQq0FytpYzHsIf8F/h3nt2SD6P08Foykkeb5QzWA0YwvslnszcFvGtFqFF5B6NMuBt8fI9ic7Yhp8MSK9ETW1Lw71HBf1kchd0tlhtKa5yNt7SxM8udEIl77MP4FgUKwf3IMPmWnpuN6jAIdflaS2Zn75Y3aStSmXyAXJPt2yWawmF6TDgg8DOgL/whGkjHMVrF5ZvNTBvySkcE4T8iFUtL2aWKmJdIq0iRfEimWTs9Nss1RQ4hovRO+7B/OKiROrqiZxkw4JGaToQEleEdjTfRBRwcpMu20wtgIlu5frWGZUknq7VVcw0s/IyaewbNlVTjyGpCB5St9wRe7+9TyRPl++Tp
#|gDJ6eJhTHOvUtPDca5o2npfamC5MG81SI0rSLkoCJ0cAbqVAzZ7jXVpK1yLGPZW24IdEHyhijbrwW+GtFQSxiBFBU/8lnX9yNo9jf4gopBGI0WdYwRhnbNn4GlEzcMPN7FQ4sCDYBOnBJxTwN1VAcyW6U2Llk7TnCpEbac+VF483KRBx2NKpQlbeiOkmFlJ5YJlS4M1XS5XZ1hGv1sWmabbJSbvdCu8Y6kMFq/d6AxvZJVUhwBWxIkKNhk6X6vSl44je3xdVsbabD/TxAtqnYr22lndofYcmTNqN9Tp8DrCQIyi8wzWWpX2w6pABnt2JvksDbkB9PCBxEzXp58tnMOPV/Fl/6NSgdq0NDY8Rlf8et7PezBJyNXQr48B459J2olpNKVpb5eGRKZ9gwHSk8ff3+j0NGb8IoYc1tnYK3NByCilSwvgqkNT301NSlQztVgiVVIETWB85YDBoNbykmNXqs2+1/cBtAwwaAgS1nZvwLgKoI6OA9Ev/smChEWK5TqF4k2Za/iwLycwT08OmPL58xsBpWidKeDDeNDax5kOeAb8jBl7QxUEvaibawotdWoVumPVXryLp5vsSUS8vqZAyDHppIYJupcmo4NZSILTPQmf69NBIgyROOs+4B4ZPCDA8COJWv9fYxIp3OyDTO4taPOUqYrdn0Og5gCOkn2mrRJAwzFwq+wP6MANh9f7NOsPVpYcGFQ5rqZPZ+2aXN1OqYJUnhBOW4CRFwqXBqRgFQlJj6gInOAfbPLPOZiwD3JfuXB0vcorzKY8LH4qpvIDBPKkh6pR7PGfgw4AkVjIWO4cIhtxHe9S5IvX6VNEn7Dzm+Njs7DObGYLokF4DF1VBTQagyAS9vggfBUgR+HgVM3jByO7QYqIInA/1zeDVklrhpW7p4+OveOfEyyeyg5RJUW5Csb+rLeRloS1h2HEfflxohiyax3ynL/CIErbXPXscCACH94Ha+0Jer6YNjY/39/ZrfbDtOsMs5c9lWqJMUkq1N9zFc6jSwuHUDuuU
#|NtacQR8O5uWemCuY81/HvhK/ajbpkbY1SVa7NzlqhU34Z1AepzkQ6pvTh41T007oLVEu8wKuLeldHMeFui3Rg6zVQ4TbeUB7mp2Fmkk7jEb5FMEHVHugSipmSF+odq0+7DCDI5HaZJhkDrmfgUUGscXwJC330AR2LBH1u3Vd0Dwuz8nkiKG9TxEpUt415Ktfgz96W7E1lCK+D3YwJGluKLnOtcTC8sgy91YBvtycSYyTnkFbZyxTfetH/j+i9wdOzDsgUy/MUclnGX6cmo+YzOC3fy9CU+IllhhLCfikW6AekJ9S7cNr+Pjb36gubgHVNn8Ifvubbhl5L9Uu96hqUqvqGIOv7KfFL7xgLvWFDYTvL+F2ik+U5oFHDXyFrrgGuk6TOqCa1LrmBaDUd+up3ADoJaUzwUYECbADBIxgIn9+cm7nOSXRAicqB/zZULZQWgNLU0Zp4fDraYBeDyyJYs87FnuHp/yDsBV4K7XF+Dkc+HKUjJVCg3KYfS68jMkyw4k0VZYZDkUJI6mmmNFpYzifTLbY7nnKYhYD8NAkfB33CB9NkCNJZKJTUpSDC26+I2MVsb3iU9IAEsaDsLMzoqIYJXTvZDqZIcb7kVj6FOUfYyZheVyP87PkXHIcokG6ed1Wr20zJvpUsRovKxIc6RBrMSOdJjh1/dUitLClQMtsVBJdwoqkuvT+fpUs4DvHu63MqKWJrRgstukOWx1TikxWvl9QcI70y9KR1dnmGF2pNp1++tQyGTJdo+7X7pQMrQgUYamlksllnX2zCnr6jsXlgFvwS+vzRDmrR7RDy62Ki4+PLq5H/9RKg27yPuwqjF9KhTfT1a6RizZZC/y9aq53TED9kjQpLOeG10qDNI+9/76cLsoqmViDAAt+rZSAerAEnNV0Uf3CK6HzZN7fIxYZeOarN9MF5lIttQUf3s7c97UtKYHA07IpMulxmS91m2Yu02oWd0nN+JS1weZqZfYQG/GR8yf+LEqen+oziSf1JEV5WVVlo6ETSnmfPqUy
#|GluNN7G7xk/1OCyPDLER2zCHfLWCxS0LaU79D0A3HD/lv//L/4Fy2OupmJsZyYyYELFH+Zq2NEpdBzzvU/+lkeFkpOVDBQV91vMWi+wZxvKHbWvTIKCKihIZwJUTYSNtNEea0F1rzahlDS6RgPs7SyBP5nwN6PMuiihcHkb/QF9r+ItIoZcnW61m2zJakTpODs7yMGAPU0Ml5M+JjBbE6pZXmq3BoCLC69T/czal9cMLkKoHIKdWT/0XOCDa2bRn8ZDgvYyLIpPhUlPkatQlqgC6gNavmjZgwVi8bypREU/999KxRwCgnlD7p7hEdKbbImnR5ahj1HdqU8bYCsyYbXCqyN3LbE9d33GNUPf3cBoZQT/MZEFPrOaEiaAqsobUbbJPuTKeiIlLsO2g1kgdU2N1V0UFfHuAnihjVEffoxXx/U1WkH3e/WLJOsX7zXLpzaYonjqYxgj6gK+t4Sn/Hfi+7dsFtxo98ft7bURwfy8jwsnWb0tS7Rl9K5IttVUVradJSurDQLnAAxjVBURZlGQbb2wxmKpeoI3CSj7Vp/7XfFJkVmc2tGUcV4UhMgryhQE9bZ5ZjnE9tOENQkR9g9/TUXkr2AVs0xHVAL0D+i0eu9pIR9NSZb2hKgQa6LCx9Vq4XKNmw0Qr6zJi03laGzRUOMopxuuZzk/hrARGdYl+TKq0KYUCiEU+q7IQp/6f3n8NIPvztPnd1C+7+VG779WW8wdq6/gvLW2xP5DWG27QSF1g78Rovu3okQgwydJkQslSaFeclMqQTpw8Fvt+cbncs7JJujnSlUe44hvG+ezVdGGvPUymRKHtheepZtekfh/nc/SapkdiV3D2zpLBQiP6BkW03jjxky/R3ytFvSfezmP8odKN4xfF6FMIDflshdGwYlsMdcSLoY7MMbQicwytyBwmANMoW2lzI3TMN7pUU4ZuYe/FH5TuFPqtPDcxSc/tzhpw3XBqyDP3TZcRVf3hiZ3WAIW+cq2wsoPgUYa7zBxDBClSY3KskmIogUrI
#|jLgS80PgqxsKq/tJWVLGdNsiePJv/YEFI0i/ZDnQPYh/aVEnA1+V1eumqxjzdGI7+BgOzZ2QGwgtd+96LxZ8ZHRBhtOcRfikDqk6XkLBuCa6qJrDDvNTzcdLBdt/peQPgGYqGXJK3g0agxGbHPvuYtPQ1D7kXTl3w1EXlSGe+gweX44wquDsUJn7qf+tGNbQ+JHrMDI8uuWx9gb4GDjDYJy//V+/oXRM5AdarcESPjywKCrWgELxnPEgz/VhQl6BLtm4nG+UgsAiPng9HC1rLoEl3z/HblX7AKLVqHYClMbZDdDrt7xeEho6B7fm2gHhbVqfSVcUHrJaiISCpVKrDM1mJdx4zSUC+QY/sg553cCoKFPUeFQoh9y//8u/+QPudVREHZzKT/oMUPLcSn0t6K22oj6RWy669qpRMI9RHYoWs3JyNllRJo2V0vIeStd0bT5GrdBuDZi3uq4xyP+bOkjwB4TFgec3+N3NEq5A/HJeOKfkmzJ8a3hmatxSFeHZ5LbEWWvNmWg2gqaE+o0KMmKq2d3fya4ZqE2jDVaYJ5+ZdxjMatdefDizejwfVnqkMPGqNtTL1ygjRJ4S6CTlO0e3YqUnbpCXL1068K1odAkEZRqlLTCqjmvK71d7TCttgmAb9n5FTL9VgnWdPAC51dSYFOBVmiz2UfxI0tv6TriVL75ax4pvlVyY3NL7K+hqXdr8T3V6is8UlGJDk7XwEaNtCUVkc/SWRX/oukRV7Jc5QPeHNcZsLFzeeHl5iUe/8cuwY5aVeQHyojB8k3PGhs7RZ4/C4RLMqeUGdHA43qFVykqxgHc2v95DgM+OiAg2qxnQWQCF/5r6RYqARGq/R5qcRZpURaUl074FzmiRENRveRUQtLIGtpX+Dg8nd5lUEC44bZY3xa5sOahVbnIRkSo2SMgrr5Rhf7CKpjpEODLLWLsxfZ5qjrgc94qXWdoEjDtrnT+Xd9kmaCYhvAgdXPAkiByr1FkAxtkrDdutzZ30q4imYF3mR1cbQMrU6f+0
#|3HOz11KRZthKqjxceoSCOGxuUQbLwZsYGR3PCWshKCxjANeu9SZC7wPeDfY1hBNNUQk34ySlQnQ+mKyTHNQLn+7vn96U8pAKt47hFU1KynYkAaDGpBV4O73NZ++wyP19otPNUV/UHNAe63SiV8+oxfD+notx9245ficFlYe3aXRXk0O7xZ3tuYfCaHMrsIEtRrvpdhP4bfHdgq/Is33Q8V+piQgDKOlf0C2UIkc8ym6IH28s0Lv5WdOnuHz7+xVXEfs8iti61Maw0xjwBnjCUv5UbOw0GXT6kjmVOm72KGMqfesMkp7KlcrjaQbyod3XlqMwaRLyL4vT9qDnErQV+ebTWELz9hrfohHZ6dnqrHN+PoA/yXm0OmujJTL6y8OSkn1KKI3rjcbPVgJAdHRnUmyVREIoRS0IbtPr9MROH3rQbl4/s/KbhgdB+1ml2m26SU84ZSob5WzCZ1YK1fAAN6+14BgW92WGZjjnvLx4AtF+YoUV7huEohN9QPMqOggPcz2GxUGV7j/mduh2hOD+vq4ZWsTOea+jfMBYMP7Ge4yukfpfjbPLfj7yh+o9YSAly9wGpnZkpgrvm+ZD0y6lbUvcoTrHDHJzugZxRvrJdwKU4HiWWCNpr269H1CluoyA7C6KZpGvp5c8ZGz7xWz6cZH6EsrjSd0se/3D9tERV+F8eXr+h3lPR2opYedZUzCtFfGP8woYkYcIriPKg92LMNxUo8sLfpF/nC7eAiIG/Iw6ig9LBdrr0KAFvKWxW695jIET4EulE/s5bQ1/fp72hj83GmEp/M1tyla3TTR0e/ZzOHTG+TOw+//7X/3Gzw0ftek/LG/8aHXbgPcJZjOUXd5Ijpx+6dYzwownZY0e7F1fhfxWN2v/TZ4VV2sNUlY9XOZwR6xITqkBsp1SlcU6gc08/HL87eriHeed/MJ/DN4tgGqrHtitGmA7lmt4lgI+zKIx7OR8rDXuznbmb6dJfDhox50Khsln/6vjdr89QgPRr1qto9HxoSCjRSqk6Fkv
#|6gI1PLfiH1CsO2NLVJ5uCXdtemul/lidwVTOU0VU70yjOjfoQxWbkEkKo9U23TJFkUG2BtycIryqD2xTxSPEqmRzenLUCq0lWd1CexIo1loWeW1ZfKbYQpkouFsDrdiAjKL4i6IF3tWhgk0JbOBn65FGBqytZxR14h5s+vYzOkjefm+aCSRCt03CCU0Qlzvo9KJSolhv2zpLiC0ONozaHTNnLCDN1p/8UJqxLlHK6dMqOlquMBfIkP22V9qdlLPO6PbthMbLWbYOsmht832bSb7J0kzN9SA5shPgniWdVmPNHwtg36h0GMHbprwdLQt5e+5MkHx8+bKnstsW1x9TX+VLHd1iwtTWnjfayg/MoJr0dQrVy9bl0WWGiUwfq3HcN5lTvxp38n5+XM6dmrRVm5xa9eDEt/MzZkBQs+edPvzbSJOWcySf3Ubb81TBLdHYDjNpWFNh9cVmOvq0R6P0G5SaDMfpN8ieaE2pyLI/dFpAKvpAKjBtsxoJopPbImowAD33ds/ZSmEror/mccuDEvhfaMGk3bq4uDisSzVrw6c+uayMrzo2tAzA5LwwGLNg7Xa33z+2F0zgQtfPPar4abG8kJUutY4ng6pBhlN7npo7TP24t0exvJrAKUyWUH8ODBAmivvw4t0fv/3w/AA/nnAj2I+cIfkYRgfkrYlho9O9TttpNOkc7WhV2vvM+LCjuZx3bsP9wy9omNV/dK4abRb0VqPpM/tIpW5mG3ra+ctCXQJUUizg8yVoqLHeEXjUB0zMylJRNa1ScaXNe0EMgcgg7ei03MqgJPww416PUk1Wnx33tVh1PapItwUl8cTJ1uts60cBFHuWHeC8OCP3elQ2zJiO2ScxWpN9xtmZjxjnR1l03EcLRkZcvCBZsfcQXIdH5+e7tz43Sc7+KDlxBzq69aPbXd9g2NvQznwsI1Bx/MgLejrDWHhuTHjb7u3UF2dpgCxz/mXdYjZTAZm9u3JIcisHkh9aSPe5DDmSTdlUmGTFIxWqN//UqgsU4Guk
#|KXCKcRaDd1qsVpMtZx0TS73m+/pB282cs4aL0Qr+5fsopxlXPkJO7pykbQ2qtFccIQAagPN9cpMt2lgdU7c/g7PwQPEAKtaNCTphza6UaKrmA+UW0uvE0Rd4NCrhnWlegkQsSeUMwCGTRpXqpSaCd1mWasJ26WAvRjQgMdZ2UA7xcy0phtXXB3Yqt5wX89WrfDZm6XfA/i46D7cehmW9Vgp0Y7kdGMPNCiJZrjVSn48Uy8GmvLiSvopqArZ8N73Nx0En5HAdtspbGpwphfdOiAlk7PIPGg1sQ0E3NI4DoGaiYowY+8FHiuvSoja3UyNWlew8H7u8xDyvFq1tqNqE2zQ3dDmbrurClrhNNIPKO+tskqAp7qxMUBI01PwvQ3ytR4koeuDOYSnUrsjhWY8SsV2mlp3b81d9UbRHib1TAfMdG1+QMJ0s4RqNnVFZVP1qjPzpAgY9HXOKAibypaj/nGEaECt85BuF4OKx6PBP7sC/FPSsgRc7wMrGFS+m9O5h+GVG7ayMImNKZ3WAVnBPZHkZSrv0kNZWkPHZPSiXKhVNUaMI+WJFd/L9QehJkd/Z9jLVtXqi4u8Y885yHB0nyN8XA8Gyv7eM9PkqXHEXGH4JXqmhOkagbmyjismJPfnPIaxYR9VtCss7jaORkN0Y2YX86f3XFOlETEawzRmgX+Hlt1PWWSrnv8hbojVLMZmuqOYGFUqeSugUP8mK7WJkuxxmYwohhlox+647zskMhKLnokjsJT8HJo/31eUlfGd7ks16KyIfVsg8pRxVuJvwkPJc2dsdrUc0hvvVQ5rdZNMNp7TCseRr+uP4J2LB0Io77EnfjVQGGfNfXufoDrjhPJsPcJ0fTBj5nJRL6pGHGcCblBuDe8U4v/3xMvD/BwY/O0ltD1LRAqBqVEqzk1krggaA7V9P54Hl7SmgcYpCwYbjJnxJQModX57/5iM5FhGT8V+Foc8Ly7MdoH0HL9hxcZWtizzgpqinBAUdo2wzmtxVxFUeQ3rF7hYUJxMa4jxz
#|GBqymOBzxamY4pDRZJggnCRtdA92UED8WT3qOcjtKBUOMlh2UYjVlgEUxfblWz7nP5sppHLRg8I0vF5SspX6Pjh6H9Jyjdul9LOlbVAqy9kE31GHRC8Mp4bfgTezezOk3H6tlcFQC3N3pSltsTuVx2tIFOY9G24HZC8aDpVCnkDjRg36k9n+CmDzfHHFUaW0bwcL3QzllMssUk9n5ZkkUrRa9jvEMEYBbvZvcX1qBuDrdOE2dGSTIEZWdzIXDDQ6MjqVyn3Iik/q0md9ullPNxiFk7CJ6C7vZfOxBhVKw6CMmCpuph5DZfHxhKe1t+kf2f5wW4vsevqRwj2hOiWbxQIzrjPU4+YEnNBYcHeRXY3fYcicJOnBVol4p7yf/poPuq3j/oN1mcORYmLY9SZisFH2VgINOh7gHmVQB2HE8+YC+FsV+DO9hwKyvAMT85zhOHi7Xs6nBabQKpYz8igTNLVi7dQhJBozAMLiIIfOkqXuyYEFNfLaLg7uiUWuCZRFlNt20qvbopzi4p1yhocBYchBa20IZOKc9eie9My0yTSlhN+U7Hda8O7XGK5D0Nyo6kEgYIu4HW1LoYwxkHCmSDkxsIOVjJ001RiYdglM+4YD1DrbUJJ7yRxNEHQWS6wxEisNHH8OJTIGL6Ah0w923J+Niq6resWtI5SdgjNZIPiaQtmtc/IAUb4RCIUo6ergD85wMeK8GWt0xw0P8Cw6McdHRJ5/EVKUAQZncfrHmTw4Aa7RalOzGWJ9GoQxB3jDM7FRctFWGNGgo9oaJuN6atMPjKkY0H4PrHVR8uxp2hpOn+MAlFPetJF22qHnuPDbiAXsuwMRDP9vrV4pUXyVoq35T0B9ws2BxHXBNJo2oFuXPcBX9thCbgtQBmp0Smf0Qyikshbg2hqnQvswH+cjOy27QDKIi/MCf32jNzIQkFpUowox/QtFEhXOyPCH2i5diOtljqP2D7LVFC4W83wzWY4H/tsf33/wownRvWJw54tQtflhu0LBHnotTTkZ6cHP
#|xXLhP8CRDbdPzGjRLIBSwyVFsYrL8XawA4EiyXLBg+aHB4ungFHGy0+KlnCY0AEPGz+R/Ur44Dj1m684LtGUCjNzV0cOSommLAqMgh86XnWGT7hWGLtU/Dwsm+xZ+UfZscH2aXDCnNp3FvKXsPONep7lH+F4TXDqUCunaCXZZyUO8wouURty57WDYFt2gRWkxOiaAYeLkPQEcCO00XI6ThsNTnYaXeQfs0VNeDi8iL3guOd0J4tySpKqgWm5OTM6pHcoEedeWXwarbJFPhu0KSeriqkXZZd4BhsTNh12TwnK1YvT02YSxXHMU3io3we09dK7YjofaPe7CHflwNqaERx2A3MmPpxpNDgfVqNkKBx0d7VGa4LD09RA4v5+On6uMsY6/tj7+ybaDDtM2/RNJ5mdjnXjPAS2IDdkFD7Y0T9mM//+vhyWZjNZL288czw5LdmKc7E4ZelKbSk6KA2222VUkcr13J7Yw5PKoEnwsb/PSXrT1CBXWPEUUt5L3G1UwcwmYSxThprb0v9/y6MiA+YcdL1Ud39fI9VTsXnf3xdoBZb/zP39mSUptGS/Iv6z8r9yD+iN+B8J6C7LeXDgvQCGcJGNPgH4Zvn4IwWXWK68+RVN5xqjvFJM49nyBsO/bomjLNjEjfKzIBO6nI09DtVbXV0GXl3yaCyqraSr/n02p5uRlIbYqdjyE8TClPX61EoGQjFtCZzNbzoi57GT2Aww02lp36qF+0xs+tr7LbPY6hKrM7mzguz+Xuj6zvQtsIK7sgBUBJk1ZFYdG+pGbK5pROklkNVQn5NqF6TWLgjdtNV1d3iBSPngiD7l+YpoStWStzAbQeOB8tVwpk/JAfb3Lc3Ll0xcmgntQ1IBgYiUdZBa4oKnesShc2bviBJfAqczf5EHCGAdGuNA16LUlRFbtK06bOdj3ehUnDPW/sxqgsXb3riSq77eKZcMvPBINn6J1W0mU5FyGIFdBWT3NtnsU6GjWyuv92/fv+20cRtiENZNwaGfZU8u8g2mMNDx
#|uOGyCJfu+njcVn4WKwY2RsHOvAnG/No72PNQ6YkBndM9ipfy/82yi3iymc/2lL0Er97eyUspSERlH5iNoeWej6ZOzw8yuw8dZRvj1CNnunfy44ojq+tOOQ6SOOEWn5CGfgOn7jxHd59vgbASSNbbcjAAHVzbWyKxhRHxDEtWhwbk6Fqn1/LUx4DXy0WzGGFYIQlygUELVCjR2PuwtIKQr3OAP4En4qu592EC/W9Jnq1G4q6cGhbcDUSoiBiIInMOlq+W6M10tF6+3cIlY2FJJWLvG+omgz44HAELejzx+lY+8YpCo5s9hSkSGDB5LkmJQgIHmsNIkg00gQGKqVca7vHT8R7FRCoubK9vj73Gv7GeqDdu50Sbi2IAdtXH6oQPHwq+hDHFSwHMR8vVdve6x+5UnprFEypfNxe1fHpCMzQx2JOMBxp9yuPWTdXFhv8OBkQ7L/J+xtg17jmJ679USJ2NxxS0YLVGo4Exuo2RZOlqZSGnk6DBRknL777upGZPYfbbH5Tk1D5fC0LLI4xkZaH+pclbSfBAtubrzdcYgcTm1NRLPgMq6X6YwhsCjQviCChca5jfx2XJwWHy0riSCyMYx161zMFs+hJXXvYDs9syctaS7EIxwaymXWRzGuIPy813aHJCB6EfcnYbWIqB5zc0exT1eihiELtvOeY0PBWvIEIyWS2FuLJk5rFyLJGjtLUYroQUj6VwaELrmYB6Q0euSb07tiBXBcqPbCs1oNBF+p9Yx6HD0lBA6xTbvL93WHdzcOvW7cRPn3HqI9Kgmn8kSZR9DgP7/oHCfGabiQfLsfQoJ5A3vqI8KBT35YpOp9j7YalSnwkvh6cEdLOewhnBK/xfJC1CBiubwSxIS/iYrOiOD+SB8Nl8R3gItbzNUk2gvLfuBkG7xavh2kn2oZnxqgmDMXhjhbsfUW9VDj7UGDU0fQn64djEj6zaA4IfmoCWpYXHCgP2T39Vg+CMRLYPHXZkWTLTt/fAjVyWZUBctU4S5GwbO0UcvotM6Mok
#|aQ2SHooWnzw/4IywJ/AL1w//IkN18uT/Acj2uC5c+gEA
