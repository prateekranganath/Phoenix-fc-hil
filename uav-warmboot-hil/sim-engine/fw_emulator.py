"""Python port of the STM32 HIL control path at firmware a8f068a, for hardware-free tests of the closed loop.

Ported from flight-app/Core/Src: freertos.c (AttitudeTask with HIL_LINK_CONTROL=1, optional HIL_FAULT_INJECTION),
checkpoint.c (two retained slots, commit protocol, CanResume), attitude_estimator.c (gyro-only propagation,
25 ms sensor-gap discontinuity), hil_control.c (HilController_Update, HilActuator_Encode) and hil_wire.h.
The actuator encoder is written byte by byte from the C, NOT with hil_bridge, so decoding its output checks our
ActuatorFrame layout against the firmware's. Pretends to be a pyserial port (write/read/in_waiting).

A software reset (fault command 3/4/5) is modelled as: RAM state lost, retained slots + epoch kept, reset flags =
software, the MCU deaf for BOOT_US of sensor time, then a normal boot. Not modelled: UART timing, the MCU-time
STALE flag (it changes no outputs), watchdogs (not enabled in a8f068a).
"""
import struct, zlib
from dataclasses import dataclass, field, replace
import numpy as np
from hil_bridge import CommandFrame, FrameParser, SensorFrame

MAX_GAP_US = 25000
BOOT_US = 30000                                                  # assumed reset-to-first-sample time (not measured)
BIAS = np.array([0.020, -0.015, 0.010], dtype=np.float32)       # firmware's fixed copy of Phoenix's bias
ANGLE_KP, RATE_KP, RATE_KI = np.array([6, 6, 2.0]), np.array([15, 15, 8.0]), np.array([20, 20, 4.0])
INERTIA = np.array([0.010, 0.010, 0.018])
COLD, FULL, QUIET_SAMPLES = 1, 2, 10
TORN, CLEAR, RESET = 3, 4, 5                                     # fault command ids


def _qmul(a, b):
    w, x, y, z = a; e, f, g, h = b
    return np.array([w*e - x*f - y*g - z*h, w*f + x*e + y*h - z*g, w*g - x*h + y*e + z*f, w*h + x*g - y*f + z*e])


def encode_actuator(seq, motors, q, boot_path=0, flags=1):
    """HilActuator_Encode + HilWire_EncodeShortCobs, field by field."""
    d = bytearray([1, 2, 38, 0]) + struct.pack("<I", seq)
    d += b"".join(struct.pack("<f", m) for m in motors) + b"".join(struct.pack("<f", v) for v in q)
    d += bytes([boot_path, flags])
    d += struct.pack("<I", zlib.crc32(bytes(d)))
    wire, code_i, code = bytearray(len(d) + 2), 0, 1
    for i, b in enumerate(d):
        if b == 0:
            wire[code_i], code_i, code = code, i + 1, 1
        else:
            wire[i + 1] = b; code += 1
    wire[code_i] = code
    return bytes(wire)                                            # last byte already 0 (delimiter)


@dataclass
class Checkpoint:                                                 # checkpoint.h
    time_us: int = 0
    sequence: int = 0
    generation: int = 0
    quiet_samples: int = 0
    q: np.ndarray = field(default_factory=lambda: np.array([1.0, 0, 0, 0]))
    bias: np.ndarray = field(default_factory=lambda: BIAS.copy())


def _quiet(gyro, bias):
    return float(np.sum((np.asarray(gyro, np.float32) - bias) ** 2)) < 0.2 * 0.2


def _can_resume(saved, s):
    steps = (s.seq - saved.sequence) & 0xFFFFFFFF
    if steps == 0 or steps > 50 or s.t_us <= saved.time_us:
        return False
    age, expected = s.t_us - saved.time_us, steps * 5000
    return (age <= 250000 and expected - 100 <= age <= expected + 100
            and saved.quiet_samples >= QUIET_SAMPLES and _quiet(s.gyro, saved.bias))


class FirmwareEmulator:
    def __init__(self, fault_injection=False, legacy=False):
        """legacy=True mimics the pre-a8f068a firmware (b8cfa1f) as far as Phoenix can see: boot path always NONE,
        no epoch bits, no fault commands, replies only while controlling, and no stream-restart rule (a stream that
        restarts at seq 0 is rejected after the board has seen a later seq). No checkpoints are restored."""
        self.fault_injection, self.legacy = fault_injection and not legacy, legacy
        self.out, self.in_waiting = bytearray(), 0
        self.slots = [None, None]                                 # retained: committed Checkpoint or None
        self.epoch, self.reset_flags = None, "power"              # retained epoch word; RCC_CSR cause
        self.deaf_until_us, self.resets = None, 0
        self.sent = self.segments = self.stream_restarts = 0      # counters kept across boots (test bookkeeping)
        self._boot()

    # --- pyserial surface ---
    def write(self, data):
        for f in self.parser.feed(bytes(data)):
            if isinstance(f, CommandFrame):
                if self.fault_injection and f.extra_down_ms == 0 and int(f.fault) in (TORN, CLEAR, RESET):
                    self.pending_fault, self.pending_fault_t = int(f.fault), self.src_t   # HilLink_TakeFault
            elif isinstance(f, SensorFrame):
                if self.deaf_until_us is not None:                # rebooting: bytes on the wire are lost
                    if f.t_us < self.deaf_until_us:
                        continue
                    self.deaf_until_us = None
                    self._boot()
                self._sample(f)
        self.in_waiting = len(self.out)
        return len(data)

    def read(self, n=0):
        data, self.out, self.in_waiting = bytes(self.out), bytearray(), 0
        return data

    # --- boot (AttitudeTask prologue) ---
    def _boot(self):
        self.parser, self.first_tx, self.pending_fault, self.pending_fault_t = FrameParser(), True, None, 0
        power = self.reset_flags == "power"
        self.epoch = 0 if power or self.epoch is None else (self.epoch + 1) & 0x7F
        self.boot_path, self.saved, self.restore_slot = COLD, Checkpoint(), -1
        if not power and self.reset_flags == "software":
            self.restore_slot = self._newest()
        self.restore_pending = self.restore_slot >= 0
        if not self.restore_pending:
            self.slots = [None, None]
        self.next_slot = self.restore_slot ^ 1 if self.restore_pending else 0
        self.generation, self.quiet = self.saved.generation, 0
        self.q, self.bias, self.prev_rate, self.prev_t, self.primed = None, BIAS.copy(), None, None, False
        self.have_usable, self.src_seq, self.src_t, self.seeded = False, 0, 0, False
        self.integ, self.skipped, self.rejected = np.zeros(3), 0, 0
        self.reason = "waiting"

    def _newest(self):
        newest = -1
        for i, c in enumerate(self.slots):
            if c is not None and (newest < 0 or ((c.generation - self.saved.generation) & 0xFFFFFFFF) < 0x80000000
                                  and c.generation != self.saved.generation):
                self.saved, newest = replace(c), i
        return newest

    def press_reset(self):
        """The board's RESET button: a pin reset (never restores a checkpoint); deaf until the next sample."""
        self.resets += 1
        self.reset_flags, self.deaf_until_us = "pin", 0

    def _reset(self, t_us):
        self.resets += 1
        self.reset_flags, self.deaf_until_us = "software", t_us + BOOT_US

    # --- one sensor sample (AttitudeTask loop body) ---
    def _sample(self, s):
        seq_delta = (s.seq - self.src_seq) & 0xFFFFFFFF
        if (not self.legacy and self.have_usable and s.seq < 5 and s.t_us <= 25000 and self.src_t > s.t_us
                and self.src_t - s.t_us > MAX_GAP_US and s.seq < self.src_seq):        # fresh Phoenix launch
            self.slots, self.have_usable, self.primed = [None, None], False, False
            self.boot_path, self.reason = COLD, "stream_restart"
            self.stream_restarts += 1
        if self.have_usable and (seq_delta == 0 or seq_delta >= 0x80000000 or s.t_us <= self.src_t):
            self.rejected += 1
            return
        result = "init"
        if self.primed:
            dt_us = s.t_us - self.prev_t
            if dt_us > MAX_GAP_US:
                result = "init"                                    # discontinuity
            else:
                half = self.prev_rate * dt_us * 0.5e-6
                a = np.linalg.norm(half)
                self.q = _qmul(self.q, np.r_[np.cos(a), half * (np.sin(a) / a if a else 1.0)])
                self.q /= np.linalg.norm(self.q)
                result = "updated"
        if result == "init":
            fresh = not self.have_usable and s.seq < 5 and s.t_us <= 25000
            warm = not fresh and self.restore_pending and _can_resume(self.saved, s)
            self.restore_pending, self.seeded = False, warm or fresh
            self.integ, self.quiet = np.zeros(3), 0
            if warm:
                self.q, self.bias, self.boot_path, self.reason = self.saved.q.copy(), self.saved.bias.copy(), FULL, "warm_full"
            else:
                self.slots, self.boot_path = [None, None], COLD
                self.q, self.bias = np.array([1.0, 0, 0, 0]), BIAS.copy()
                self.reason = "no_trusted_reference" if not fresh else (
                    "phoenix_start" if self.segments == 0 else self.reason)
            result = "primed"
            self.segments += 1
        rate = s.gyro.astype(np.float32) - self.bias
        self.prev_rate, self.prev_t, self.primed = rate, s.t_us, True
        if self.have_usable:
            self.skipped += seq_delta - 1

        flags, motors, fault = self.epoch << 1, np.zeros(4), None
        if self.seeded and (result == "updated" or self.boot_path == FULL):
            dt = 0.0 if result == "primed" else (s.t_us - self.src_t) * 1e-6
            flags |= 1
            motors = self._control(rate, dt)
            if seq_delta != 1 or result == "primed":
                self.quiet = 0
            self.quiet = 0 if not _quiet(s.gyro, self.bias) else min(self.quiet + 1, QUIET_SAMPLES)
            self.generation += 1
            record = Checkpoint(s.t_us, s.seq, self.generation, self.quiet, self.q.copy(), self.bias.copy())
            fault, self.pending_fault = self.pending_fault, None
            if fault is not None and s.t_us - self.pending_fault_t > 25000 + 5000:
                fault = None                                       # command expired (25 ms) before a checkpoint
            self.slots[self.next_slot] = None if fault == TORN else record   # torn: marker never published
            self.next_slot ^= 1
            if fault == CLEAR:
                self.slots = [None, None]
        if fault is not None:                                     # NVIC_SystemReset before this reply is published
            self._reset(s.t_us)
            return
        if self.legacy and not flags & 1:                         # b8cfa1f only replied while controlling
            self.src_seq, self.src_t, self.have_usable = s.seq, s.t_us, True
            return
        path_out = 0 if self.legacy else self.boot_path
        flags = flags & 1 if self.legacy else flags
        self.out += (b"\x00" if self.first_tx else b"") + encode_actuator(s.seq, motors, self.q, path_out, flags)
        self.first_tx, self.sent = False, self.sent + 1
        self.src_seq, self.src_t, self.have_usable = s.seq, s.t_us, True

    def _control(self, rate, dt):
        """HilController_Update."""
        q = self.q
        e = ANGLE_KP * (2.0 if q[0] < 0 else -2.0) * q[1:] - rate
        self.integ = np.clip(self.integ + e * dt, -2, 2)
        tq = INERTIA * (RATE_KP * e + RATE_KI * self.integ)
        hover, r, p, y = 9.80665 / 4, tq[0] / 0.48, tq[1] / 0.48, tq[2] / 0.064
        m = np.array([hover - r + p + y, hover + r - p + y, hover + r + p - y, hover - r - p - y]) / 6.0
        return np.clip(m, 0, 1)
