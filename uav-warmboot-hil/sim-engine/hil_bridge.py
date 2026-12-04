"""THE ONLY FILE TO EDIT when the firmware's packet format changes.

Translates between neutral Python frames (SI floats, numpy arrays) and UART bytes.
Everything wire-specific lives here: version/type ids, field order, units, endianness,
CRC, framing, and the serial transport. Nothing else in sim-engine knows what a byte looks like.

Source of truth: uav-warm-boot-recovery/README.md, "HIL sensor protocol v1".
    decoded frame = header <BBH> (version=1, type, length) + payload + CRC-32 LE (zlib.crc32 over header+payload)
    wire          = COBS(decoded frame) + b"\\x00"     (the delimiter is how the MCU resyncs after a reset)

Status per message type:
    SENSOR   (laptop -> MCU)  RECONCILED with firmware README v1.
    ACTUATOR (MCU -> laptop)  RECONCILED with firmware a8f068a (HilActuator_Encode, HIL_LINK_CONTROL=1): header
                              length 38, seq u32, motors[4] f32 FR/RL/FL/RR 0..1, quaternion[4] f32 body->NED,
                              boot_path u8 (1 COLD, 2 WARM_FULL), flags u8 (bit0 = controlling, bits1-7 = boot epoch
                              mod 128). Sent every sample; motors apply only when controlling is set.
    COMMAND  (laptop -> MCU)  RECONCILED for test builds (HIL_FAULT_INJECTION=1, firmware a8f068a): `<BH>`, length 3,
                              ids 3 TORN_WRITE, 4 COLD_BOOT, 5 SOFT_RESET, extra_down_ms must be 0. Ids 1-2
                              (watchdogs) are not implemented in firmware yet; default builds reject all commands.
"""
import struct
import zlib
from dataclasses import dataclass, field
from enum import IntEnum

import numpy as np
import config as C

# --- neutral frames: the contract the rest of sim-engine codes against ------------------
class BootPath(IntEnum):
    NONE = 0           # numbering OPEN until the firmware test interface is defined
    COLD = 1
    WARM_FULL = 2      # newest intact checkpoint accepted
    WARM_PARTIAL = 3   # checkpoint attitude rejected; re-initialised from accel + mag ("warm fallback")


class Fault(IntEnum):  # 3-5 match firmware a8f068a's test interface; 1-2 used by the mock only so far
    IWDG_HANG = 1
    WWDG_OVERRUN = 2
    TORN_WRITE = 3     # reset before publishing the next checkpoint's commit marker
    COLD_BOOT = 4      # clear both checkpoints, then reset
    SOFT_RESET = 5     # reset right after the next committed checkpoint


@dataclass
class SensorFrame:          # laptop -> MCU
    seq: int                # starts at 0, +1 per sample, continues across MCU resets
    t_us: int               # microseconds since simulation start
    gyro: np.ndarray        # rad/s, body FRD
    accel: np.ndarray       # m/s^2 specific force, body FRD (reads -g on z at rest)
    mag: np.ndarray         # uT, body FRD


@dataclass
class ActuatorFrame:        # MCU -> laptop
    sample_seq: int         # seq of the SensorFrame this output was computed from (firmware README)
    motors: np.ndarray      # 4 x normalised 0..1, order FR, RL, FL, RR
    est_quat: np.ndarray    # MCU attitude estimate [w,x,y,z] (needed for the Attitude Drift metric)
    boot_path: BootPath
    ctrl_active: bool       # firmware's `controlling` flag: False while alive but not yet flying (cal / re-init)
    boot_epoch: int = 0     # flags bits 1-7: increments every MCU boot (0 after power-on), ties a reply to a boot


@dataclass
class CommandFrame:         # laptop -> MCU, test-only fault trigger
    fault: Fault
    extra_down_ms: int = 0


# --- wire formats ---------------------------------------------------------------------
VERSION = 1
T_SENSOR, T_ACTUATOR, T_COMMAND = 1, 2, 3

_FMT = {T_SENSOR: "<IQ9f",       # seq, t_us, gyro[3], accel[3], mag[3]          (v1, 48 bytes)
        T_ACTUATOR: "<I4f4fBB",  # sample_seq, motors[4], est_quat[4], boot_path, flags(bit0=ctrl_active)  (38 bytes)
        T_COMMAND: "<BH"}        # fault id, extra_down_ms
# Value of the header length field. CONFIRMED for v1: 36 = the nine sensor floats only; seq and time are
# metadata. Full decoded sensor frame = 56 bytes incl. CRC. ACTUATOR's 38 = its whole payload (firmware 7975740).
_LEN = {T_SENSOR: 36, T_ACTUATOR: struct.calcsize(_FMT[T_ACTUATOR]), T_COMMAND: struct.calcsize(_FMT[T_COMMAND])}


def _flip_crc_bit(wire):
    """Fault injection: same frame with one CRC bit inverted, so the receiver must reject it as a CRC drop."""
    decoded = bytearray(cobs_decode(wire[:-1]))
    decoded[-1] ^= 1
    return cobs_encode(bytes(decoded)) + bytes(1)


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for b in data:
        if b == 0:
            out += bytes([len(block) + 1]) + block
            block.clear()
        else:
            block.append(b)
            if len(block) == 254:
                out += b"\xff" + block
                block.clear()
    return bytes(out + bytes([len(block) + 1]) + block)


def cobs_decode(data):
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            raise ValueError("bad COBS")
        out += data[i + 1:i + code]
        i += code
        if code < 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def encode(f):
    """Frame dataclass -> wire bytes (COBS + delimiter)."""
    if isinstance(f, SensorFrame):
        t, body = T_SENSOR, struct.pack(_FMT[T_SENSOR], f.seq, f.t_us, *f.gyro, *f.accel, *f.mag)
    elif isinstance(f, ActuatorFrame):
        t, body = T_ACTUATOR, struct.pack(_FMT[T_ACTUATOR], f.sample_seq, *f.motors, *f.est_quat,
                                          int(f.boot_path), int(f.ctrl_active) | (f.boot_epoch & 0x7F) << 1)
    else:
        t, body = T_COMMAND, struct.pack(_FMT[T_COMMAND], int(f.fault), f.extra_down_ms)
    frame = struct.pack("<BBH", VERSION, t, _LEN[t]) + body
    return cobs_encode(frame + struct.pack("<I", zlib.crc32(frame))) + b"\x00"


def decode(frame):
    """Decoded (un-COBSed) bytes -> frame dataclass, or None if version/type/length/CRC fail."""
    if len(frame) < 8:
        return None
    ver, t, n = struct.unpack_from("<BBH", frame)
    if ver != VERSION or t not in _FMT or n != _LEN[t] or len(frame) != 4 + struct.calcsize(_FMT[t]) + 4:
        return None
    (crc,) = struct.unpack_from("<I", frame, len(frame) - 4)
    if zlib.crc32(frame[:-4]) != crc:
        return None
    v = struct.unpack_from(_FMT[t], frame, 4)
    if t == T_SENSOR:
        return SensorFrame(v[0], v[1], np.array(v[2:5]), np.array(v[5:8]), np.array(v[8:11]))
    if t == T_ACTUATOR:
        return ActuatorFrame(v[0], np.array(v[1:5]), np.array(v[5:9]), BootPath(v[9]), bool(v[10] & 1), v[10] >> 1)
    return CommandFrame(Fault(v[0]), v[1])


@dataclass
class FrameParser:
    """Byte-stream -> frames, split on 0x00. A partial or corrupt frame (e.g. cut by an MCU reset)
    fails COBS/CRC and is dropped; the next delimiter restores alignment."""
    buf: bytearray = field(default_factory=bytearray)
    errors: int = 0

    def feed(self, data):
        self.buf += data
        *chunks, self.buf = self.buf.split(b"\x00")
        out = []
        for c in chunks:
            if not c:
                continue
            try:
                f = decode(cobs_decode(bytes(c)))
            except (ValueError, struct.error):
                f = None
            if f is None:
                self.errors += 1
            else:
                out.append(f)
        return out


# --- transports -------------------------------------------------------------------------
class SerialWriteError(OSError):
    """The driver accepted fewer bytes than the frame (write timeout or short write)."""


class SerialDevice:
    """Real STM32 on USART1 (921600 8N1, no flow control). Same write/read/tick surface as MockMCU.
    `ser` lets tests inject a fake pyserial object."""
    def __init__(self, port, baud=C.BAUD, ser=None):
        if ser is None:
            import serial
            ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=0,
                                write_timeout=C.SERIAL_WRITE_TIMEOUT, xonxoff=False, rtscts=False, dsrdtr=False)
        self.ser = ser
        self.settings = f"{port} {baud} 8N1, no flow control, write_timeout {C.SERIAL_WRITE_TIMEOUT * 1e3:.0f} ms"

    def write(self, data):
        """Raises SerialWriteError on a short write; pyserial's own errors (SerialException/Timeout) are OSErrors."""
        n = self.ser.write(data)
        if n != len(data):
            raise SerialWriteError(f"short write: {n} of {len(data)} bytes")

    def read(self): return self.ser.read(self.ser.in_waiting)
    def tick(self, t): pass


class HilBridge:
    """What server.py talks to. `device` is a MockMCU or a SerialDevice."""
    def __init__(self, device):
        self.device, self.parser, self._seq = device, FrameParser(), 0
        self.tx_ok, self.tx_errors, self.tx_corrupt, self.last_error = 0, 0, 0, ""
        self.rx_bytes = 0                # every byte read back, valid or not: 0 means the board is silent
        self._resync = False

    def restart_stream(self):
        """New flight on the same port: seq starts again at 0 (a new Phoenix stream), the parser forgets partial
        input, and the next frame leads with a delimiter. Counters stay cumulative."""
        self._seq, self.parser, self._resync = 0, FrameParser(), True

    def make_sensor_frame(self, t, gyro, accel, mag):
        """Stamp one sample with the next seq. seq belongs to the sample, not the write: a frame that is never
        sent (lost or deliberately dropped) shows up on the MCU as a sequence gap, never a rewind."""
        frame = SensorFrame(self._seq, int(round(t * 1e6)), gyro, accel, mag)
        self._seq += 1
        return frame

    def send_sensors(self, t, gyro, accel, mag):
        """Stamp + write one sample now. Returns (frame, ok)."""
        frame = self.make_sensor_frame(t, gyro, accel, mag)
        return frame, self.write_frame(frame)

    def write_frame(self, frame, corrupt=False):
        """Encode + write a stamped frame. True only once the driver accepted every byte; the caller logs the
        same frame object, so capture and wire carry identical seq/t_us/values.
        corrupt=True (fault injection) flips one CRC bit, so the MCU must reject the frame as a CRC drop."""
        data = encode(frame)
        if corrupt:
            data = _flip_crc_bit(data)
        if self._resync:                 # a partial frame may be in flight: a leading 0x00 makes the MCU drop it
            data = b"\x00" + data
        try:
            self.device.write(data)
        except OSError as e:
            self.tx_errors, self.last_error, self._resync = self.tx_errors + 1, str(e), True
            return False
        if corrupt:
            self.tx_corrupt += 1
        else:
            self.tx_ok += 1
        self._resync = False
        return True

    def send_fault(self, fault, extra_down_ms=0):
        """True if the whole command frame was accepted. Serial errors are counted, never raised."""
        try:
            data = encode(CommandFrame(fault, extra_down_ms))
            self.device.write((b"\x00" if self._resync else b"") + data)
        except OSError as e:
            self.tx_errors, self.last_error, self._resync = self.tx_errors + 1, str(e), True
            return False
        self._resync = False
        return True

    def poll(self, t):
        """Let the device run up to sim time `t`, return newly received ActuatorFrames.
        Other frame types are ignored (e.g. our own sensor frames echoed by the loopback firmware)."""
        self.device.tick(t)
        data = self.device.read()
        self.rx_bytes += len(data)
        return [f for f in self.parser.feed(data) if isinstance(f, ActuatorFrame)]


if __name__ == "__main__":
    # Bench check against the current loopback firmware:  python hil_bridge.py COM5
    # Sends 1000 v1 sensor frames and verifies they come back intact (exercises DMA ring wraps).
    import sys, time
    dev, parser, sent, got = SerialDevice(sys.argv[1]), FrameParser(), [], []
    for i in range(1000):
        f = SensorFrame(i, i * 5000, np.full(3, 0.01 * i), np.array([0, 0, -C.G]), np.array([22.0, 0, 44.0]))
        dev.write(encode(f)); sent.append(f.seq)
        got += [g.seq for g in parser.feed(dev.read()) if isinstance(g, SensorFrame)]
        time.sleep(C.DT)
    end = time.perf_counter() + 0.5
    while time.perf_counter() < end:
        got += [g.seq for g in parser.feed(dev.read()) if isinstance(g, SensorFrame)]
    print(f"sent {len(sent)}  echoed {len(got)}  in-order {got == sent[:len(got)]}  bad frames {parser.errors}")
