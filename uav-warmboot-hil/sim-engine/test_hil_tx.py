"""Bring-up regression tests (no hardware):  python test_hil_tx.py

1. Golden: the sensor codec is byte-identical to the version tested against the compiled firmware parser
   (all 3,801 reference-log rows + the first 600 live-plant samples, SHA-256 of the concatenated wire bytes;
   the live run is cut before the open-loop vehicle reaches the ground, whose contact model came later).
2. Sensor-only HIL path: a fake serial port that never replies still receives continuous, in-order frames,
   and the truth pilot keeps the vehicle airborne.
3. Short writes and serial exceptions are counted as errors, never as written frames.
4. Pacing: overdue frames drain no faster than TX_MIN_INTERVAL_S, keeping their own seq/t_us.
5. Link tests: skip / burst / gap drop or bunch exactly the intended frames.
6. Closed loop against fw_emulator.py (port of firmware a8f068a): its actuator bytes decode exactly, the STM32
   flies the plant, and the HIL fault buttons produce the reactions the firmware logic implies.
7. Warm recovery (firmware fault commands): soft reset -> WARM_FULL, torn write -> WARM_FULL from the older slot,
   cold reset -> controlling=0 and a crash; recovery counted only from the new boot epoch.
"""
import csv, hashlib, os, time
from pathlib import Path

import numpy as np
import serial

os.environ.pop("HIL_PORT", None)
import config as C
from hil_bridge import HilBridge, SensorFrame, SerialDevice, FrameParser, encode
from hil_tx import HilTx, parse_tests
from plant import Plant

GOLDEN_REFERENCE = "2c63a8d22c47cac68f257197bbfa83fc3172b01afa51e4a62ca5bf19a7f18e99"
GOLDEN_PLANT = "54c16ddb96f05863d166dae6ace6fe5197de06fc17c56181f911b0fb1a465ef1"   # first 600 samples (3 s, still airborne)
HERE = Path(__file__).parent


class FakeSerial:
    """pyserial stand-in: never replies; `accept` bytes per write (None = all), or raises `exc`."""
    def __init__(self, accept=None, exc=None):
        self.accept, self.exc, self.written, self.in_waiting = accept, exc, [], 0

    def write(self, data):
        if self.exc:
            raise self.exc
        n = len(data) if self.accept is None else self.accept
        self.written.append(bytes(data[:n]))
        return n

    def read(self, n=0):
        return b""


def test_golden():
    h = hashlib.sha256()
    with open(HERE / "logs" / "sensor_reference_log.csv") as f:
        for r in csv.DictReader(f):
            v = lambda k: np.array([float(r[f"{k}_{a}"]) for a in "xyz"])
            b = encode(SensorFrame(int(r["seq"]), int(r["t_us"]), v("gyro"), v("accel"), v("mag")))
            assert len(b) == 58
            h.update(b)
    assert h.hexdigest() == GOLDEN_REFERENCE, "reference-log wire bytes changed"
    h, p = hashlib.sha256(), Plant()
    for i in range(600):
        p.step(np.full(4, C.HOVER_THROTTLE))
        h.update(encode(SensorFrame(i, int(round(p.t * 1e6)), *p.imu())))
    assert h.hexdigest() == GOLDEN_PLANT, "live-plant wire bytes changed"
    # send_sensors() must produce exactly encode() of the frame it returns
    fake = FakeSerial()
    frame, ok = HilBridge(SerialDevice("FAKE", ser=fake)).send_sensors(0.005, *Plant().imu())
    assert ok and fake.written == [encode(frame)]


def test_sensor_only_no_replies():
    from server import Sim
    fake = FakeSerial()
    sim = Sim(SerialDevice("FAKE", ser=fake), mode="hil_sensor")
    try:
        for i in range(400):                      # 2 s of sim time, pumped on a fake 5 ms clock
            sim.step()
            sim.tx.pump(i * C.DT)
        frames = FrameParser().feed(b"".join(fake.written))
        assert sim.bridge.tx_ok == 400 and sim.bridge.tx_errors == 0
        assert all(len(w) == 58 for w in fake.written)
        assert [f.seq for f in frames] == list(range(400))
        assert [f.t_us for f in frames] == [5000 * (i + 1) for i in range(400)]
        assert not sim.ctrl_active and sim.metrics.snapshot()["t0"] is None
        sim.command({"cmd": "iwdg_hang"}); sim.command({"cmd": "reset"})   # ignored in bring-up mode
        sim.step(); sim.tx.pump(400 * C.DT)
        assert sim.bridge.tx_ok == 401 and FrameParser().feed(fake.written[-1])[0].seq == 400
        for i in range(401, 4000):                # 20 s: the truth pilot keeps it flying near START_ALT
            sim.step(); sim.tx.pump(i * C.DT)
        assert abs(-sim.plant.pos[2] - C.START_ALT) < 0.5 and sim.bridge.tx_ok == 4000
    finally:
        sim.log.close()


def _tx(tests=()):
    fake = FakeSerial()
    bridge = HilBridge(SerialDevice("FAKE", ser=fake))
    return HilTx(bridge, tests=tests), bridge, fake


def _frame(bridge, k):
    return bridge.make_sensor_frame(k * C.DT, np.zeros(3), np.array([0, 0, -C.G]), np.array([22.0, 0, 44.0]))


def test_pacing():
    tx, bridge, fake = _tx()
    for k in range(1, 6):                          # a stall left 5 frames overdue
        tx.enqueue(_frame(bridge, k), np.array([1.0, 0, 0, 0]))
    sent_at = []
    for i in range(200):                           # pump every 0.1 ms for 20 ms
        n = len(fake.written); tx.pump(i * 1e-4)
        if len(fake.written) > n:
            sent_at.append(i * 1e-4)
    assert len(sent_at) == 5 and min(np.diff(sent_at)) >= C.TX_MIN_INTERVAL_S - 1e-9
    assert [f.seq for f in FrameParser().feed(b"".join(fake.written))] == [0, 1, 2, 3, 4]


def _run_link(spec, steps=600):
    tx, bridge, fake = _tx(parse_tests(spec))
    for k in range(steps):                         # steady 200 Hz, pump each 0.5 ms
        tx.enqueue(_frame(bridge, k + 1), np.array([1.0, 0, 0, 0]))
        for j in range(10):
            tx.pump(k * C.DT + j * 5e-4)
    return tx, [(f.seq, f.t_us) for f in FrameParser().feed(b"".join(fake.written))]


def test_link_tests():
    tx, got = _run_link("skip@1")
    seqs = [s for s, _ in got]
    assert tx.dropped == 1 and len(seqs) == 599 and seqs == sorted(seqs)
    gap = [(a, b) for a, b in zip(got, got[1:]) if b[0] != a[0] + 1]
    assert len(gap) == 1 and gap[0][1][0] - gap[0][0][0] == 2 and gap[0][1][1] - gap[0][0][1] == 10_000
    tx, got = _run_link("gap@1")
    gap = [(a, b) for a, b in zip(got, got[1:]) if b[0] != a[0] + 1]
    assert len(gap) == 1 and gap[0][1][1] - gap[0][0][1] == int(C.TX_TEST_GAP_S * 1e6) + 5_000   # 45 ms > 25 ms
    assert tx.dropped == int(C.TX_TEST_GAP_S / C.DT)
    tx, got = _run_link("late@1")                  # nothing lost: seq/time contiguous, one long pause, paced drain
    assert tx.dropped == 0 and [s for s, _ in got] == list(range(600))
    assert any("late" in e and "delayed" in e for e in tx.events)
    tx, got = _run_link("burst@1")
    assert tx.dropped == 0 and [s for s, _ in got] == list(range(600))
    assert any("burst" in e and "back-to-back" in e for e in tx.events)


def test_short_write_and_exception():
    fake = FakeSerial(accept=53)
    b = HilBridge(SerialDevice("FAKE", ser=fake))
    _, ok = b.send_sensors(0.005, *Plant().imu())
    assert not ok and b.tx_ok == 0 and b.tx_errors == 1 and b.last_error == "short write: 53 of 58 bytes"
    fake.accept = None                             # link recovers: next frame leads with 0x00 to resync the MCU
    frame, ok = b.send_sensors(0.010, *Plant().imu())
    assert ok and b.tx_ok == 1 and fake.written[-1] == b"\x00" + encode(frame) and frame.seq == 1
    fake.exc = serial.SerialTimeoutException("Write timeout")
    _, ok = b.send_sensors(0.015, *Plant().imu())
    assert not ok and b.tx_ok == 1 and b.tx_errors == 2 and b.last_error == "Write timeout"


def _hil_sim(fault_injection=False, legacy=False):
    from server import Sim
    from fw_emulator import FirmwareEmulator
    emu = FirmwareEmulator(fault_injection, legacy)
    return Sim(SerialDevice("EMU", ser=emu), mode="hil"), emu


def _fly(sim, start, steps):
    for i in range(start, start + steps):
        sim.step()
        for k in range(4):                         # pump TX / poll RX at 1.25 ms on a fake clock
            sim.tx.pump(i * C.DT + k * 0.00125)
            sim.poll_rx(i * C.DT + k * 0.00125)
    return start + steps


def test_hil_closed_loop():
    from fw_emulator import encode_actuator
    from hil_bridge import ActuatorFrame
    f = FrameParser().feed(encode_actuator(42, [0.1, 0.2, 0.3, 0.4], [0.5, 0.5, 0.5, 0.5]))[0]
    assert isinstance(f, ActuatorFrame) and f.sample_seq == 42 and f.ctrl_active and f.boot_path.name == "NONE"
    assert np.allclose(f.motors, [0.1, 0.2, 0.3, 0.4]) and np.allclose(f.est_quat, 0.5)

    sim, emu = _hil_sim()
    try:
        i = _fly(sim, 0, 800)                      # 4 s: the emulated STM32 holds level at 30 m
        s = sim.snap
        assert sim.bridge.parser.errors == 0 and sim.tx.rx_frames == emu.sent > 790
        assert s["mcu"]["online"] and s["mcu"]["ctrl_active"] and max(map(abs, s["euler"][:2])) < 3
        assert abs(s["altitude_m"] - C.START_ALT) < 0.5

        sim.command({"cmd": "hil_kick", "outage_ms": 0}); i = _fly(sim, i, 600)
        m = sim.snap["metrics"]
        assert 5 < m["max_tilt_deg"] < 30 and m["settled"] and emu.segments == 1

        sim.command({"cmd": "hil_late", "outage_ms": 60}); i = _fly(sim, i, 400)
        m = sim.snap["metrics"]
        assert emu.segments == 1 and 60 <= m["time_to_control_ms"] <= 90     # late != lost: no re-seed

        sim.command({"cmd": "not_a_command"})      # unknown commands are ignored (reset is tested on its own)
        sim.command({"cmd": "hil_outage", "outage_ms": 100}); i = _fly(sim, i, 400)
        s = sim.snap                               # 105 ms sensor gap => re-seed => this firmware stops flying
        # a8f068a keeps replying with controlling=0: online, never flying again, ESC holds the last command
        assert emu.segments == 2 and not emu.seeded and s["mcu"]["online"] and not s["mcu"]["ctrl_active"]
        assert s["metrics"]["time_to_control_ms"] is None and emu.reason == "no_trusted_reference"
    finally:
        sim.log.close()


def test_phoenix_restart_without_board_reset():
    """Server restarted while the board keeps running: seq/time rewind to 0, the firmware must start a new
    segment and take control again (before the fix it rejected every sample until seq passed the old run)."""
    from server import Sim
    from fw_emulator import FirmwareEmulator
    emu = FirmwareEmulator()
    first = Sim(SerialDevice("EMU", ser=emu), mode="hil")
    try:
        _fly(first, 0, 600)                        # 3 s first run
    finally:
        first.log.close()
    second = Sim(SerialDevice("EMU", ser=emu), mode="hil")
    try:
        _fly(second, 0, 400)
        s = second.snap
        assert emu.stream_restarts == 1 and emu.segments == 2 and emu.seeded and emu.rejected == 0
        assert s["mcu"]["online"] and s["mcu"]["ctrl_active"] and max(map(abs, s["euler"][:2])) < 3
    finally:
        second.log.close()


def test_warm_recovery():
    results = {}
    for cmd in ("fw_soft_reset", "fw_torn_write", "fw_cold_reset"):
        sim, emu = _hil_sim(fault_injection=True)
        try:
            i = _fly(sim, 0, 800)                  # 4 s steady hover: quiet, checkpoints committed
            last_committed = max(c.sequence for c in emu.slots if c)
            sim.command({"cmd": cmd, "outage_ms": 0})
            _fly(sim, i, 1200)
            s, m = sim.snap, sim.snap["metrics"]
            assert emu.resets == 1 and s["mcu"]["boot_epoch"] == 1 and m["downtime_ms"] is not None
            results[cmd] = (s, m, emu, last_committed)
        finally:
            sim.log.close()
    s, m, emu, last = results["fw_soft_reset"]
    assert s["mcu"]["boot_path"] == "WARM_FULL" and s["mcu"]["ctrl_active"] and emu.reason == "warm_full"
    assert m["time_to_control_ms"] < 100 and m["max_tilt_deg"] < 3 and s["ground"]["contact"] == "air"
    s, m, emu, last = results["fw_torn_write"]                 # the slot being written was torn: older one used
    assert s["mcu"]["boot_path"] == "WARM_FULL" and emu.saved.sequence == last and m["time_to_control_ms"] < 100
    s, m, emu, last = results["fw_cold_reset"]
    assert s["mcu"]["boot_path"] == "COLD" and not s["mcu"]["ctrl_active"] and m["time_to_control_ms"] is None
    assert emu.reason == "no_trusted_reference" and s["ground"]["contact"] == "crashed"


def test_reset_command_without_effect():
    """The bench case: reset buttons pressed against a board that cannot act on them. Phoenix must cancel the
    measurement after FW_FAULT_TIMEOUT_S and say why, instead of counting forever."""
    for legacy, why in ((True, "predates warm recovery"), (False, "HIL_FAULT_INJECTION=1")):
        sim, emu = _hil_sim(fault_injection=False, legacy=legacy)
        try:
            i = _fly(sim, 0, 600)
            assert ("predates" in sim.snap["notice"]) == legacy            # old firmware is flagged up front
            sim.command({"cmd": "fw_soft_reset", "outage_ms": 0})
            i = _fly(sim, i, 100)                                           # 0.5 s: still waiting
            assert sim.snap["metrics"]["t0"] is not None and emu.resets == 0
            _fly(sim, i, 200)                                               # past the 1 s deadline
            s = sim.snap
            assert s["metrics"]["t0"] is None and not s["metrics"]["active"] and why in s["notice"]
            assert s["mcu"]["online"] and s["mcu"]["ctrl_active"] and s["ground"]["contact"] == "air"
        finally:
            sim.log.close()


def test_reset_write_failure():
    sim, emu = _hil_sim(fault_injection=True)
    try:
        _fly(sim, 0, 100)
        def fail_write(data):
            raise OSError("disconnected")
        emu.write = fail_write
        sim.command({"cmd": "fw_soft_reset"})
        sim.step()
        assert "disconnected" in sim.notice and not sim.metrics.active
        assert emu.resets == 0
    finally:
        sim.log.close()


def test_hil_reset_button():
    """The bench case: the board's RESET pressed mid-flight, then Phoenix restarted. Old firmware locks onto the
    running stream after its reset and rejects a stream that restarts at seq 0, so it never flies again (the
    drone crashes ~4 s into every new server). The dashboard reset pauses the stream so RESET can be pressed first."""
    from server import Sim
    from fw_emulator import FirmwareEmulator
    emu = FirmwareEmulator(legacy=True)
    first = Sim(SerialDevice("EMU", ser=emu), mode="hil")
    try:
        i = _fly(first, 0, 600)
        emu.press_reset()                          # mid-flight RESET: board re-boots into the running stream
        _fly(first, i, 400)
        assert not first.snap["mcu"]["online"]      # old firmware after RESET: silent, never seeds
    finally:
        first.log.close()
    second = Sim(SerialDevice("EMU", ser=emu), mode="hil")    # "restart the server" without resetting the board
    try:
        i = _fly(second, 0, 1200)
        s = second.snap
        assert emu.rejected > 0 and not second.ever_controlled and s["ground"]["contact"] == "crashed"
        assert s["notice"].startswith("No reply from the STM32")   # b8cfa1f locked out = silent
        second.command({"cmd": "reset"})           # the new dashboard button
        i = _fly(second, i, 40)                    # inside the pause: stream stopped, notice tells you to press RESET
        assert second.pause_steps > 0 and "press its RESET" in second.snap["notice"]
        emu.press_reset()
        i = _fly(second, i, round(C.HIL_RESTART_PAUSE_S / C.DT) + 800)
        s = second.snap
        assert second.ever_controlled and s["mcu"]["ctrl_active"] and s["ground"]["contact"] == "air"
        assert abs(s["altitude_m"] - C.START_ALT) < 0.5 and s["notice"].startswith("Board firmware predates")
    finally:
        second.log.close()
    # Firmware a8f068a: no board RESET needed, the restarted stream is recognised (short pause)
    sim, emu = _hil_sim()
    try:
        i = _fly(sim, 0, 600)
        sim.command({"cmd": "reset"})
        _fly(sim, i, round(C.HIL_RESTART_PAUSE_NEW_FW_S / C.DT) + 600)
        assert emu.stream_restarts == 1 and sim.snap["mcu"]["ctrl_active"] and sim.snap["t"] < 3.5
    finally:
        sim.log.close()


if __name__ == "__main__":
    started = time.time()
    for t in (test_golden, test_sensor_only_no_replies, test_short_write_and_exception, test_pacing, test_link_tests,
              test_hil_closed_loop, test_phoenix_restart_without_board_reset, test_warm_recovery,
              test_reset_command_without_effect, test_reset_write_failure, test_hil_reset_button):
        t()
        print(f"PASS {t.__name__}")
    import server
    server.sim.log.close()                    # the module-level mock Sim created on import
    for f in (HERE / "logs").glob("flight_*.csv"):  # flight logs created by Sim() during the tests
        if f.stat().st_mtime >= started:
            for _ in range(20):                    # the log writer thread may still be closing the file
                try:
                    f.unlink()
                    break
                except PermissionError:
                    time.sleep(0.1)
