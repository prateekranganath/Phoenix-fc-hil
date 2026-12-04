"""Wall-clock 200 Hz physics loop (own thread) + 60 Hz FastAPI WebSocket broadcaster + CSV logger.

    python server.py                         # mode "mock": in-process MockMCU, firmware faults, recovery metrics
    $env:HIL_PORT="COM4"; python server.py   # mode "hil": the real STM32 flies the plant (closed loop)
    $env:HIL_MODE="sensor"                   # mode "hil_sensor": sensor-only bring-up, truth_pilot.py flies
    $env:HIL_CAPTURE_S="10"                  # optional: capture the first N s of TX to logs/hil_capture_*.csv
    $env:HIL_TX_TESTS="skip@5 late@12 gap@15"   # optional: scheduled link tests (see hil_tx.py)

"hil" (firmware built with HIL_LINK_CONTROL=1): sensor frames out at 200 Hz, actuator frames back. Their motor
commands drive the plant, their quaternion is the estimate (dashboard trace, drift metric). With no valid reply
the ESC holds the last command (agreed with the firmware team). The board can't receive fault commands yet, so the
fault buttons inject what the PC can, and the STM32 reacts to: sensor outage, delayed frames, corrupted frames,
a disturbance kick. Recovery metrics count only replies computed from samples at or after the fault.
Dashboard reset on a real board starts a new flight on the same port: the stream pauses (HIL_RESTART_PAUSE_S, long
enough to press the board's RESET, which firmware before a8f068a needs), then restarts at seq 0 / t = 0, which
a8f068a+ recognises as a fresh Phoenix start. If the STM32 never takes control, the dashboard says so.

Dashboard -> server (WebSocket text): {"cmd": <fault>, "outage_ms": 0}
    mock: "iwdg_hang" | "wwdg_overrun" | "torn_write" | "cold_boot";  {"cmd": "reset"} restarts the flight
    hil:  "hil_outage" | "hil_late" | "hil_corrupt" | "hil_kick"     (outage_ms 0 = HIL_FAULT_DEFAULT_S)
          "fw_soft_reset" | "fw_torn_write" | "fw_cold_reset"   command frames (type 3) for firmware built with
          HIL_FAULT_INJECTION=1 (the current CubeIDE build default). Recovery counts only replies from the new
          boot epoch (flags bits 1-7), so a reply in flight at the reset never counts.
Server -> dashboard: one JSON snapshot per tick, see Sim.snapshot().
"""
import asyncio, csv, json, os, queue, sys, threading, time
from contextlib import asynccontextmanager
from datetime import datetime
from pathlib import Path

import numpy as np
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect

import config as C
from hil_bridge import HilBridge, SerialDevice, Fault, BootPath
from metrics import RecoveryMetrics
from hil_tx import HilTx, parse_tests
from mock_mcu import MockMCU
from plant import Plant, euler_deg, tilt_deg, angle_between_deg
from truth_pilot import TruthPilot
from win_sched import boost_current_thread, boost_process

FAULTS = {"iwdg_hang": Fault.IWDG_HANG, "wwdg_overrun": Fault.WWDG_OVERRUN,
          "torn_write": Fault.TORN_WRITE, "cold_boot": Fault.COLD_BOOT}
HIL_FAULTS = {"hil_outage": "gap", "hil_late": "late", "hil_corrupt": "corrupt", "hil_kick": "kick",
              "fw_soft_reset": Fault.SOFT_RESET, "fw_torn_write": Fault.TORN_WRITE, "fw_cold_reset": Fault.COLD_BOOT}
RX_POLL_S = 0.0005                 # real board: read the UART every 0.5 ms (reply latency), not every spin
ONLINE_TIMEOUT = 4 * C.DT          # no frame for this long => MCU considered down
MAX_CATCHUP = 20                   # steps to replay after a stall before we give up and resync
LOG_DIR = Path(__file__).parent / "logs"


class FlightLog:
    """CSV rows written by a background thread, so file I/O never blocks the physics step.
    (Flushing on the physics thread caused 25-28 ms TX stalls on the bench; the MCU re-seeds at 25 ms.)"""
    def __init__(self, path, header):
        self.rows = queue.SimpleQueue()
        self.rows.put(header)
        self.thread = threading.Thread(target=self._drain, args=(path,), daemon=True)
        self.thread.start()

    def write(self, row):
        self.rows.put(row)

    def close(self):
        self.rows.put(None)
        self.thread.join(timeout=2)

    def _drain(self, path):
        with open(path, "w", newline="") as f:
            w, last_flush = csv.writer(f), time.monotonic()
            while (row := self.rows.get()) is not None:
                w.writerow(row)
                if time.monotonic() - last_flush > 1.0:
                    f.flush()
                    last_flush = time.monotonic()


class Sim:
    def __init__(self, serial=None, capture_s=0.0, tests=(), mode=None):
        self.serial = serial                          # SerialDevice => real board; None => MockMCU
        self.mode = mode or ("hil" if serial else "mock")   # "mock" | "hil" | "hil_sensor"
        self.cmds, self.stop, self.reset_requested = queue.Queue(), threading.Event(), threading.Event()
        self.overruns, self.snap, self.log = 0, {}, None
        self.rx_pending, self.event, self.fault_seq, self.kick_until = [], "", 0, None
        self.fault_epoch, self.boot_epoch = None, None   # epoch seen when a firmware fault was sent; latest epoch
        self.fw_fault_deadline, self.notice, self.saw_path_none = None, "", False
        self.pause_steps, self.bridge = 0, None       # real-board reset: steps left with the stream paused
        self.new_flight()
        self.tx = HilTx(self.bridge, capture_s, tests, LOG_DIR) if serial else None

    def new_flight(self):
        """Fresh vehicle, MCU twin, metrics and flight log. Runs at startup and on reset (physics thread only).
        With a real board the port stays open and the stream restarts at seq 0; the MCU keeps its own state."""
        if self.serial and self.bridge:
            self.bridge.restart_stream()
            self.tx.restart()
        else:
            self.bridge = HilBridge(self.serial or MockMCU())
        self.rx_pending, self.fault_seq, self.fault_epoch, self.kick_until = [], 0, None, None
        self.boot_epoch, self.saw_path_none = None, False
        self.fw_fault_deadline, self.notice, self.ever_controlled = None, "", self.mode == "mock"
        self.plant, self.metrics, self.crash_reported = Plant(), RecoveryMetrics(), False
        self.motors = np.full(4, C.HOVER_THROTTLE)    # ESC input; held while no valid control frame
        self.est_quat, self.boot_path = np.array([1.0, 0, 0, 0]), BootPath.NONE
        self.last_frame_t, self.ctrl_active = float("-inf"), self.mode == "mock"   # -inf: offline until a reply
        self.pilot = TruthPilot() if self.mode == "hil_sensor" else None
        self.rx_bytes_at_start = self.bridge.rx_bytes  # "silent board" = no byte back since this flight started
        if self.log:
            self.log.close()
        LOG_DIR.mkdir(exist_ok=True)
        self.log = FlightLog(LOG_DIR / f"flight_{datetime.now():%Y%m%d_%H%M%S_%f}.csv",
                             ["t", "n", "e", "d", "roll", "pitch", "yaw", "est_roll", "est_pitch", "est_yaw",
                              "m1", "m2", "m3", "m4", "mcu_online", "ctrl_active", "boot_path", "tilt_deg", "drift_deg",
                              "event", "contact"])

    def command(self, msg):
        """Thread-safe: called from the WebSocket handler."""
        if not isinstance(msg, dict) or not isinstance(msg.get("cmd"), str):
            return
        delay = msg.get("outage_ms", 0)
        if type(delay) is not int or not 0 <= delay <= 3000:
            return
        cmd = msg.get("cmd")
        if cmd == "reset" and self.mode != "hil_sensor":
            self.reset_requested.set()
        elif (self.mode == "mock" and cmd in FAULTS) or (self.mode == "hil" and cmd in HIL_FAULTS):
            self.cmds.put((cmd, delay))
        else:
            print(f"[tx] ignored dashboard command {cmd!r} in mode {self.mode}", flush=True)

    def inject(self, cmd, outage_ms):
        """Physics thread. Mock: fault command to the twin. HIL: a link fault or a kick on the airframe."""
        p = self.plant
        if self.metrics.active:
            return
        self.fault_epoch = None
        if self.mode == "mock":
            self.bridge.send_fault(FAULTS[cmd], outage_ms)
            self.fault_seq = 0
        elif isinstance(HIL_FAULTS[cmd], Fault):          # firmware test command: recovery = a new boot epoch
            if self.boot_epoch is None or not self.ctrl_active or p.t - self.last_frame_t >= C.HIL_ONLINE_TIMEOUT_S:
                self.notice = "Firmware reset needs a fresh active actuator reply."
                return
            if not self.bridge.send_fault(HIL_FAULTS[cmd], 0):
                self.notice = f"Could not transmit firmware reset: {self.bridge.last_error}"
                return
            self.fault_seq = self.tx.first_unsent_seq(self.bridge._seq)
            self.fault_epoch = self.boot_epoch
            self.fw_fault_deadline, self.notice = p.t + C.FW_FAULT_TIMEOUT_S, ""
        elif HIL_FAULTS[cmd] == "kick":
            p.ext_torque, self.kick_until = C.KICK_TORQUE.copy(), p.t + C.KICK_S
            self.fault_seq = 0
        else:
            name = HIL_FAULTS[cmd]
            self.fault_seq = self.tx.first_unsent_seq(self.bridge._seq)
            self.tx.trigger(name, outage_ms / 1e3 if outage_ms else C.HIL_FAULT_DEFAULT_S[name])
        self.metrics.begin(p.t, -p.pos[2])
        self.event = cmd if self.mode == "mock" else f"{cmd}:{outage_ms}ms"
        print(f"[sim] fault {self.event} at t={p.t:.3f}s", flush=True)

    def step_sensor_only(self):
        """Real-board bring-up: truth pilot -> plant -> stamped sensor frame -> TX queue (run() pumps it to the UART).
        No replies used, no faults, no metrics."""
        p = self.plant
        self.motors = self.pilot.motors(p)
        p.step(self.motors)
        self.tx.enqueue(self.bridge.make_sensor_frame(p.t, *p.imu()), p.q)
        try:
            self.tx.rx_bytes += len(self.serial.read())   # drain + count (e.g. the ASCII greeting); not parsed
        except OSError:
            pass
        self.snap = self.snapshot(tilt_deg(p.q), None)

    def poll_rx(self, now):
        """Real board, run loop: decode replies as they arrive; step() consumes them."""
        try:
            frames = self.bridge.poll(0.0)
        except OSError:
            return
        if frames:
            self.tx.record_rx(frames, time.perf_counter())   # after the read, so the round trip is never negative
            self.rx_pending += frames

    def step(self):
        if self.mode == "hil_sensor":
            return self.step_sensor_only()
        if self.reset_requested.is_set():
            self.reset_requested.clear()
            while not self.cmds.empty():              # drop faults queued before the reset
                self.cmds.get()
            if self.serial:                           # real board: pause the stream first, then a new flight
                pause = C.HIL_RESTART_PAUSE_S if self.saw_path_none or not self.ever_controlled else C.HIL_RESTART_PAUSE_NEW_FW_S
                self.pause_steps = round(pause / C.DT)
                self.tx.restart()
                print(f"[sim] reset: stream paused {pause:g} s, then a new flight from seq 0", flush=True)
            else:
                self.new_flight()
        if self.pause_steps:
            return self.step_paused()
        p = self.plant
        while not self.cmds.empty():
            self.inject(*self.cmds.get())
        if self.kick_until is not None and p.t >= self.kick_until:
            p.ext_torque[:], self.kick_until = 0.0, None

        p.step(self.motors)
        if self.tx:                                   # real board: paced by run(); replies collected by poll_rx()
            self.tx.enqueue(self.bridge.make_sensor_frame(p.t, *p.imu()), p.q)
            frames, self.rx_pending = self.rx_pending, []
        else:
            self.bridge.send_sensors(p.t, *p.imu())
            frames = self.bridge.poll(p.t)

        drift, after_fault, active_after_fault = None, False, False
        for f in frames:
            # Replies in flight at the fault don't count: link faults need a later sample, firmware faults a new boot.
            if not (np.isfinite(f.motors).all() and np.isfinite(f.est_quat).all()):
                continue
            qualifies = f.sample_seq >= self.fault_seq and (self.fault_epoch is None or f.boot_epoch != self.fault_epoch)
            after_fault |= qualifies
            active_after_fault |= qualifies and f.ctrl_active
            self.last_frame_t, self.boot_epoch = p.t, f.boot_epoch
            self.ever_controlled |= f.ctrl_active
            self.saw_path_none |= self.tx is not None and f.boot_path == BootPath.NONE
            self.boot_path, self.ctrl_active = f.boot_path, f.ctrl_active
            if f.ctrl_active:                         # inactive replies carry no motors and no trusted attitude
                self.motors, self.est_quat = f.motors, f.est_quat   # else the ESC holds the last valid command
                q_ref = self.tx.truth_at.get(f.sample_seq, p.q) if self.tx else p.q   # truth of that sample
                drift = angle_between_deg(q_ref, f.est_quat)

        self.check_fw_fault(p.t)
        if self.tx and not self.ever_controlled and p.t >= C.HIL_NO_CONTROL_WARN_S and not self.notice:
            if self.bridge.rx_bytes == self.rx_bytes_at_start:
                # b8cfa1f replies only while controlling, so a locked-out board looks exactly like a dead one
                self.notice = ("No reply from the STM32: not one byte back since this flight started, so nothing "
                               "flies the drone. Either its firmware predates a8f068a and saw an earlier stream "
                               "(it stays silent until it controls): press Reset Simulation, then the board's RESET "
                               "during the pause, or flash a8f068a. Or the board isn't running: check its power / "
                               "ST-Link USB, that the flight-app is flashed, and the USART1 TX -> adapter RX wire.")
            else:
                self.notice = ("The STM32 replies but has not taken control of this flight (no controlling reply). "
                               "Most likely it saw an earlier stream: press Reset Simulation, then press the board's "
                               "RESET during the pause.")
            print(f"[sim] {self.notice}", flush=True)
        tilt = tilt_deg(p.q)
        self.metrics.update(p.t, tilt, after_fault, active_after_fault, -p.pos[2], drift)
        self.snap = self.snapshot(tilt, drift)

    def step_paused(self):
        """Real-board reset in progress: nothing is sent, replies are drained, then a new flight starts."""
        self.pause_steps -= 1
        self.rx_pending = []
        left = self.pause_steps * C.DT
        self.notice = (f"Restarting flight in {left:.1f} s. If the STM32's firmware predates a8f068a, press its RESET "
                       "button now: it only takes control of a stream it sees from the start.")
        if self.pause_steps == 0:
            self.new_flight()
            print("[sim] new flight started at seq 0", flush=True)
        self.snap = {**self.snap, "notice": self.notice, "paused": True} if self.snap else self.snap

    def check_fw_fault(self, t):
        """A firmware reset command that changed nothing: the board kept replying from the same boot past the
        deadline. Cancel the measurement (it would count forever) and say why."""
        if self.fw_fault_deadline is None:
            return
        if self.boot_epoch != self.fault_epoch:      # a new boot showed up: the command worked
            self.fw_fault_deadline = None
        elif t >= self.fw_fault_deadline and t - self.last_frame_t < C.HIL_ONLINE_TIMEOUT_S:
            self.fw_fault_deadline = None
            self.metrics.reset()
            why = ("the board's firmware predates warm recovery (it reports boot path NONE): flash a8f068a or later"
                   if self.saw_path_none else
                   "the flight-app was not built with HIL_FAULT_INJECTION=1, so it ignores reset commands")
            self.notice = f"Reset command had no effect after {C.FW_FAULT_TIMEOUT_S:g} s: {why}."
            print(f"[sim] {self.notice}", flush=True)

    def snapshot(self, tilt, drift):
        p = self.plant
        online = p.t - self.last_frame_t < (C.HIL_ONLINE_TIMEOUT_S if self.tx else ONLINE_TIMEOUT)
        r, e = euler_deg(p.q), euler_deg(self.est_quat)
        self.log.write([f"{p.t:.4f}", *np.round(p.pos, 3), *np.round(r, 3), *np.round(e, 3),
                           *np.round(self.motors, 4), int(online), int(self.ctrl_active),
                           self.boot_path.name, round(tilt, 3), "" if drift is None else round(drift, 3), self.event,
                           p.contact])
        if p.contact == "crashed" and not self.crash_reported:
            self.crash_reported = True
            print(f"[sim] CRASH at t={p.crash_t:.3f}s, impact {p.impact_speed:.1f} m/s", flush=True)
        self.event = ""
        return {"t": round(p.t, 3), "pos": np.round(p.pos, 3).tolist(), "altitude_m": round(-p.pos[2], 2), "climb_mps": round(-p.vel[2], 2), "quat": np.round(p.q, 5).tolist(),
                "euler": np.round(r, 2).tolist(), "est_euler": np.round(e, 2).tolist(),
                "motors": np.round(self.motors, 3).tolist(),
                "mcu": {"online": bool(online), "ctrl_active": bool(self.ctrl_active),
                        "boot_path": self.boot_path.name, "boot_epoch": self.boot_epoch},
                "metrics": self.metrics.snapshot(), "overruns": self.overruns,
                "mode": self.mode, "link": self.tx.link if self.tx else None, "paused": False,
                "notice": self.notice or ("Board firmware predates warm recovery (boot path NONE): the firmware reset "
                                          "buttons need a8f068a or later built with HIL_FAULT_INJECTION=1."
                                          if self.saw_path_none else ""),
                "ground": {"contact": p.contact, "crash_t": p.crash_t,
                           "impact_speed_mps": None if p.impact_speed is None else round(p.impact_speed, 1)}}

    def run(self):
        """Fixed-step sim locked to the wall clock. Pure spin on perf_counter: no sleep jitter."""
        sys.setswitchinterval(5e-4)                   # let the asyncio thread in between spins
        if self.serial and not boost_current_thread():
            print("[tx] physics thread priority unchanged (not Windows or not permitted)", flush=True)
        t0, done, last_rx = time.perf_counter(), 0, 0.0
        while not self.stop.is_set():
            due = int((time.perf_counter() - t0) / C.DT)
            if due - done > MAX_CATCHUP:              # stalled: skip ahead rather than spiral
                self.overruns, done = self.overruns + 1, due - MAX_CATCHUP
            while done < due:
                if self.tx:
                    self.tx.backlog = due - done      # >1 = catch-up burst after a stall
                self.step()
                done += 1
            if self.tx:
                now = time.perf_counter()
                self.tx.pump(now)
                if self.mode == "hil" and now - last_rx >= RX_POLL_S:
                    self.poll_rx(now)
                    last_rx = now
        self.log.close()


def make_sim():
    port, capture_s = os.environ.get("HIL_PORT"), float(os.environ.get("HIL_CAPTURE_S", "0"))
    if not port:
        print("[sim] mode: MockMCU (closed loop, faults + recovery metrics)", flush=True)
        return Sim()
    dev = SerialDevice(port)                          # opened once; stays open across MCU resets
    tests = parse_tests(os.environ.get("HIL_TX_TESTS", ""))
    mode = {"control": "hil", "sensor": "hil_sensor"}[os.environ.get("HIL_MODE", "control").lower()]
    print(f"[tx] scheduling: {boost_process()}, physics thread HIGHEST", flush=True)   # MCU re-seeds after 25 ms
    who = ("STM32 flies the plant (firmware >= b8cfa1f; a board that ran a previous stream needs this repo's "
           "stream-restart fix, otherwise reset it before starting)"
           if mode == "hil" else "SENSOR-ONLY, MCU control inactive, truth pilot flying")
    print(f"[tx] mode: {mode} | {dev.settings} | {1 / C.DT:.0f} Hz, 58 B/frame, "
          f"min spacing {C.TX_MIN_INTERVAL_S * 1e3:g} ms | {who} | "
          f"capture {f'{capture_s:g} s' if capture_s else 'off'} | "
          f"tests {' '.join(f'{n}@{t:g}' for t, n, _ in tests) or 'none'}", flush=True)
    return Sim(dev, capture_s, tests, mode)


sim = make_sim()
clients = set()


async def broadcaster():
    """60 Hz snapshot fan-out. Deadline-based so it doesn't drift; precision isn't critical here."""
    nxt = time.perf_counter()
    while True:
        nxt += 1 / C.WS_HZ
        if sim.snap and clients:
            text = json.dumps(sim.snap)
            for ws in list(clients):
                try:
                    await ws.send_text(text)
                except Exception:
                    clients.discard(ws)
        await asyncio.sleep(max(0.0, nxt - time.perf_counter()))


@asynccontextmanager
async def lifespan(app):
    threading.Thread(target=sim.run, daemon=True).start()
    if sim.tx:
        threading.Thread(target=sim.tx.report_forever, args=(sim.stop, lambda: sim.overruns), daemon=True).start()
    task = asyncio.create_task(broadcaster())
    yield
    task.cancel()
    sim.stop.set()
    if sim.tx:
        sim.tx.close()


app = FastAPI(lifespan=lifespan)


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    clients.add(ws)
    try:
        while True:
            sim.command(json.loads(await ws.receive_text()))
    except WebSocketDisconnect:
        pass
    finally:
        clients.discard(ws)


if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8000, log_level="warning")
