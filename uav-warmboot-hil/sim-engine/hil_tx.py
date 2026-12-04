"""Real-board link: TX queue + pacing, link tests / HIL faults, RX actuator stats, 1 Hz summary, capture.

Physics produces one stamped SensorFrame per 5 ms step (enqueue). pump() runs on every spin of the physics loop
and writes at most one frame, at least TX_MIN_INTERVAL_S after the previous one. In steady state that is every
frame as soon as it exists; after a host stall the overdue frames drain at <= 2x rate instead of landing
back-to-back in the MCU's single latest-sample slot (which counts them as estimator skips). Each frame keeps its
own seq and timestamp. Pacing cannot shorten the stall itself: the MCU re-seeds after >= 25 ms without a usable
sample, so stalls are fixed at the source (the flight log is written off-thread).

Link tests (HIL_TX_TESTS="skip@3 burst@6 gap@9", seconds after the first send) exercise the MCU's input rules:
    skip   drop 1 frame                           MCU: dt 10 ms, seq +2, samples_skipped +1, NO re-seed
    burst  hold TX_TEST_BURST_FRAMES, send at once MCU: NO re-seed (gap < 25 ms); skips only if it falls behind
    gap    drop frames for TX_TEST_GAP_S          MCU: sensor gap > 25 ms => new segment (segments_started +1)
    late   hold frames for TX_TEST_LATE_S, then   MCU: stale (> 25 ms without a sample), then resumes from the
           send them all, seq/time contiguous          retained attitude: NO new segment (late-frame fix, 1cbbe8b)
    corrupt send frames with a flipped CRC bit for  MCU: CRC drops; to the estimator it is a gap of that length
            TX_TEST_CORRUPT_S

The same mechanisms back the dashboard's HIL fault buttons (trigger(), with the outage slider as duration).
In closed-loop mode record_rx() tracks the STM32's actuator replies: rate, last source seq and the round trip
from sending sample N to receiving the reply computed from it (includes USB-serial latency and RX polling).

Printing and file writing run on other threads; the physics thread only appends numbers.
"""
import csv, threading, time
from collections import deque
from datetime import datetime

import config as C

TESTS = ("skip", "burst", "gap", "late", "corrupt")
CAPTURE_HEADER = ["seq", "t_us", "gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z",
                  "mag_x", "mag_y", "mag_z", "q_w", "q_x", "q_y", "q_z", "host_send_s", "write_ok", "event"]


def parse_tests(spec):
    """'skip@3 burst@6 gap@9' -> [(3.0, 'skip', None), (6.0, 'burst', None), (9.0, 'gap', None)]"""
    out = []
    for item in spec.replace(",", " ").split():
        name, _, at = item.partition("@")
        if name not in TESTS or not at:
            raise ValueError(f"bad HIL_TX_TESTS item {item!r}; expected e.g. 'skip@3 burst@6 gap@9'")
        out.append((float(at), name, None))
    return sorted(out)


class HilTx:
    def __init__(self, bridge, capture_s=0.0, tests=(), log_dir=None):
        self.bridge, self.capture_s, self.log_dir = bridge, capture_s, log_dir
        self.queue = deque()                          # (frame, q_truth), oldest first
        self.tests, self.test = list(tests), None     # pending schedule, active test state
        self.t0 = self.last_send = self.last_seq = self.last_t_us = None
        self.capture = [] if capture_s > 0 else None
        self.win, self.events = self._new_window(), []
        self.rx_bytes, self.backlog, self.dropped = 0, 0, 0
        self.rx_frames, self.rx_last_seq, self.sent_at = 0, None, {}   # sent_at: seq -> host send time
        self.truth_at = {}                            # seq -> truth quaternion of that sample (drift reference)
        self.link = {}                                # 1 Hz stats for the dashboard

    @staticmethod
    def _new_window():
        return {"intervals": [], "write_max": 0.0, "backlog_max": 0, "queue_max": 0, "rtt": []}

    # --- physics thread ---------------------------------------------------------------
    def enqueue(self, frame, q_truth):
        self.queue.append((frame, q_truth.copy()))
        self.truth_at[frame.seq] = self.queue[-1][1]
        if len(self.truth_at) > 1000:
            del self.truth_at[next(iter(self.truth_at))]
        w = self.win
        w["queue_max"], w["backlog_max"] = max(w["queue_max"], len(self.queue)), max(w["backlog_max"], self.backlog)

    def restart(self):
        """New flight (dashboard reset): drop queued frames, link tests and per-seq lookups of the old stream."""
        self.queue.clear()
        self.sent_at.clear()
        self.truth_at.clear()
        self.test, self.tests = None, [t for t in self.tests if t[0] != float("-inf")]
        self.rx_last_seq = None

    def trigger(self, name, duration_s=None):
        """Physics thread: run a link test now (HIL fault button). Waits for an active test to finish."""
        self.tests.insert(0, (float("-inf"), name, duration_s))

    def first_unsent_seq(self, next_seq):
        """Seq of the oldest frame not yet on the wire: the first sample a fault injected now can affect."""
        return self.queue[0][0].seq if self.queue else next_seq

    def record_rx(self, frames, now):
        """Physics thread: actuator frames just decoded from the STM32."""
        for f in frames:
            self.rx_frames += 1
            self.rx_last_seq = f.sample_seq
            sent = self.sent_at.get(f.sample_seq)
            if sent is not None:
                self.win["rtt"].append(now - sent)

    def pump(self, now):
        """Write at most one frame (a released burst writes all). `now` = perf_counter(), used for pacing."""
        if not self.queue:
            return
        if self.t0 is None:
            self.t0 = now
        if self.test is None and self.tests and now - self.t0 >= self.tests[0][0]:
            _, name, dur = self.tests.pop(0)
            self.test = {"name": name, "seqs": [], "dur": dur if dur is not None else
                         {"gap": C.TX_TEST_GAP_S, "late": C.TX_TEST_LATE_S, "corrupt": C.TX_TEST_CORRUPT_S}.get(name)}
        if self.test and self._run_test(now):
            return
        if self.last_send is None or now - self.last_send >= C.TX_MIN_INTERVAL_S:
            self._send(*self.queue.popleft(), now)

    def _run_test(self, now):
        """Returns True if the test consumed this pump."""
        t, name = self.test, self.test["name"]
        if name == "late":                            # hold everything, then let normal pacing drain it
            t.setdefault("start", now)
            if now - t["start"] < t["dur"]:
                return True
            t["seqs"] = [(f.seq, f.t_us) for f, _ in self.queue]
            self._finish(now)
            return False
        if name in ("skip", "gap", "corrupt"):
            frame, q = self.queue[0]
            t.setdefault("until_us", frame.t_us + (1 if name == "skip" else t["dur"] * 1e6))
            if frame.t_us >= t["until_us"]:           # done: this frame goes out normally
                self._finish(now)
                return False
            t["seqs"].append((frame.seq, frame.t_us))
            if name == "corrupt":                     # on the wire, paced like any frame, but with a bad CRC
                if self.last_send is not None and now - self.last_send < C.TX_MIN_INTERVAL_S:
                    return True
                self._send(*self.queue.popleft(), now, event="corrupt", corrupt=True)
                return True
            self.queue.popleft()
            self.dropped += 1
            self._record(frame, q, False, time.perf_counter(), 0.0, name)
            return True
        if len(self.queue) < C.TX_TEST_BURST_FRAMES:  # burst: hold, then release everything back-to-back
            return True
        t["seqs"] = [(f.seq, f.t_us) for f, _ in self.queue]
        while self.queue:
            self._send(*self.queue.popleft(), now, event="burst")
        self._finish(now)
        return True

    def _finish(self, now):
        name, s = self.test["name"], self.test["seqs"]
        expect = {"skip": "MCU: dt 10 ms, skip +1, no re-seed",
                  "burst": "MCU: no re-seed (skips only if it cannot keep up)",
                  "late": f"held {(self.test['dur'] or 0) * 1e3:.0f} ms, sent contiguous, MCU: stale then resume, NO new segment",
                  "gap": f"sensor gap {(s[-1][1] - s[0][1]) / 1e3 + 10:.0f} ms, MCU: new segment if > 25 ms",
                  "corrupt": f"{len(s)} CRC drops = sensor gap {(s[-1][1] - s[0][1]) / 1e3 + 10:.0f} ms, "
                             f"MCU: new segment if > 25 ms"}[name]
        verb = {"burst": "sent back-to-back", "late": "delayed", "corrupt": "corrupted"}.get(name, "dropped")
        if not s:                                     # nothing was queued while it ran
            self.events.append(f"test {name} @ {now - self.t0:.2f}s: no frames affected")
            self.test = None
            return
        self.events.append(f"test {name} @ {now - self.t0:.2f}s: {verb} seq {s[0][0]}..{s[-1][0]} "
                           f"(t_us {s[0][1]}..{s[-1][1]}) | expect {expect}")
        self.test = None

    def _send(self, frame, q, now, event="", corrupt=False):
        t_write = time.perf_counter()
        ok = self.bridge.write_frame(frame, corrupt)
        t_send = time.perf_counter()
        if ok and not corrupt:
            self.sent_at[frame.seq] = t_send
            if len(self.sent_at) > 1000:              # keep ~5 s for round-trip lookups
                del self.sent_at[next(iter(self.sent_at))]
        if self.last_send is not None:
            self.win["intervals"].append(now - self.last_send)
        self.last_send = now
        self.win["write_max"] = max(self.win["write_max"], t_send - t_write)
        self.last_seq, self.last_t_us = frame.seq, frame.t_us
        self._record(frame, q, ok and not corrupt, t_send, t_send - t_write, event)

    def _record(self, frame, q, ok, t_host, write_s, event):
        cap = self.capture                            # local: close() may take the list from another thread
        if cap is None:
            return
        if t_host - self.t0 <= self.capture_s:
            cap.append((frame.seq, frame.t_us, *frame.gyro, *frame.accel, *frame.mag, *q,
                                 round(t_host - self.t0, 7), int(ok), event))
        else:
            rows, self.capture = self.capture, None
            threading.Thread(target=self._write_capture, args=(rows,), daemon=True).start()

    # --- other threads ------------------------------------------------------------------
    def close(self):
        """Shutdown (Ctrl+C): keep a capture that was cut short."""
        rows, self.capture = self.capture, None
        if rows:
            self._write_capture(rows, partial=True)

    def _write_capture(self, rows, partial=False):
        path = self.log_dir / f"hil_capture_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with open(path, "w", newline="") as f:
            csv.writer(f).writerows([CAPTURE_HEADER, *rows])
        print(f"[tx] capture{' (cut short)' if partial else ''}: {len(rows)} frames -> {path}", flush=True)

    def report_forever(self, stop, overruns):
        """One aggregated line per wall-clock second, plus any link-test events."""
        b, last_ok, last_t, last_rx = self.bridge, 0, time.perf_counter(), 0
        start = last_t
        while not stop.is_set():
            time.sleep(1.0)
            now = time.perf_counter()
            w, self.win = self.win, self._new_window()
            while self.events:
                print(f"[tx] {self.events.pop(0)}", flush=True)
            iv = sorted(w["intervals"])
            rate, last_ok = (b.tx_ok - last_ok) / (now - last_t), b.tx_ok
            ivs = (f"min {iv[0]*1e3:.2f} p50 {iv[len(iv)//2]*1e3:.2f} max {iv[-1]*1e3:.2f} ms  "
                   f"bursts(<{C.TX_BURST_S*1e3:g}ms) {sum(x < C.TX_BURST_S for x in iv)}  "
                   f"gaps(>{C.TX_GAP_S*1e3:g}ms) {sum(x > C.TX_GAP_S for x in iv)}") if iv else "no sends"
            err = f"  last error: {b.last_error}" if b.tx_errors else ""
            rtt = sorted(w["rtt"])
            rx_rate, last_rx = (self.rx_frames - last_rx) / max(now - last_t + 1e-9, 1e-3), self.rx_frames
            self.link = {"tx_hz": round(rate, 1), "rx_hz": round(rx_rate, 1), "rx_total": self.rx_frames,
                         "rtt_ms_p50": round(rtt[len(rtt) // 2] * 1e3, 1) if rtt else None,
                         "rtt_ms_max": round(rtt[-1] * 1e3, 1) if rtt else None,
                         "rx_bad": b.parser.errors, "tx_errors": b.tx_errors}
            rxs = (f"  | RX actuator {rx_rate:5.1f}/s total {self.rx_frames} last seq {self.rx_last_seq} "
                   f"rtt p50 {self.link['rtt_ms_p50']} max {self.link['rtt_ms_max']} ms bad {b.parser.errors}")
            print(f"[tx] {now - start:6.1f}s  {rate:6.1f} frames/s  total {b.tx_ok}  seq {self.last_seq}  "
                  f"t_us {self.last_t_us}  errors {b.tx_errors}  dropped(test) {self.dropped}  interval {ivs}  "
                  f"backlog max {w['backlog_max']}  queue max {w['queue_max']}  write max {w['write_max']*1e3:.2f} ms  "
                  f"overruns {overruns()}{f'  rx {self.rx_bytes} B' if self.rx_bytes else ''}{rxs}{err}", flush=True)
            last_t = now
