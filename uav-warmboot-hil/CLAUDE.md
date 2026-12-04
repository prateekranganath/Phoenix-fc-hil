# UAV Warm-Boot HIL: PC side

Simulator + Mission Control for the STM32F446RE warm-boot project. Firmware: `../uav-warm-boot-recovery` (its README is the protocol source of truth).
The sim flies a quadcopter in closed loop through the MCU, on the wall clock, so a reset has a physical cost.

## Run (Windows PowerShell)
```powershell
cd sim-engine;        pip install -r requirements.txt; python server.py     # mock MCU, ws://127.0.0.1:8000/ws
cd mission-dashboard; npm install; npm run dev                              # http://localhost:5173
$env:HIL_PORT="COM4"; python server.py                                      # real STM32 flies the plant (closed loop)
$env:HIL_MODE="sensor"                                                      # ...or sensor-only bring-up (truth pilot)
python test_hil_tx.py                                                       # hardware-free tests (in sim-engine)
```
Flight logs: `sim-engine/logs/flight_<timestamp>.csv` (one row per 5 ms step).

## Architecture rules
- **`hil_bridge.py` is the only file that knows bytes.** Version/type ids, field order, units, endianness, CRC-32, COBS framing, serial transport. Everything else uses the neutral dataclasses (`SensorFrame`, `ActuatorFrame`, `CommandFrame`) in SI floats.
- `plant.py` is pure physics, `metrics.py` is pure scalars, neither imports the bridge or the MCU. `mock_mcu.py` talks wire bytes only (`write/read/tick`), same surface as `SerialDevice`, and never imports `plant.py`.
- `server.py` only composes: plant -> `HilBridge` -> device -> plant. No physics or protocol details in it.
- Constants live in `config.py`. No magic numbers elsewhere.

## Conventions
- World **NED** (x north, y east, z down; altitude = -z, gravity = +z). Body **FRD** (x forward, y right, z down).
- Quaternion `[w, x, y, z]` rotating body -> NED. Rates rad/s, accel is specific force (reads -g at rest), mag in uT (world field 22 N / 44 D), angles in degrees only at the UI/CSV edge. g = 9.80665.
- Motor order FR, RL, FL, RR (PX4 quad-X), commands normalised 0..1, ESC lag tau = 0.04 s.
- three.js mapping (dashboard only): X = east, Y = up, Z = -north; quaternion vector part (x,y,z)_ned -> (y, -z, -x).
- **dt = 0.005 s (200 Hz), fixed.** The physics loop spins on `time.perf_counter()` (no `sleep`) and replays missed steps, so sim time tracks wall time. Only the 60 Hz broadcaster sleeps.
- The ESC holds the last valid command while no `ctrl_active` frame arrives. A gust torque (`GUST_*` in config) is what the held command can't cancel.

## Metrics (metrics.py), all from fault instant t0
Downtime (first frame back), Time-to-Control (first `ctrl_active` frame; cold boot includes the 2.5 s gyro cal), Max Tilt, Settling Time (tilt < 2 deg for 0.5 s after control resumes), Attitude Drift (worst truth-vs-MCU-estimate angle over frames since t0).

## Firmware reconciliation status (vs uav-warm-boot-recovery @ a8f068a)
The flight-app decodes sensor frames, runs a gyro-only estimator and (HIL_LINK_CONTROL=1, CubeIDE default) a baseline
attitude controller. Application-level warm recovery: two checkpoint slots in .noinit SRAM; after a software reset
with a quiet hover (10 quiet samples, fresh sample quiet, age <= 250 ms, seq/time consistent) -> WARM_FULL, else
COLD with controlling=0 (only a fresh Phoenix start at seq < 5 / t <= 25 ms seeds cold control). Replies every sample;
flags bit0 = controlling, bits 1-7 = boot epoch. HIL_FAULT_INJECTION=1 accepts type-3 commands 3/4/5. No watchdogs,
no WARM_PARTIAL, no bootloader warm entry. fw_emulator.py ports all of it for test_hil_tx.py.
Phoenix: estimate/drift only from controlling replies; firmware-fault recovery counts only replies from a new epoch.
Its README fixes **HIL sensor protocol v1**, which `hil_bridge.py` now implements exactly:
`struct.pack("<BBHIQ9f", 1, 1, 36, seq, t_us, gyro, accel, mag)` + `zlib.crc32` LE, COBS-encoded, `0x00` delimiter,
USART1 921600 8N1, seq from 0 continuing across MCU resets, timestamps in us since sim start.

Bench check against the loopback firmware: `python hil_bridge.py COM5` (sends 1000 v1 frames, verifies the echo).
With `HIL_PORT` set, `server.py` runs the **sensor-only bring-up**: 200 Hz frames out, replies ignored, `truth_pilot.py`
flies the plant from truth, faults/reset/metrics are mock-only. `hil_tx.py` paces writes (>= 2.5 ms apart), prints a
1 Hz TX summary, optional capture (`HIL_CAPTURE_S`) and link tests (`HIL_TX_TESTS="skip@5 burst@10 gap@15"`).
Firmware @ ef9bdb0 decodes v1 and tracks attitude; its estimator re-seeds (identity, zero bias) after >= 25 ms without
a usable sample, so nothing slow may run on the physics thread (the flight CSV is written off-thread).
`win_sched.py` boosts process/physics-thread priority and disables power throttling in this mode (unboosted Windows
pauses of 18-31 ms caused a re-seed). Bench results 2026-12-04: link exact (MCU valid = frames sent), skip/burst/gap and
MCU reset behave as specified, seq/time continue across a reset.
Firmware estimator today (Sumed, 2026-12-04): gyro-only integration with fixed zero bias, identity seed per segment;
accel/mag decoded but unused, so drift = the sim's GYRO_BIAS (~1.2-1.4 deg/s). `samples_skipped` is cumulative since
boot; the console prints the delta. Planned console fields: skipped_delta/skipped_total, segments_started,
last_seed_reason (startup / stale / sensor_gap / link_lost).
Closed loop (fw 7975740, 2026-12-04): server mode "hil" (default with HIL_PORT) applies the STM32's motors; replies
are polled every 0.5 ms in run(), metrics only count replies with sample_seq >= the first affected seq, drift uses
truth at that seq. The firmware seeds identity + Phoenix's fixed bias and only controls if its first sample is
seq < 5 / t <= 25 ms; any re-seed (gap > 25 ms, MCU reset) ends control for the run. Fault buttons in "hil":
hil_outage / hil_late / hil_corrupt (hil_tx link tests) and hil_kick (plant.ext_torque); no fault commands to the MCU yet.

| Message | Status | Notes |
|---|---|---|
| Sensor (type 1) | Reconciled | Byte-exact with the README example. |
| Actuator (type 2) | Reconciled (fw 7975740) | `<I4f4fBB>`, length 38: source seq, motors FR/RL/FL/RR 0..1, quaternion body->NED, boot_path (NONE so far), flags bit0 = controlling. Sent only by builds with `HIL_LINK_CONTROL=1`. `fw_emulator.py` ports the encoder byte by byte for tests. |
| Command (type 3) | Open | Trigger mechanism and fault / boot-path ids open until the firmware test interface exists. We send `fault, extra_down_ms`. |

Decided with the firmware team (2026-11-25):
- v1 length field stays **36**: it counts the nine sensor floats; seq and time are metadata. Full decoded frame = 56 bytes incl. CRC.
- Return frame carries source sample seq, estimate quaternion, boot path and a `controlling` flag.
- During MCU resets the sim holds the last valid motor command, the same in every recovery test.

Still open:
- Motor command fields, order and units in the return frame (then finalise its layout).
- What the sim applies before the first valid command (today: hover throttle on all four motors).
- Fault trigger mechanism and numeric ids for faults and boot paths (waits on the firmware test interface).

## Mock MCU follows the firmware's planned recovery
Two alternating checkpoint slots; a torn write corrupts only the slot being written, so recovery uses the older intact slot (normally WARM-FULL).
After a watchdog reset the mock waits for a fresh sample, then accepts the checkpoint only if
age <= `CHECKPOINT_MAX_AGE` and its tilt agrees with the accelerometer within `ATTITUDE_REJECT_DEG`.
Otherwise WARM-PARTIAL: keep gyro bias (if under `BIAS_LIMIT`), seed attitude from accel + mag. No intact slot or bad bias -> COLD.
So long outages (slider >= ~150 ms on top of the IWDG timeout) now show WARM-PARTIAL. Timings in `config.py` are placeholders until DWT measurements exist.

## When the C structs land
Edit **only `sim-engine/hil_bridge.py`**: `_FMT`, `_LEN`, `encode`/`decode`, `T_*` ids, `BootPath`/`Fault` values.
A new *semantic* field (one the sim must produce or consume) also needs a change where it is produced or used: `plant.imu`, `mock_mcu`, or `server.step`.
