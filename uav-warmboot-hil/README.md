# Phoenix FC HIL: Simulator and Mission Control

PC side of the **STM32F446RE UAV warm-boot recovery** project. A 6-DOF quadcopter simulator flies in closed loop through the flight controller, so a watchdog reset has a physical cost: the vehicle keeps flying, unstabilised, until the MCU is back in control. A 3D dashboard injects faults and measures the recovery.

The question the project answers: after an IWDG or WWDG reset mid-flight, how fast can the flight controller resume valid control, and is its saved attitude still trustworthy?

> **Start here.** Read [Current status](#current-status) for what works today, [Workflow](#workflow) for how to use it, and [Configuration](#configuration) before changing any behaviour. `CLAUDE.md` holds the architecture rules for contributors and coding agents.

## Contents

1. [Current status](#current-status)
2. [Repositories](#repositories)
3. [Architecture](#architecture)
4. [Quick start](#quick-start)
5. [Workflow](#workflow)
6. [Dashboard guide](#dashboard-guide)
7. [Faults, boot paths and the recovery rule](#faults-boot-paths-and-the-recovery-rule)
8. [Metrics](#metrics)
9. [Configuration](#configuration)
10. [Wire protocol](#wire-protocol)
11. [Data outputs](#data-outputs)
12. [Code map](#code-map)
13. [Firmware reconciliation](#firmware-reconciliation)
14. [Known limitations and roadmap](#known-limitations-and-roadmap)
15. [Troubleshooting](#troubleshooting)

## Current status

As of November 2026. The simulator and dashboard are complete against a **software twin** of the firmware. The real firmware is still at the UART bring-up stage.

| Area | State | Notes |
| --- | --- | --- |
| 6-DOF physics and sensor model | Working | Gyro, accelerometer, magnetometer; fixed 200 Hz on the wall clock |
| Mock MCU (firmware twin) | Working | Mahony estimator, cascaded PID, two-slot checkpoints, warm-recovery rule |
| Mission dashboard | Working | 3D view, fault injection, live metrics, attitude chart |
| Sensor frames (laptop to MCU) | Reconciled | Byte-exact with firmware **HIL sensor protocol v1** |
| Control frames (MCU to laptop) | Partly agreed | Seq, estimate, boot path and controlling flag confirmed; motor fields open |
| Fault-command frames | Open | Trigger and ids wait on the firmware's test interface |
| Real-board sensor streaming | Working | 200 Hz live `Plant.imu()` frames to the STM32, paced, with link tests and a 1 Hz TX/RX summary. `HIL_MODE=sensor` keeps the sensor-only bring-up |
| Real-hardware closed loop | Working (baseline) | Firmware `7975740` built with `HIL_LINK_CONTROL=1`: the STM32's motor commands fly the plant and its quaternion drives the estimate trace. No warm recovery yet: after any re-seed it stops controlling |
| Reference sensor log | Working | Scripted 19 s log with exact ground truth, for offline firmware tests |
| Boot and fault timings | Placeholders | To be replaced with DWT-measured values from the board |

## Repositories

This folder is one half of the [Phoenix-fc-hil](https://github.com/prateekranganath/Phoenix-fc-hil) monorepo:

| Folder | Contents | Upstream |
| --- | --- | --- |
| `uav-warmboot-hil/` (this folder) | Simulator, mock MCU, dashboard, protocol bridge | Developed here |
| `uav-warm-boot-recovery/` | STM32CubeIDE firmware (FreeRTOS, HAL), protocol definition in its README | Plain copy of the firmware at `b8cfa1f` (plus one local fix, see the top-level README) |

The firmware README is the source of truth for the wire protocol. This folder follows it, and lists anything it has to assume in [Firmware reconciliation](#firmware-reconciliation). Syncing the firmware copy is described in the top-level README.

## Architecture

```mermaid
flowchart LR
    subgraph SIM["sim-engine (Python)"]
        P["plant.py<br/>6-DOF physics + sensors"]
        B["hil_bridge.py<br/>protocol v1: COBS + CRC-32"]
        M["metrics.py<br/>recovery metrics"]
        S["server.py<br/>200 Hz loop + 60 Hz WebSocket + CSV log"]
        S --> P
        S --> B
        S --> M
    end
    subgraph DEV["Flight controller"]
        MOCK["mock_mcu.py<br/>software twin"]
        HW["STM32F446RE<br/>USART1 921600 8N1"]
    end
    DASH["mission-dashboard<br/>React + three.js + Recharts"]

    B -- "sensor frames" --> MOCK
    MOCK -- "control frames" --> B
    B -. "HIL_PORT=COMx" .-> HW
    HW -.-> B
    S -- "ws://127.0.0.1:8000/ws<br/>telemetry JSON" --> DASH
    DASH -- "fault commands" --> S
```

Design rules that keep the hardware swap cheap:

- **Only `hil_bridge.py` knows bytes.** Everything else passes neutral dataclasses (`SensorFrame`, `ActuatorFrame`, `CommandFrame`) in SI units.
- **The mock MCU is a byte-level device.** It exposes the same `write / read / tick` surface as `SerialDevice`, so `server.py` cannot tell it from the real board.
- **`plant.py` and `metrics.py` are pure.** They never import the bridge or the MCU.
- **All constants live in `config.py`.**

### One physics step (every 5 ms)

```mermaid
sequenceDiagram
    participant S as server.py
    participant P as plant.py
    participant B as hil_bridge.py
    participant D as MCU (mock or real)
    participant M as metrics.py
    S->>B: pending fault command (if any)
    B->>D: COMMAND frame
    S->>P: step(motor commands)
    P-->>S: gyro, accel, mag
    S->>B: send_sensors(t, gyro, accel, mag)
    B->>D: SENSOR frame (seq, t_us)
    S->>B: poll(t)
    D-->>B: ACTUATOR frames (if alive)
    B-->>S: motors, estimate, boot path, ctrl_active
    S->>M: update(tilt, frame?, ctrl_active, altitude, drift)
    S->>S: snapshot for dashboard + CSV row
```

- **Fixed step on the wall clock.** The loop spins on `time.perf_counter()` with no `sleep`, and replays missed steps so sim time tracks real time. After a stall longer than 20 steps it skips ahead and counts an overrun.
- **ESC hold.** Motor commands are applied only from frames with the `controlling` flag set. Otherwise the ESCs hold the last valid command, as agreed with the firmware team for all recovery tests.
- **The outage has a cost.** A sinusoidal gust torque acts on the vehicle that a held command cannot cancel.

## Quick start

Requires Python 3.11+ (tested on 3.13) and Node 18+ (tested on 22). Commands are for Windows PowerShell; run each block in its own window.

```powershell
# 1. Simulator (mock MCU), serves ws://127.0.0.1:8000/ws
cd sim-engine
pip install -r requirements.txt
python server.py
```

```powershell
# 2. Dashboard, serves http://localhost:5173
cd mission-dashboard
npm install
npm run dev
```

Open http://localhost:5173. The header reads **server connected** once the simulator is up. Stop either one with Ctrl+C.

## Workflow

The project moves through four stages. Stages 1 and 2 work today. Stage 3 is waiting on the firmware's control frame.

```mermaid
flowchart LR
    A["1. Mock MCU<br/>server.py + dashboard"] --> B["2. Link bench check<br/>python hil_bridge.py COM5"]
    B --> C["3. Closed-loop HIL<br/>HIL_PORT=COM5 python server.py"]
    C --> D["4. Measure and compare<br/>flight CSVs + DWT timings"]
    R["Offline firmware tests<br/>sensor_reference_log.csv"] -.-> C
```

### 1. Develop against the mock MCU

Run the quick start, inject faults from the dashboard, and read the metrics. Every run writes a flight log to `sim-engine/logs/`. Change behaviour in `config.py`, then restart `server.py`; the dashboard reconnects on its own.

To run headless (no dashboard), for scripted experiments:

```python
import server, config as C
s = server.Sim()                                       # fresh plant + mock MCU + log file
for _ in range(int(5 / C.DT)): s.step()                # 5 s of hover
s.command({"cmd": "iwdg_hang", "outage_ms": 300})
for _ in range(int(14 / C.DT)): s.step()
print(s.snap["mcu"]["boot_path"], s.snap["metrics"])
s.log_file.close()
```

`Sim.step()` runs as fast as the CPU allows when called directly; only `Sim.run()` locks to the wall clock.

### 2. Check the UART link on the bench

With the NUCLEO-F446RE running the current loopback firmware and a 3.3 V USB-UART adapter on USART1 (wiring in the firmware README):

```powershell
cd sim-engine
python hil_bridge.py COM5
```

It sends 1000 protocol-v1 sensor frames at 200 Hz and reports how many came back intact and in order. That exercises the firmware's DMA ring-buffer wraps with real frames.

### 3. Closed loop with the real STM32 (default with `HIL_PORT`)

Flash the flight-app built with **`HIL_LINK_CONTROL=1`** (the define is not in the committed `.cproject`). Then, in this order:

1. The firmware only takes control from a stream that starts at t <= 25 ms with seq < 5, i.e. a fresh Phoenix start. With this repo's stream-restart fix in `freertos.c` a running board accepts a restarted server; on firmware without it, reset the board first.
2. `cd sim-engine; $env:HIL_PORT="COM4"; python server.py`
3. `cd mission-dashboard; npm run dev`, open http://localhost:5173. The header shows **HIL: STM32 in the loop**.

What happens: sensor frames go out at 200 Hz; each reply (type 2: source seq, motors FR/RL/FL/RR 0..1, quaternion, boot path, controlling flag) sets the plant's motor commands. The 3D view is the real plant under the STM32's control, the rotors spin with its motor commands, and the chart's estimate trace is its quaternion. With no valid reply the ESC holds the last command. The TX summary adds `RX actuator N/s`, the round trip (sample sent to reply received) and bad-frame counts; the dashboard shows the same under the fault buttons.

The board can't receive fault commands yet, so in this mode the fault buttons inject what the PC can (slider = duration, 0 = default):

| Button | What Phoenix does | Expected reaction with firmware 7975740 |
| --- | --- | --- |
| Sensor Outage | Drops sensor frames (default 100 ms) | Over 25 ms: re-seed, the STM32 stops controlling, the vehicle falls on held commands. Under 25 ms: rides through |
| Delay Frames | Holds frames (default 60 ms), then sends them all | Stale, then control resumes with no re-seed (time-to-control ≈ delay) |
| Corrupt Frames | Sends frames with a bad CRC (default 50 ms) | CRC drops; same as an outage of that length |
| Disturbance Kick | 0.1 s torque impulse on the airframe | The STM32 controller rejects it: ~14° peak, settles in ~1 s |
| Soft Reset *(test build)* | Command frame id 5 | Reset after the next checkpoint → WARM_FULL in a quiet hover, flying again within the boot time |
| Torn Write *(test build)* | Command frame id 3 | Reset before the next commit → WARM_FULL from the older slot |
| Cold Reset *(test build)* | Command frame id 4 | Checkpoints cleared → COLD, `controlling=0`, ESC holds, the vehicle falls (usually crashes) |

The three firmware resets need the flight-app built with `HIL_FAULT_INJECTION=1` (firmware `a8f068a`); the default build ignores them. Their recovery time counts only replies from the new boot epoch (flags bits 1–7), so a reply already in flight at the reset never counts. The emulator assumes a 30 ms boot; the real number comes from the external-timebase measurement.

Recovery metrics count only replies computed from samples at or after the fault, and drift compares the STM32's quaternion with truth *at the sample it was computed from*. The flight CSV gets an `event` column marking each injection. **Reset Simulation on the real board** starts a new flight on the same port: the stream pauses (5 s, or 0.5 s once the board is known to run `a8f068a`+), then restarts at seq 0. Firmware before `a8f068a` only takes control of a stream it sees from the start, so press the STM32's RESET during the pause; `a8f068a` recognises the restart by itself. If the STM32 hasn't taken control 1.5 s into a flight, the dashboard says so. Pressing the board's reset button mid-flight is a real fault too; with this firmware it does not regain control.

Hardware-free check of this whole path: `python test_hil_tx.py` runs it against `fw_emulator.py`, a Python port of the firmware's estimator, controller and actuator encoder.

### 3b. Sensor-only bring-up (`HIL_MODE=sensor`)

For a firmware build without `HIL_LINK_CONTROL`, `$env:HIL_MODE="sensor"` keeps the earlier bring-up mode: the truth pilot flies, replies are ignored, the fault buttons are disabled.


With the flight-app's HIL receiver flashed (USART1 921600 8N1; console on USART2 at 115200):

```powershell
cd sim-engine
$env:HIL_PORT="COM4"                          # the USB-UART adapter on USART1
$env:HIL_CAPTURE_S="15"                       # optional: logs/hil_capture_<time>.csv of the first 15 s
$env:HIL_TX_TESTS="skip@5 burst@10 late@12 gap@15"   # optional: scheduled link tests, seconds after the first send
python server.py
python test_hil_tx.py                         # hardware-free regression tests for this path
```

What this mode does:
- Sends one 58-byte v1 sensor frame per 5 ms step. Seq and timestamps belong to the sample and never rewind, including across an MCU reset; the port stays open.
- The MCU only estimates, so **`truth_pilot.py` flies the plant from true state** through a known manoeuvre (roll ±20° / 8 s, pitch ±15° / 11 s, yaw 10°/s, altitude hold). Without it, the held hover command lets the gust tumble the vehicle into the ground within 4 s.
- Ignores incoming bytes (counted only), dashboard faults, reset and recovery metrics.
- `hil_tx.py` paces writes (at least `TX_MIN_INTERVAL_S` = 2.5 ms apart, so overdue frames never land as a burst) and prints a 1 Hz summary: frames/s, totals, last seq/t_us, write errors, send-interval min/p50/max, bursts, gaps, backlog and overruns. A short write or serial exception counts as an error, never as a sent frame.
- Capture rows: seq, t_us, the nine encoded values, the truth quaternion [w,x,y,z], host send time, write result and any test event. Use it to compare the MCU's estimate with truth at the same seq.

The MCU's estimator starts a **new segment (identity, zero bias) after ≥ 25 ms without a usable sample** or a sensor-time gap > 25 ms. A host stall that long resets its attitude, so the flight CSV is written on a background thread (flushing it on the physics thread caused the 25–28 ms stalls seen on the bench). The server also raises itself to HIGH priority, turns off Windows power throttling and runs the physics thread at HIGHEST priority (`win_sched.py`): unboosted, Windows occasionally paused it for 18–31 ms, and one 31 ms pause caused an unplanned re-seed. Boosted, the worst send interval in a 30 s fake-port run was 5.7 ms. Link tests:

| Test | What Phoenix does | Expected on the MCU |
| --- | --- | --- |
| `skip` | Drops 1 frame | dt 10 ms, seq +2, `samples_skipped` +1, no re-seed |
| `burst` | Holds 3 frames (~15 ms), sends them back-to-back | No re-seed; skips only if the MCU falls behind (bench: none) |
| `gap` | Drops frames for 40 ms (sensor gap 45 ms) | New segment: `segments_started` +1 |
| `late` | Delays frames 60 ms, then sends them all (nothing lost, seq/time contiguous) | Stale, then resumes from the retained attitude: **no** new segment (firmware `1cbbe8b`) |

Also reset the MCU once while Phoenix streams: tracking should resume with seq and time still increasing.

### 4. Offline firmware tests

`sim-engine/sensor_log.py` produces a scripted log with exact ground truth for testing the firmware's parser, estimator and bias calibration without the simulator. See [Data outputs](#data-outputs).

### Changing the wire format

When the firmware defines or changes a frame, edit **only** `sim-engine/hil_bridge.py` (formats, ids, units, framing). A new *semantic* field, one the sim must produce or consume, also needs a change where it is used: `plant.imu`, `mock_mcu.py` or `server.step`. Then update the reconciliation table in `CLAUDE.md`.

## Dashboard guide

You don't steer the drone. The flight controller holds a level hover at 30 m with yaw 0; you break it with faults and watch it recover.

| Element | What it shows or does |
| --- | --- |
| 3D viewport | True attitude and position. Rotor spin follows each motor's throttle. Green LED is the nose, red the tail. The frame turns **red while the MCU is silent**. Drag to orbit, scroll to zoom. The grid sits at the hover reference height. |
| Boot path badge | Path taken by the last recovery: NO FAULT, COLD, WARM-FULL or WARM-PARTIAL |
| MCU state | OFFLINE (no frames), ALIVE (not flying: calibrating or re-aligning), CONTROLLING |
| Metrics | See [Metrics](#metrics). Values count up live while a recovery is in progress. |
| Fault buttons | IWDG Hang, WWDG Overrun, Torn Write, Force Cold Boot |
| Outage delay slider | 0 to 3000 ms extra down-time before the MCU starts rebooting, applied to the next fault |
| Reset Simulation | Unlocks after a fault. Restarts the flight from a clean 30 m hover: fresh vehicle, mock MCU, metrics, chart and a new flight CSV. With a real board, only the simulator side restarts. |
| Attitude chart | Last 15 s of roll and pitch. Solid = truth, dashed = MCU estimate. The dashed lines freeze during an outage. |

Things to try:

1. **Torn Write** vs **Force Cold Boot**: 25 ms vs about 2.7 s to regain control. Press **Reset Simulation** between tries so each starts from the same clean hover.
2. Slider at 300 ms, then **IWDG Hang**: the checkpoint is now too old, so recovery switches to WARM-PARTIAL.
3. Slider at 1000 ms or more: the gust has time to tilt the vehicle well past 20°.

## Faults, boot paths and the recovery rule

### Faults

| Fault | Reset happens after | Then |
| --- | --- | --- |
| IWDG Hang | `IWDG_TIMEOUT` = 100 ms | Warm start |
| WWDG Overrun | `WWDG_WINDOW` = 10 ms | Warm start |
| Torn Write | `TORN_WRITE_DELAY` = 5 ms; corrupts the checkpoint slot being written | Warm start |
| Force Cold Boot | Immediately | Cold start |

The outage slider adds its value to the reset delay. Sensor frames sent while the MCU is hung or booting are lost.

### MCU state machine (mock)

```mermaid
stateDiagram-v2
    RUN --> HUNG: fault injected
    HUNG --> BOOT: watchdog / reset delay elapsed
    BOOT --> ALIGN: cold, or no intact checkpoint (gyro cal 2.5 s)
    BOOT --> DECIDE: warm (critical init 12 ms)
    DECIDE --> RUN: checkpoint accepted (WARM-FULL)
    DECIDE --> ALIGN: checkpoint rejected (WARM-PARTIAL, re-init 150 ms)
    DECIDE --> ALIGN: saved bias fails check (COLD)
    ALIGN --> RUN: calibration / re-init done
```

HUNG, BOOT and DECIDE are silent. ALIGN sends frames with `ctrl_active = 0`. Only RUN flies the vehicle.

### Recovery rule

Follows the firmware README's planned design:

1. **Two checkpoint slots.** The flight task writes a checkpoint late in every control iteration, alternating slots. Each holds quaternion, gyro bias, PID integrator and the sample timestamp. A torn write corrupts only the slot being written, so the older slot (5 ms older) is still intact.
2. **Select** the newest intact slot. None intact → cold start.
3. **Wait for a fresh sensor sample** after USART re-init.
4. **Check the bias:** if any axis exceeds `BIAS_LIMIT` (0.1 rad/s) → cold start.
5. **Accept** the saved attitude (WARM-FULL) only if checkpoint age ≤ `CHECKPOINT_MAX_AGE` (250 ms) **and** its tilt agrees with the accelerometer within `ATTITUDE_REJECT_DEG` (10°).
6. **Otherwise** (WARM-PARTIAL): keep the bias, seed roll and pitch from the accelerometer and yaw from the tilt-compensated magnetometer, then converge for `REALIGN` (150 ms) before flying.

### Boot paths

| Path | What survives | Typical time-to-control |
| --- | --- | --- |
| COLD | Nothing; gyro bias recalibrated in flight (motion corrupts it) | ~2.7 s |
| WARM-FULL | Quaternion and gyro bias from the checkpoint | 25 to 125 ms |
| WARM-PARTIAL | Gyro bias; attitude rebuilt from accel + mag | Outage + ~160 ms |

### Reference results (mock MCU, seed 0, placeholder timings)

Fault injected after 5 s of hover, measured for 14 s:

| Fault | Boot path | Downtime | Time-to-Control | Max tilt | Settling | Drift | Alt. drop |
| --- | --- | --- | --- | --- | --- | --- | --- |
| WWDG Overrun | WARM-FULL | 30 ms | 30 ms | 0.7° | 30 ms | 0.3° | 0.0 m |
| Torn Write | WARM-FULL | 25 ms | 25 ms | 0.6° | 25 ms | 0.3° | 0.0 m |
| IWDG Hang | WARM-FULL | 125 ms | 125 ms | 1.0° | 125 ms | 0.7° | 0.0 m |
| IWDG + 300 ms | WARM-PARTIAL | 425 ms | 580 ms | 10.2° | 2.6 s | 9.3° | 0.2 m |
| IWDG + 1000 ms | WARM-PARTIAL | 1125 ms | 1280 ms | 22.8° | 9.7 s | 29.8° | 5.3 m |
| Force Cold Boot | COLD | 165 ms | 2665 ms | 27.4° | not within 12 s | 21.3° | 9.7 m |

The cold-boot row is the lucky case. The outcome depends on the gust phase when the reset hits: injected at 1.0, 1.5, … 10.5 s, a cold boot **crashed in 18 of 20 runs**, usually flipping past 170° and hitting the ground at 16–30 m/s within about 4 s. With the ground model, the dashboard shows the crash: the HUD and banner turn red, the wreck lies at the impact site, and the Recovery panel's Outcome reads CRASHED with the impact speed. Warm boots never left the air.

These come from the mock and placeholder timings. They show the shape of the trade-off, not the firmware's real numbers.

## Metrics

All measured from the fault instant, by `metrics.py`, from simulator ground truth and received frames.

| Metric | Definition |
| --- | --- |
| Downtime | Until the first frame of any kind arrives (MCU alive) |
| Time-to-Control | Until the first frame with `ctrl_active` set (MCU flying). For a cold boot this includes calibration. |
| Settling Time | Until the start of the first period where tilt stays below `SETTLE_TILT_DEG` (2°) for `SETTLE_HOLD_S` (0.5 s), after control resumed. Empty if not reached within `METRICS_WINDOW_S` (12 s). |
| Max Tilt | Worst true tilt (angle between body z and down) |
| Attitude Drift | Worst angle between true attitude and the MCU-reported estimate, over frames received |
| Altitude / Altitude Drop | Current altitude, and worst loss below the altitude at the fault |

A new fault restarts the measurement. The MCU is shown as OFFLINE when no frame has arrived for 20 ms (4 steps).

## Configuration

Everything tunable is in `sim-engine/config.py`. Restart `server.py` after a change. Units are SI unless stated.

### Timing and link

| Constant | Value | Meaning |
| --- | --- | --- |
| `DT` | 0.005 s | Physics and control period (200 Hz). Also the sensor frame rate. |
| `WS_HZ` | 60 | Dashboard broadcast rate |
| `BAUD` | 921600 | USART1 baud for the real board |

### Airframe

| Constant | Value | Meaning |
| --- | --- | --- |
| `MASS` | 1.0 kg | Vehicle mass |
| `J` | diag(0.010, 0.010, 0.018) kg·m² | Inertia |
| `ARM` | 0.12 m | Motor offset along body x and y |
| `T_MAX` | 6.0 N | Max thrust per motor (hover throttle ≈ 0.41) |
| `KQ` | 0.016 m | Yaw torque per newton of thrust |
| `ESC_TAU` | 0.04 s | ESC + motor first-order lag |
| `DRAG` | 0.25 N·s/m | Linear drag; also what lets the accelerometer observe tilt in steady flight |
| `START_ALT` | 30 m | Initial hover altitude; ground is a hard stop at 0 |

### Disturbance

| Constant | Value | Meaning |
| --- | --- | --- |
| `DIST_TORQUE` | [0.004, 0.002, 0] N·m | Constant body torque (trim the integrator learns) |
| `GUST_TORQUE` | [0.012, 0.008, 0] N·m | Sinusoidal body torque amplitude. **The main knob for how costly an outage is.** |
| `GUST_HZ` | 0.7 Hz | Gust frequency |

### Sensors

| Constant | Value | Meaning |
| --- | --- | --- |
| `GYRO_BIAS` | [0.020, −0.015, 0.010] rad/s | True fixed gyro bias (what a cold boot must re-learn) |
| `GYRO_NOISE` | 0.003 rad/s | Gyro white noise, 1σ |
| `ACCEL_NOISE` | 0.05 m/s² | Accelerometer white noise, 1σ |
| `MAG_FIELD_NED` | [22, 0, 44] µT | World magnetic field (north, east, down), from the firmware README |
| `MAG_NOISE` | 0.3 µT | Magnetometer white noise, 1σ |
| `G` | 9.80665 m/s² | Gravity, matching the firmware README |

The noise seed is fixed at 0 in `Plant()`, so runs repeat exactly.

### Mock MCU: fault and boot timing (placeholders)

| Constant | Value | Meaning |
| --- | --- | --- |
| `IWDG_TIMEOUT` | 100 ms | Hang until the independent watchdog resets |
| `WWDG_WINDOW` | 10 ms | Overrun until the window watchdog resets |
| `TORN_WRITE_DELAY` | 5 ms | Reset lands mid checkpoint write |
| `BOOT_COLD` | 150 ms | Full peripheral init |
| `GYRO_CAL` | 2.5 s | Cold-boot gyro calibration (alive, not flying) |
| `BOOT_WARM` | 12 ms | Critical-only init including USART + DMA |
| `REALIGN` | 150 ms | WARM-PARTIAL attitude re-init before flying |

### Mock MCU: recovery rule

| Constant | Value | Meaning |
| --- | --- | --- |
| `CHECKPOINT_MAX_AGE` | 250 ms | Oldest checkpoint accepted for WARM-FULL |
| `ATTITUDE_REJECT_DEG` | 10° | Max disagreement between saved tilt and the accelerometer |
| `BIAS_LIMIT` | 0.1 rad/s | Saved bias reused only below this, per axis |
| `PERSIST_INTEGRATOR` | False | Restore the PID integrator on WARM-FULL (open question in the firmware README) |

### Mock MCU: estimator and controller

| Constant | Value | Meaning |
| --- | --- | --- |
| `MAHONY_KP`, `MAHONY_KI` | 1.5, 0.02 | Mahony filter gains (accelerometer correction, bias learning) |
| `REALIGN_KP` | 8.0 | Aggressive accelerometer correction during ALIGN |
| `ANGLE_KP` | [6, 6, 2] 1/s | Angle error to rate setpoint (roll, pitch, yaw) |
| `RATE_KP`, `RATE_KI` | [15, 15, 8], [20, 20, 4] | Rate PI, inertia-scaled |
| `INT_LIMIT` | 2.0 | Rate integrator clamp |

### Metrics

| Constant | Value | Meaning |
| --- | --- | --- |
| `SETTLE_TILT_DEG` | 2° | Settled threshold |
| `SETTLE_HOLD_S` | 0.5 s | Time the tilt must stay under the threshold |
| `METRICS_WINDOW_S` | 12 s | Give up waiting for settling after this |

### Elsewhere

| Setting | Where | Default |
| --- | --- | --- |
| Real board serial port | `HIL_PORT` environment variable | unset = mock MCU |
| Server host and port | `server.py`, `uvicorn.run(...)` | 127.0.0.1:8000 |
| Dashboard WebSocket URL | `mission-dashboard/src/hooks/useTelemetry.ts`, `WS_URL` | ws://127.0.0.1:8000/ws |
| Chart history length | `useTelemetry.ts`, `HISTORY_S` | 15 s |
| Hover height in the 3D view | `DroneViewport3D.tsx`, `START_ALT` | 30 (keep equal to `config.START_ALT`) |

## Wire protocol

Implemented in `sim-engine/hil_bridge.py`. USART1, 921600 baud, 8N1, no flow control, little-endian throughout.

**Framing (all message types):** decoded frame = header `<BBH>` (version = 1, type, length) + payload + CRC-32 (`zlib.crc32` over header and payload, little-endian). On the wire it is COBS-encoded and followed by a `0x00` delimiter, which is how the receiver regains alignment after a reset.

| Type | Direction | Payload (`struct` format) | Status |
| --- | --- | --- | --- |
| 1 Sensor | Laptop → MCU | `<IQ9f`: seq, t_us, gyro[3] rad/s, accel[3] m/s², mag[3] µT | Reconciled with firmware v1 |
| 2 Actuator | MCU → laptop | `<I4f4fBB`: source sample seq, motors[4] 0..1, estimate quat[4], boot path, flags (bit 0 = controlling) | Content agreed except motor fields; layout provisional |
| 3 Command | Laptop → MCU | `<BH`: fault id, extra down-time ms | Open |

- **Length field:** 36 for sensor frames, confirmed by the firmware team: it counts the nine floats only. The full decoded frame is 56 bytes including CRC.
- **Sequence and time:** seq starts at 0 and increments per sample; t_us is microseconds since the simulation started. Both keep advancing through MCU resets.
- **Sensor axes:** body FRD for all three sensors, sampled at the same instant.
- **Enums (open until the firmware test interface exists):** boot path 0 NONE, 1 COLD, 2 WARM-FULL, 3 WARM-PARTIAL; fault 1 IWDG, 2 WWDG, 3 torn write, 4 cold boot.

## Data outputs

### Flight log (every `server.py` run)

`sim-engine/logs/flight_<YYYYmmdd_HHMMSS>.csv`, one row per 5 ms step. Ignored by git.

| Columns | Meaning |
| --- | --- |
| `t` | Sim time, s |
| `n`, `e`, `d` | True position, m, NED |
| `roll`, `pitch`, `yaw` | True attitude, ZYX Euler, degrees |
| `est_roll`, `est_pitch`, `est_yaw` | MCU-reported estimate, degrees |
| `m1`..`m4` | Motor commands applied (FR, RL, FL, RR), 0..1 |
| `mcu_online`, `ctrl_active` | MCU link and control state, 0/1 |
| `boot_path` | Last reported boot path |
| `tilt_deg` | True tilt, degrees |
| `drift_deg` | Truth vs estimate angle, on steps where a frame arrived |

### Reference sensor log

`python sim-engine/sensor_log.py` writes `sim-engine/logs/sensor_reference_log.csv` (committed): 19 s at 200 Hz, 3,801 rows, scripted motion with exact ground truth.

| Time (s) | Segment | Motion |
| --- | --- | --- |
| 0–5 | stationary | Level, heading north |
| 5–7 | yaw | +45 °/s to heading 90° |
| 7–8 | hold | |
| 8–9 | roll | +20 °/s to +20° |
| 9–10 | hold | |
| 10–11 | roll_back | Back to level |
| 11–12 | hold | |
| 12–17 | accelerate | +2 m/s² north, level, facing east |
| 17–19 | cruise | 10 m/s north |

Columns: `t_us`, `seq`, `segment`, sensor readings (`gyro_*`, `accel_*`, `mag_*`), truth attitude (`q_w..q_z`, `roll_deg`, `pitch_deg`, `yaw_deg`), `true_rate_*` (body, rad/s), `true_acc_n/e/d` (NED, gravity excluded), `true_vel_n`, and the injected `gyro_bias_*`. Sensor errors are set per run:

```powershell
python sensor_log.py --gyro-bias 0.02 -0.015 0.01 --gyro-rw 0.0005 --accel-bias 0.05 0 0 --mag-bias 3 0 0 --seed 3 --out logs/run3.csv
```

### Telemetry stream (WebSocket)

One JSON object per broadcast, typed in `mission-dashboard/src/types/telemetry.ts`:

```json
{
  "t": 12.345, "pos": [0.1, -0.2, -29.98], "altitude_m": 29.98,
  "quat": [1, 0, 0, 0], "euler": [0.5, 0.3, 0.0], "est_euler": [0.5, 0.3, 0.0],
  "motors": [0.41, 0.41, 0.41, 0.41],
  "mcu": {"online": true, "ctrl_active": true, "boot_path": "WARM_FULL"},
  "metrics": {"active": false, "settled": true, "downtime_ms": 125.0, "time_to_control_ms": 125.0,
              "max_tilt_deg": 1.01, "settling_ms": 125.0, "drift_deg": 0.72,
              "max_altitude_drop_m": 0.0, "t0": 5.0},
  "overruns": 0
}
```

Dashboard to server: `{"cmd": "iwdg_hang" | "wwdg_overrun" | "torn_write" | "cold_boot", "outage_ms": 0}`, or `{"cmd": "reset"}` to restart the flight.

## Code map

```
uav-warmboot-hil/
├── CLAUDE.md                     architecture rules, conventions, reconciliation status
├── sim-engine/
│   ├── config.py                 every tunable constant
│   ├── plant.py                  6-DOF physics (NED/FRD), sensor model, quaternion helpers
│   ├── mock_mcu.py               firmware twin: Mahony, PID + mixer, checkpoints, recovery rule
│   ├── hil_bridge.py             protocol v1 codec, COBS, frame parser, SerialDevice, bench check
│   ├── hil_tx.py                 real-board TX: pacing, link tests, 1 Hz summary, capture
│   ├── truth_pilot.py            flies the plant from truth during sensor-only bring-up
│   ├── fw_emulator.py            Python port of the firmware's HIL control path (tests only)
│   ├── win_sched.py              Windows priority / power-throttling hints for the real-board loop
│   ├── test_hil_tx.py            hardware-free tests: golden codec bytes, streaming, short writes, pacing, closed loop
│   ├── metrics.py                recovery metrics per fault event
│   ├── server.py                 wall-clock loop, FastAPI WebSocket, CSV flight logger
│   ├── sensor_log.py             reference sensor log generator
│   ├── requirements.txt          numpy, pyserial, fastapi, uvicorn, websockets
│   └── logs/                     flight logs (ignored) + sensor_reference_log.csv
└── mission-dashboard/            Vite + React 18 + TypeScript
    └── src/
        ├── App.tsx               layout
        ├── hooks/useTelemetry.ts WebSocket with auto-reconnect, 15 s history
        ├── types/telemetry.ts    mirrors server.py's snapshot
        └── components/
            ├── DroneViewport3D.tsx   three.js X-quad, red during outage
            ├── FaultControls.tsx     fault buttons + outage slider
            ├── RecoveryMetrics.tsx   boot-path badge + metric readouts
            └── AttitudeChart.tsx     truth vs estimate roll/pitch
```

### Conventions

- World frame **NED** (north, east, down; altitude = −d). Body frame **FRD** (forward, right, down).
- Quaternion `[w, x, y, z]` rotating body to NED. Euler angles ZYX, in degrees only at the UI and CSV edge.
- Accelerometer = specific force: reads about `[0, 0, −9.80665]` when level and still.
- Motor order FR, RL, FL, RR (PX4 quad-X); FR and RL spin CCW.
- three.js view: X = east, Y = up, Z = −north.

## Firmware reconciliation

Checked against `uav-warm-boot-recovery` at `b8cfa1f`. Sensor frames (type 1) and actuator frames (type 2) are implemented on both sides and verified: sensor on the bench, actuator byte by byte against a Python port of `HilActuator_Encode` (`fw_emulator.py`). No command frame (type 3) exists in the firmware; it rejects them as bad headers.

Decided with the firmware team (2026-11-25):

- [x] **Length field:** stays 36 for v1. It counts the nine sensor floats; seq and time are metadata. Full decoded frame = 56 bytes including CRC.
- [x] **Control frame content:** source sample seq, estimate quaternion, boot path and a `controlling` flag.
- [x] **Missing output:** hold the last valid motor command during MCU resets, the same in every recovery test.

Still open:

- [x] **Motor command fields** (fw `7975740`): four floats, FR, RL, FL, RR, normalised thrust 0..1; boot_path u8, flags bit0 = controlling. Header length 38.
- [x] **Before the first valid command:** hover throttle on all four motors; the firmware replies from the second sample on.
- [ ] **Fault trigger and ids:** trigger mechanism and numbering for faults and boot paths, once the firmware's test interface is defined.
- [ ] **WARM-PARTIAL:** the mock's accept/reject thresholds are assumptions until the firmware's recovery rule is fixed.
- [ ] **Common baseline:** stationary calibration phase (bias + absolute seed), console fields (`segments_started`, `last_seed_reason`, `skipped_total`), agreed sensor-gap limit.
- [ ] **Firmware couplings:** `hil_control.c` and `freertos.c` hard-code Phoenix's airframe and gyro bias (see `config.py`); they go away once the firmware estimates bias and has its own tuning.

## Known limitations and roadmap

| Limitation | Effect | Planned fix |
| --- | --- | --- |
| No stationary ground start | Cold boot calibrates in flight; ground contact exists (landing below 2.5 m/s and 30°, crash above) but flights start airborne | Pre-flight phase on the ground |
| Live-sim sensor errors only in `config.py` | No per-run settings, no bias drift, fixed seed | CLI or env overrides (the reference log already has them) |
| Live-sim seq/time offset | seq n carries t = (n+1) × 5 ms, not n × 5 ms | Sample before stepping |
| No altitude hold | Vehicle sinks during long outages and when tilted | Add a vertical loop to the mock |
| Placeholder fault and boot timings | Results show shape, not real numbers | Replace with DWT measurements |
| No fault-command frame in the firmware | Real-board faults limited to what the PC can inject (outage, delay, corruption, kick) | Firmware test interface for IWDG/WWDG/torn-write triggers |
| No warm recovery in the firmware | Any mid-run re-seed or MCU reset ends control for the run | Checkpoints + recovery rule (next firmware milestone) |

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| Dashboard says **server offline** | Start `python server.py` first; the dashboard retries every second. Check nothing else holds port 8000. |
| `ModuleNotFoundError: serial` | `pip install -r requirements.txt` (the package is `pyserial`). |
| `overruns` climbing in telemetry | The PC can't keep 200 Hz; close heavy apps. Physics stays correct, but sim time skips ahead after long stalls. |
| `could not open port 'COMx': Access is denied` | Another program holds the port (often a serial terminal such as miniterm). Close it first. |
| MCU attitude jumps to a constant offset | Its estimator re-seeded after a ≥ 25 ms gap. Check the TX summary's `max` interval and `gaps` for a host stall at that time. |
| HIL: `RX actuator 0/s`, STM32 shown OFFLINE | Firmware built without `HIL_LINK_CONTROL=1`, or it never seeded: the board had run a previous stream and lacks the stream-restart fix (reset it), or the stream didn't start at seq 0. |
| HIL: drone falls after a fault and never recovers | Expected until warm recovery exists: after a re-seed the firmware stops controlling. Restart the server for a new flight. |
| Bench check shows bad frames | Check 921600 baud on both ends, 3.3 V logic, TX/RX crossed, and a shared ground. |
| Changes in `config.py` not visible | Restart `server.py`; a running server keeps the old values. |
