# Phoenix FC

**Warm-boot recovery for an STM32F446RE flight controller, tested against a real-time quadcopter simulator.**

`STM32F446RE` · `FreeRTOS + HAL` · `200 Hz sensor stream` · `921600 baud USART`

Phoenix FC studies how quickly a flight controller can resume valid control after a reset and how much attitude error accumulates during the outage. The simulator advances the vehicle throughout the reset, so each interruption has a measurable effect on the flight.

**Current milestone.** The NUCLEO-F446RE flies the simulated quadcopter in closed loop. Application-level checkpoint recovery is implemented in C, and the quiet-hover software-reset scenario has been exercised in the Python port. Board-level recovery timing and IWDG/WWDG trials are pending.

## How it works

```mermaid
flowchart LR
    SIM["6-DOF simulator"] -->|"Sensor frames at 200 Hz"| CTRL{"Controller mode"}
    CTRL --> MCU["STM32F446RE over USART1"]
    CTRL --> MOCK["Mock MCU in Python"]
    MCU -->|"Actuator frames"| SIM
    MOCK -->|"Simulated control"| SIM
    SIM -->|"WebSocket telemetry"| DASH["Mission dashboard"]
    DASH -->|"Fault requests"| SIM
```

The simulator generates sensor readings and records ground-truth attitude. In hardware mode, the STM32 receives v1 frames over USART1 with DMA, integrates gyro rates, and returns motor commands that drive the simulated plant. The dashboard shows telemetry live in both modes.

## Implementation status

| Capability | Status |
| --- | --- |
| Simulator and dashboard | 6-DOF physics, software controller, live telemetry, and fault controls work end to end. |
| Hardware closed loop | Bench baseline works with `HIL_LINK_CONTROL=1`, the default since firmware commit `b8cfa1f`. The receiver tolerates late frames and exposes RX diagnostics. |
| Attitude estimator | Gyro-only integration using Phoenix's fixed bias, seeded level and north at stream start. Bias estimation and accel/mag correction are pending. |
| Application warm recovery | Firmware commit `a8f068a` implements two CRC-checked slots in retained SRAM and a boot epoch in every reply. The Python port exercises `WARM_FULL` after a software reset in quiet hover. When the restore is declined, the application reports `controlling=0`. Hardware validation is pending. |
| Fault injection | Test builds with `HIL_FAULT_INJECTION=1` expose software reset, torn-write, and cold-reset commands. |
| Watchdog and bootloader recovery | IWDG and WWDG are disabled. `WARM_PARTIAL` and dedicated bootloader warm entry are pending. The current bootloader validates the application and jumps to it. |

## Quick start

### Run the simulator and dashboard

Use Python 3.11+ and Node.js 18+. From the repository root, run each block in its own PowerShell window.

```powershell
cd uav-warmboot-hil/sim-engine
python -m pip install -r requirements.txt
python server.py
```

```powershell
cd uav-warmboot-hil/mission-dashboard
npm install
npm run dev
```

Open [localhost:5173](http://localhost:5173) to watch the flight and trigger supported faults.

### Put the STM32 in the loop

Import `uav-warm-boot-recovery/flight-app/` into STM32CubeIDE, build Debug, and flash the NUCLEO-F446RE. Wire the USB–UART adapter to USART1 using the [firmware setup instructions](uav-warm-boot-recovery/README.md). Replace `COM4` with your adapter's port and start the simulator from a fresh PowerShell window.

```powershell
cd uav-warmboot-hil/sim-engine
$env:HIL_PORT = "COM4"
python server.py
```

For sensor-only bring-up, set `$env:HIL_MODE = "sensor"` before starting the server. Run `python test_hil_tx.py` from `sim-engine` for the hardware-free protocol and firmware-port tests. See the [HIL walkthrough](uav-warmboot-hil/README.md#3-closed-loop-with-the-real-stm32-default-with-hil_port) for fault controls and expected responses.

## Recovery evaluation

The next hardware milestone is to exercise software-reset and torn-write cases on the STM32. Watchdog trials will measure **detection latency** from fault injection to reset separately from **recovery latency** from reset release to the first valid control output. Planned measurements pair DWT cycle counts and GPIO scope traces with simulator ground truth and flight CSVs.

The comparison will cover cold boot, blind checkpoint restore, sensor-based attitude reinitialization with retained bias, and state-checked recovery. Sweeps over reset duration and rotation rate will track attitude error, false accepts, false rejects, and fallback rate.

## Repository guide

| Component | Contents |
| --- | --- |
| [`uav-warmboot-hil/`](uav-warmboot-hil/README.md) | Python simulator, serial bridge, firmware port, and TypeScript mission dashboard |
| [`uav-warm-boot-recovery/`](uav-warm-boot-recovery/README.md) | STM32CubeIDE C firmware and the authoritative v1 wire protocol |

Tune simulator parameters in `sim-engine/config.py`. Coordinate wire-format changes through the firmware README and `sim-engine/hil_bridge.py`. Use `sim-engine/logs/sensor_reference_log.csv` to compare sensor readings against ground truth offline. Fault IDs, calibration, and recovery seeding are tracked under [firmware reconciliation](uav-warmboot-hil/README.md#firmware-reconciliation).

Both sides use NED for the world frame and FRD for the body frame. Quaternions are ordered `[w, x, y, z]` and rotate body coordinates into NED. Angular rates are in rad/s, accelerometer readings represent specific force, and magnetometer readings are in µT. Simulator contributor guidance lives in [`uav-warmboot-hil/CLAUDE.md`](uav-warmboot-hil/CLAUDE.md).

### Syncing upstream firmware

The firmware directory is a snapshot of `warmboot-fc`. Firmware sync PRs use `update-uav-warm-boot-recovery`. To import an upstream revision, start from a clean Phoenix working tree and run the following from its root. Replace the example path with your upstream checkout.

```powershell
git -C ../warmboot-fc pull
git -C ../warmboot-fc archive HEAD | tar -x -C uav-warm-boot-recovery
git status --short -- uav-warm-boot-recovery
```

Check upstream for deleted files and review local edits before committing the sync. Record the upstream commit hash in the sync commit and send Phoenix-side edits upstream separately.