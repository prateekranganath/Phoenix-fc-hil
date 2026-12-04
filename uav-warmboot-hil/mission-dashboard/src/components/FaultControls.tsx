import { useState } from "react";
import type { FaultCmd, LinkStats, SimMode } from "../types/telemetry";

type Button = { cmd: FaultCmd; label: string; title: string };

const MOCK_BUTTONS: Button[] = [
  { cmd: "iwdg_hang", label: "IWDG Hang", title: "Task hangs until the independent watchdog resets the MCU" },
  { cmd: "wwdg_overrun", label: "WWDG Overrun", title: "Control loop overruns its window watchdog" },
  { cmd: "torn_write", label: "Torn Write", title: "Reset lands in the middle of a checkpoint write" },
  { cmd: "cold_boot", label: "Force Cold Boot", title: "Reset with no usable checkpoint" },
];

/** Real board: faults the PC can inject and the STM32 genuinely reacts to (it can't receive fault commands yet). */
const HIL_BUTTONS: Button[] = [
  { cmd: "hil_outage", label: "Sensor Outage", title: "Stop sending sensor frames (lost, not delayed). Over 25 ms the STM32 re-seeds" },
  { cmd: "hil_late", label: "Delay Frames", title: "Hold sensor frames, then send them all: nothing lost, only late" },
  { cmd: "hil_corrupt", label: "Corrupt Frames", title: "Send frames with a bad CRC; the STM32 must reject them" },
  { cmd: "hil_kick", label: "Disturbance Kick", title: "0.1 s torque impulse on the airframe; the STM32 controller must reject it" },
];

/** Real resets of the STM32 through test commands (type 3). Only a flight-app built with HIL_FAULT_INJECTION=1
 *  acts on them; the default build ignores them. */
const FW_BUTTONS: Button[] = [
  { cmd: "fw_soft_reset", label: "Attempt Warm Recovery", title: "Reset right after the next checkpoint: expect WARM_FULL in a quiet hover" },
  { cmd: "fw_torn_write", label: "Torn Write", title: "Reset before the next checkpoint is committed: expect WARM_FULL from the older slot" },
  { cmd: "fw_cold_reset", label: "Cold Reset", title: "Clear both checkpoints, then reset: no trusted attitude, controlling=0" },
];

interface Props {
  onFault: (c: FaultCmd, outageMs: number) => void;
  onReset: () => void;
  disabled: boolean;
  faulted: boolean; // a fault has been injected since the last reset
  mode: SimMode;
  link: LinkStats | null;
  notice: string;
  paused: boolean; // real board: reset in progress, stream paused
}

/** Fault injection. Mock: firmware faults on the MCU twin; the slider adds down-time before reboot.
 *  Real board: link and airframe faults; the slider is the fault duration (0 = default). Reset is mock-only. */
export function FaultControls({ onFault, onReset, disabled, faulted, mode, link, notice, paused }: Props) {
  const [outage, setOutage] = useState(0);
  const hil = mode !== "mock";
  const buttons = hil ? HIL_BUTTONS : MOCK_BUTTONS;
  return (
    <section className="panel">
      <h2>Fault Injection{hil ? " (STM32)" : ""}</h2>
      <div className="btn-row">
        {buttons.map((b) => (
          <button key={b.cmd} title={b.title} disabled={disabled || mode === "hil_sensor"} onClick={() => onFault(b.cmd, outage)}>
            {b.label}
          </button>
        ))}
      </div>
      <label className="slider">
        {hil ? "Fault duration" : "Outage delay"}: <b>{hil && outage === 0 ? "default" : `${outage} ms`}</b>
        <input type="range" min={0} max={hil ? 500 : 3000} step={hil ? 10 : 50} value={outage} onChange={(e) => setOutage(+e.target.value)} />
      </label>
      {hil && (
        <>
          <div className="sub-h">Firmware resets (test build: HIL_FAULT_INJECTION=1)</div>
          <div className="btn-row three">
            {FW_BUTTONS.map((b) => (
              <button key={b.cmd} title={b.title} disabled={disabled || mode === "hil_sensor"} onClick={() => onFault(b.cmd, 0)}>
                {b.label}
              </button>
            ))}
          </div>
        </>
      )}
      {hil && notice && <div className="notice">{notice}</div>}
      {hil ? (
        <>
          <button className="reset" disabled={disabled || paused || mode === "hil_sensor"} onClick={onReset}>
            {paused ? "Restarting…" : "Reset Simulation"}
          </button>
          <div className="hint">
            Reset Simulation starts a new flight on the same board: the stream pauses briefly, then restarts from the
            beginning. If the board's firmware predates a8f068a, press the STM32's RESET button during the pause.
            Warm recovery (a8f068a) only follows a software reset in a quiet hover; any other re-seed leaves the
            STM32 alive but not controlling until you reset.
          </div>
          {link && (
            <div className="link-stats">
              TX {link.tx_hz.toFixed(0)}/s · RX {link.rx_hz.toFixed(0)}/s · round trip {link.rtt_ms_p50 ?? "-"} ms
              (max {link.rtt_ms_max ?? "-"}) · bad frames {link.rx_bad}
            </div>
          )}
        </>
      ) : (
        <button className="reset" disabled={disabled || !faulted} onClick={onReset}>
          Reset Simulation
        </button>
      )}
    </section>
  );
}
