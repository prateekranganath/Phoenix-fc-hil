import type { BootPath, Telemetry } from "../types/telemetry";

const BADGE: Record<BootPath, { label: string; color: string }> = {
  NONE: { label: "NO FAULT", color: "#5b6572" },
  COLD: { label: "COLD", color: "#e5484d" },
  WARM_FULL: { label: "WARM-FULL", color: "#30a46c" },
  WARM_PARTIAL: { label: "WARM-PARTIAL", color: "#f5a524" },
};

function ms(value: number | null, active: boolean) {
  return value !== null ? `${value.toFixed(0)} ms` : active ? "Pending" : "—";
}

export function RecoveryMetrics({ t }: { t: Telemetry | null }) {
  if (!t) return <section className="panel"><h2>Recovery</h2>waiting for telemetry…</section>;
  const m = t.metrics;
  const result = m.t0 === null ? "" : m.downtime_ms === null
    ? (m.active ? "Waiting for a qualifying reply" : "No qualifying reply in the window")
    : m.time_to_control_ms === null
      ? (m.active ? "Reply received, waiting for control" : "No active command in the window")
      : "Control resumed";
  const badge = BADGE[t.mcu.boot_path];
  const mcuState = !t.mcu.online ? "OFFLINE" : t.mcu.ctrl_active ? "CONTROLLING" : "ALIVE (not flying)";
  const rows: [string, string][] = [
    ["Downtime", ms(m.downtime_ms, m.active)],
    ["Time-to-Control", ms(m.time_to_control_ms, m.active)],
    ["Settling Time", ms(m.settling_ms, m.active)],
    ["Max Tilt", `${m.max_tilt_deg.toFixed(1)}°`],
    ["Attitude Drift", `${m.drift_deg.toFixed(1)}°`],
    ["Altitude", `${t.altitude_m.toFixed(1)} m`],
    ["Altitude Drop", `${m.max_altitude_drop_m.toFixed(1)} m`],
    ["Outcome", t.ground.contact === "crashed" ? `CRASHED (${t.ground.impact_speed_mps?.toFixed(1)} m/s)`
      : t.ground.contact === "landed" ? "Landed" : "Airborne"],
  ];
  return (
    <section className="panel">
      <h2>Recovery</h2>
      <div className="badge" style={{ background: badge.color }}>{badge.label}</div>
      <div className="mcu-state">
        {t.mode === "mock" ? "MCU" : "STM32"}: {mcuState}
        {t.mode !== "mock" && t.mcu.boot_epoch != null ? ` · boot #${t.mcu.boot_epoch}` : ""}
      </div>
      {result && <div>{result}</div>}
      <dl>
        {rows.map(([k, v]) => (
          <div key={k}><dt>{k}</dt><dd className={k === "Outcome" && t.ground.contact === "crashed" ? "bad" : undefined}>{v}</dd></div>
        ))}
      </dl>
    </section>
  );
}
