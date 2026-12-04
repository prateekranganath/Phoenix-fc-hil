/** Mirrors Sim.snapshot() in sim-engine/server.py. World frame is NED, quaternion is [w,x,y,z] body->NED. */
export type BootPath = "NONE" | "COLD" | "WARM_FULL" | "WARM_PARTIAL";

export interface Metrics {
  active: boolean;
  settled: boolean;
  downtime_ms: number | null;
  time_to_control_ms: number | null;
  max_tilt_deg: number;
  settling_ms: number | null;
  drift_deg: number;
  max_altitude_drop_m: number;
  t0: number | null; // sim time of the fault, for live elapsed readouts
}

export interface Telemetry {
  t: number;
  pos: [number, number, number];
  altitude_m: number;
  climb_mps: number; // vertical speed, + = up
  quat: [number, number, number, number];
  euler: [number, number, number]; // roll, pitch, yaw [deg], ground truth
  est_euler: [number, number, number]; // as reported by the MCU
  motors: [number, number, number, number];
  mcu: { online: boolean; ctrl_active: boolean; boot_path: BootPath; boot_epoch?: number | null };
  metrics: Metrics;
  overruns: number;
  mode: SimMode;
  link: LinkStats | null; // real board only, refreshed once per second
  ground: Ground;
  notice: string; // server warning for the operator, e.g. a reset command that had no effect ("" = none)
  paused: boolean; // real board: reset in progress, sensor stream paused
}

/** Ground contact from the plant. A crash freezes the wreck until the flight is reset (mock) or the server restarts (HIL). */
export interface Ground {
  contact: "air" | "landed" | "crashed";
  crash_t: number | null; // sim time of the impact [s]
  impact_speed_mps: number | null;
}

/** mock: in-process MCU twin. hil: the real STM32 flies the plant. hil_sensor: STM32 only receives sensors. */
export type SimMode = "mock" | "hil" | "hil_sensor";

export interface LinkStats {
  tx_hz: number;
  rx_hz: number; // actuator frames from the STM32
  rx_total: number;
  rtt_ms_p50: number | null; // sample sent -> reply computed from it received
  rtt_ms_max: number | null;
  rx_bad: number;
  tx_errors: number;
}

export type MockFault = "iwdg_hang" | "wwdg_overrun" | "torn_write" | "cold_boot";
export type HilFault = "hil_outage" | "hil_late" | "hil_corrupt" | "hil_kick"
  | "fw_soft_reset" | "fw_torn_write" | "fw_cold_reset"; // fw_*: firmware built with HIL_FAULT_INJECTION=1
export type FaultCmd = MockFault | HilFault;

/** One chart sample (truth vs MCU estimate). */
export interface AttitudeSample {
  t: number;
  roll: number;
  pitch: number;
  estRoll: number;
  estPitch: number;
}
