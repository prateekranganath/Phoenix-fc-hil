import { useTelemetry } from "./hooks/useTelemetry";
import { DroneViewport3D } from "./components/DroneViewport3D";
import { FaultControls } from "./components/FaultControls";
import { RecoveryMetrics } from "./components/RecoveryMetrics";
import { AttitudeChart } from "./components/AttitudeChart";

export default function App() {
  const { latest, history, connected, sendFault, sendReset } = useTelemetry();
  return (
    <div className="layout">
      <header>
        <span>
          UAV Warm-Boot Mission Control
          <span className="mode">{!latest ? "" : latest.mode === "mock" ? "Mock MCU" : latest.mode === "hil" ? "HIL: STM32 in the loop" : "HIL: sensor-only"}</span>
        </span>
        <span className={connected ? "link up" : "link down"}>{connected ? "● server connected" : "○ server offline"}</span>
      </header>
      <div className="viewport"><DroneViewport3D t={latest} /></div>
      <aside>
        <RecoveryMetrics t={latest} />
        <FaultControls onFault={sendFault} onReset={sendReset} disabled={!connected} faulted={latest?.metrics.t0 != null}
                       mode={latest?.mode ?? "mock"} link={latest?.link ?? null} notice={latest?.notice ?? ""} paused={latest?.paused ?? false} />
        <AttitudeChart data={history} />
      </aside>
    </div>
  );
}
