import { useMemo, useRef } from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { Grid, OrbitControls } from "@react-three/drei";
import { Vector3 } from "three";
import type { Group } from "three";
import type { OrbitControls as OrbitControlsImpl } from "three-stdlib";
import type { Telemetry } from "../types/telemetry";

const ARM = 0.42; // visual motor offset along each of X and Z
const LEG = 0.17; // body centre above the leg tips: the model sits on the ground at altitude 0
// Body FRD motor order FR, RL, FL, RR as (forward, right) signs; spin +1 = CCW (matches config.MOTOR_SPIN).
const MOTORS: { fwd: number; right: number; spin: number }[] = [
  { fwd: 1, right: 1, spin: 1 }, { fwd: -1, right: -1, spin: 1 },
  { fwd: 1, right: -1, spin: -1 }, { fwd: -1, right: 1, spin: -1 },
];

/** NED position -> three.js world (X = east, Y = up = altitude, Z = -north). */
function world(t: Telemetry): [number, number, number] {
  return [t.pos[1], -t.pos[2], -t.pos[0]];
}

/** Spinning rotor: speed follows motor throttle, blur disc fades in as it speeds up. Stopped when wrecked. */
function Rotor({ throttle, spin, stopped }: { throttle: number; spin: number; stopped: boolean }) {
  const blades = useRef<Group>(null);
  useFrame((_, dt) => {
    if (blades.current && !stopped) blades.current.rotation.y += spin * (4 + throttle * 60) * dt;
  });
  return (
    <group position={[0, 0.09, 0]}>
      <group ref={blades}>
        {[0, Math.PI / 2].map((a) => (
          <mesh key={a} rotation-y={a}>
            <boxGeometry args={[0.46, 0.008, 0.035]} />
            <meshStandardMaterial color="#1b1f26" />
          </mesh>
        ))}
      </group>
      {!stopped && (
        <mesh>
          <cylinderGeometry args={[0.23, 0.23, 0.004, 32]} />
          <meshBasicMaterial color="#9fb3c8" transparent opacity={0.05 + 0.3 * throttle} depthWrite={false} />
        </mesh>
      )}
    </group>
  );
}

function Drone({ t }: { t: Telemetry }) {
  const [w, x, y, z] = t.quat;
  // NED -> three.js is a proper rotation, so quaternion vector parts map the same way:
  // (x,y,z)_ned -> (y, -z, -x). Nose (body +x) therefore points to -Z.
  const quat: [number, number, number, number] = [y, -z, -x, w];
  const [px, alt, pz] = world(t);
  const wrecked = t.ground.contact === "crashed";
  const out = !t.mcu.online || wrecked;
  const frame = wrecked ? "#3a2224" : out ? "#e5484d" : "#2b3440";
  const accent = wrecked ? "#5c2a2d" : out ? "#ff6b6b" : "#3fb6d9";
  const glow = out && !wrecked ? "#7a1c20" : "#000";

  return (
    <group position={[px, alt + LEG, pz]} quaternion={quat}>
      {[Math.PI / 4, -Math.PI / 4].map((a) => (
        <mesh key={a} rotation-y={a} castShadow>
          <boxGeometry args={[ARM * 2.83, 0.035, 0.07]} />
          <meshStandardMaterial color={frame} metalness={0.5} roughness={0.4} emissive={glow} />
        </mesh>
      ))}
      <mesh castShadow>
        <boxGeometry args={[0.26, 0.07, 0.34]} />
        <meshStandardMaterial color={frame} metalness={0.6} roughness={0.35} emissive={glow} />
      </mesh>
      <mesh position={[0, 0.06, -0.04]} scale={[1, 0.55, 1.35]}>
        <sphereGeometry args={[0.1, 24, 16]} />
        <meshStandardMaterial color={accent} metalness={0.3} roughness={0.2} />
      </mesh>
      <mesh position={[0, -0.06, 0.02]}>
        <boxGeometry args={[0.16, 0.05, 0.26]} />
        <meshStandardMaterial color="#12161c" />
      </mesh>
      {/* Heading LEDs: green nose, red tail (dark on a wreck) */}
      <mesh position={[0, 0.02, -0.18]}>
        <sphereGeometry args={[0.025, 12, 12]} />
        <meshBasicMaterial color={wrecked ? "#1d2a22" : "#30e08a"} />
      </mesh>
      <mesh position={[0, 0.02, 0.18]}>
        <sphereGeometry args={[0.025, 12, 12]} />
        <meshBasicMaterial color={wrecked ? "#2a1d1d" : "#ff4d4d"} />
      </mesh>
      {MOTORS.map((m, i) => (
        <group key={i} position={[m.right * ARM, 0, -m.fwd * ARM]}>
          <mesh position={[0, 0.04, 0]}>
            <cylinderGeometry args={[0.05, 0.055, 0.08, 20]} />
            <meshStandardMaterial color="#151a21" metalness={0.8} roughness={0.3} />
          </mesh>
          <mesh position={[0, 0.085, 0]}>
            <cylinderGeometry args={[0.02, 0.02, 0.02, 12]} />
            <meshStandardMaterial color={accent} />
          </mesh>
          <Rotor throttle={t.motors[i]} spin={m.spin} stopped={wrecked} />
          <mesh position={[0, -0.09, 0]}>
            <cylinderGeometry args={[0.012, 0.012, 0.16, 8]} />
            <meshStandardMaterial color="#12161c" />
          </mesh>
        </group>
      ))}
    </group>
  );
}

/** Ground at altitude 0: terrain, 1 m / 10 m grid, and a landing pad at the start point. */
function Ground() {
  return (
    <group>
      <mesh rotation-x={-Math.PI / 2} receiveShadow>
        <planeGeometry args={[800, 800]} />
        <meshStandardMaterial color="#17231b" roughness={1} />
      </mesh>
      <Grid position={[0, 0.01, 0]} args={[200, 200]} cellSize={1} sectionSize={10} cellColor="#22352a"
            sectionColor="#355443" fadeDistance={120} fadeStrength={1.5} infiniteGrid />
      <mesh rotation-x={-Math.PI / 2} position={[0, 0.02, 0]} receiveShadow>
        <circleGeometry args={[1.6, 48]} />
        <meshStandardMaterial color="#2b333d" roughness={0.9} />
      </mesh>
      <mesh rotation-x={-Math.PI / 2} position={[0, 0.025, 0]}>
        <ringGeometry args={[1.45, 1.55, 48]} />
        <meshBasicMaterial color="#f5a524" />
      </mesh>
      {/* "H" */}
      {[-0.35, 0.35].map((dx) => (
        <mesh key={dx} rotation-x={-Math.PI / 2} position={[dx, 0.026, 0]}>
          <planeGeometry args={[0.12, 0.9]} />
          <meshBasicMaterial color="#d8dee6" />
        </mesh>
      ))}
      <mesh rotation-x={-Math.PI / 2} position={[0, 0.026, 0]}>
        <planeGeometry args={[0.7, 0.12]} />
        <meshBasicMaterial color="#d8dee6" />
      </mesh>
    </group>
  );
}

/** Height cue: a drop line to the ground and a marker ring right under the drone. */
function AltitudeCue({ t }: { t: Telemetry }) {
  const [px, alt, pz] = world(t);
  if (alt < 0.3) return null;
  return (
    <group>
      <mesh position={[px, alt / 2, pz]}>
        <cylinderGeometry args={[0.012, 0.012, alt, 6]} />
        <meshBasicMaterial color="#8fb4d9" transparent opacity={0.35} depthWrite={false} />
      </mesh>
      <mesh rotation-x={-Math.PI / 2} position={[px, 0.03, pz]}>
        <ringGeometry args={[0.45, 0.55, 40]} />
        <meshBasicMaterial color="#8fb4d9" transparent opacity={0.6} depthWrite={false} />
      </mesh>
      <mesh rotation-x={-Math.PI / 2} position={[px, 0.028, pz]}>
        <circleGeometry args={[0.45, 40]} />
        <meshBasicMaterial color="#000" transparent opacity={Math.max(0.1, 0.5 - alt / 80)} depthWrite={false} />
      </mesh>
    </group>
  );
}

/** Impact site: scorch mark and scattered debris, plus a dust ring that expands for 1.5 s after the crash. */
function CrashSite({ t }: { t: Telemetry }) {
  const [px, , pz] = world(t);
  const age = t.ground.crash_t === null ? 99 : t.t - t.ground.crash_t;
  const debris = useMemo(
    () => Array.from({ length: 9 }, (_, i) => {
      const a = (i / 9) * Math.PI * 2 + (i % 3) * 0.4;
      const r = 0.7 + ((i * 37) % 10) / 6;
      return { x: Math.cos(a) * r, z: Math.sin(a) * r, rot: i * 1.3, s: 0.05 + (i % 4) * 0.025 };
    }),
    [],
  );
  const dust = Math.min(age / 1.5, 1);
  return (
    <group position={[px, 0, pz]}>
      <mesh rotation-x={-Math.PI / 2} position={[0, 0.03, 0]}>
        <circleGeometry args={[1.3, 40]} />
        <meshBasicMaterial color="#050505" transparent opacity={0.75} depthWrite={false} />
      </mesh>
      {debris.map((d, i) => (
        <mesh key={i} position={[d.x, d.s / 2, d.z]} rotation={[d.rot, d.rot * 0.7, d.rot * 0.3]} castShadow>
          <boxGeometry args={[d.s * 2.2, d.s, d.s * 0.8]} />
          <meshStandardMaterial color={i % 3 === 0 ? "#3fb6d9" : "#2b3440"} />
        </mesh>
      ))}
      {dust < 1 && (
        <mesh rotation-x={-Math.PI / 2} position={[0, 0.08, 0]}>
          <ringGeometry args={[0.4 + dust * 5, 0.9 + dust * 6.5, 48]} />
          <meshBasicMaterial color="#b9a88f" transparent opacity={0.55 * (1 - dust)} depthWrite={false} />
        </mesh>
      )}
    </group>
  );
}

/** Chase camera: keeps the orbit target on the drone and moves the camera with it, so a user's orbit/zoom
 *  is preserved while the drone climbs, drifts or falls. */
function FollowCamera({ t }: { t: Telemetry | null }) {
  const { camera, controls } = useThree();
  const target = useRef(new Vector3(0, 30 + LEG, 0));
  useFrame(() => {
    const c = controls as unknown as OrbitControlsImpl | null;
    if (!t || !c) return;
    const [px, alt, pz] = world(t);
    const next = target.current.clone().lerp(new Vector3(px, alt + LEG, pz), 0.25);
    const delta = next.clone().sub(c.target);
    camera.position.add(delta);
    c.target.copy(next);
    target.current.copy(next);
    if (camera.position.y < 0.4) camera.position.y = 0.4; // never below the ground
    c.update();
  });
  return null;
}

/** Altitude / climb readout and the crash banner, drawn over the canvas. */
function Hud({ t }: { t: Telemetry | null }) {
  if (!t) return null;
  const g = t.ground;
  const state = g.contact === "crashed" ? "CRASHED" : g.contact === "landed" ? "LANDED" : "AIRBORNE";
  return (
    <>
      <div className={`hud hud-${g.contact}`}>
        <span>{state}</span>
        <span>ALT {t.altitude_m.toFixed(1)} m</span>
        <span>V/S {t.climb_mps >= 0 ? "+" : ""}{t.climb_mps.toFixed(1)} m/s</span>
      </div>
      {g.contact === "crashed" && (
        <div className="crash-banner">
          <div className="crash-title">CRASHED</div>
          <div>
            Impact {g.impact_speed_mps?.toFixed(1)} m/s at t = {g.crash_t?.toFixed(2)} s
          </div>
          <div className="crash-sub">
            {t.mode === "hil_sensor" ? "Restart the server for a new flight" : "Reset Simulation to fly again"}
          </div>
        </div>
      )}
    </>
  );
}

/** X-frame quad over real terrain (ground = altitude 0), followed by the camera. Red while the MCU is silent. */
export function DroneViewport3D({ t }: { t: Telemetry | null }) {
  return (
    <div className="viewport-inner">
      <Canvas camera={{ position: [3.2, 31.8, 4.2], fov: 45, far: 600 }} shadows>
        <color attach="background" args={["#0b0f14"]} />
        <fog attach="fog" args={["#0b0f14", 40, 220]} />
        <hemisphereLight args={["#9fb7d4", "#1a2a1f", 0.55]} />
        <directionalLight position={[20, 40, 10]} intensity={1.6} castShadow shadow-mapSize={[2048, 2048]}
                          shadow-camera-left={-30} shadow-camera-right={30} shadow-camera-top={30}
                          shadow-camera-bottom={-30} shadow-camera-far={120} />
        <Ground />
        {t && <AltitudeCue t={t} />}
        {t && t.ground.contact === "crashed" && <CrashSite t={t} />}
        {t && <Drone t={t} />}
        <OrbitControls makeDefault minDistance={1.5} maxDistance={90} maxPolarAngle={Math.PI / 2 + 0.25} />
        <FollowCamera t={t} />
      </Canvas>
      <Hud t={t} />
    </div>
  );
}
