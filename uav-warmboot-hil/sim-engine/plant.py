"""Pure 6-DOF quadcopter physics. No I/O, no MCU knowledge.

Conventions
- World NED (x north, y east, z DOWN), so altitude is -pos[2] and gravity is +z.
- Body FRD (x forward, y right, z down). Quaternion q = [w, x, y, z] rotates body -> NED.
- Thrust acts along body -z. A motor at body (x, y) with thrust T gives torque r x F:
  roll = -sum(y*T), pitch = sum(x*T), yaw = KQ * sum(spin*T).
- Motor commands are normalised 0..1 and pass through a first-order ESC lag.
- Ground at altitude 0. Touching it below CRASH_SPEED and CRASH_TILT_DEG is a landing: the vehicle rests (no
  rotation) and lifts off again once thrust beats weight. Faster or more tilted is a crash: the airframe settles
  on its side (or upside down) and stays put until the flight is reset. On the ground the accelerometer reads the
  ground's reaction (-g along world down, in body axes), as a real IMU would.
"""
import numpy as np
import config as C


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2,
                     w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2])


def qrot(q):
    """Rotation matrix body -> NED."""
    w, x, y, z = q
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
                     [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
                     [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)]])


def euler_deg(q):
    """Roll, pitch, yaw [deg] (ZYX), for display only."""
    w, x, y, z = q
    roll = np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = np.arcsin(np.clip(2*(w*y - z*x), -1, 1))
    yaw = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return np.degrees([roll, pitch, yaw])


def tilt_deg(q):
    """Angle between body z and world down (ignores yaw)."""
    return float(np.degrees(np.arccos(np.clip(qrot(q)[2, 2], -1, 1))))


def quat_from_euler_deg(roll, pitch, yaw):
    """ZYX Euler [deg] -> quaternion [w,x,y,z] body -> NED."""
    r, p, y = np.radians([roll, pitch, yaw]) / 2
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy])


def angle_between_deg(q1, q2):
    """Smallest rotation angle between two attitudes."""
    return float(np.degrees(2 * np.arccos(np.clip(abs(np.dot(q1, q2)), 0, 1))))


class Plant:
    def __init__(self, seed=0, start_alt=C.START_ALT):
        self.rng = np.random.default_rng(seed)
        self.t, self.start_alt = 0.0, start_alt
        self.pos = np.array([0.0, 0.0, -start_alt])
        self.vel = np.zeros(3)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.w = np.zeros(3)                       # body rates [rad/s]
        self.u = np.full(4, C.HOVER_THROTTLE)      # actual (post-ESC) motor throttle
        self._f_body = np.array([0.0, 0.0, -C.MASS * C.G])
        self._Jinv = np.linalg.inv(C.J)
        self.ext_torque = np.zeros(3)              # body torque [N m] injected by a "kick" fault
        self.contact = "air" if start_alt > 0 else "landed"   # "air" | "landed" | "crashed"
        self.impact_speed, self.crash_t = None, None          # [m/s], [s] of the crash

    def step(self, cmd, dt=C.DT):
        """Advance one fixed step with normalised motor commands `cmd` (4,)."""
        if self.contact == "crashed":              # wreck: nothing moves, motors are irrelevant
            self.t += dt
            return
        self.u += (np.clip(cmd, 0, 1) - self.u) * (1 - np.exp(-dt / C.ESC_TAU))
        thrust = C.T_MAX * self.u
        R = qrot(self.q)

        f = np.array([0.0, 0.0, -thrust.sum()]) - C.DRAG * (R.T @ self.vel)
        gust = C.DIST_TORQUE + C.GUST_TORQUE * np.sin(2*np.pi*C.GUST_HZ*self.t)
        tau = np.array([-(C.MOTOR_Y * thrust).sum(),
                        (C.MOTOR_X * thrust).sum(),
                        C.KQ * (C.MOTOR_SPIN * thrust).sum()]) + gust + self.ext_torque

        # Semi-implicit Euler: rates first, then attitude via exponential map.
        self.w += self._Jinv @ (tau - np.cross(self.w, C.J @ self.w)) * dt
        ang = np.linalg.norm(self.w) * dt
        axis = self.w / (np.linalg.norm(self.w) + 1e-12)
        dq = np.concatenate([[np.cos(ang / 2)], np.sin(ang / 2) * axis])
        self.q = qmul(self.q, dq)
        self.q /= np.linalg.norm(self.q)

        self.vel += (R @ f / C.MASS + np.array([0.0, 0.0, C.G])) * dt
        self.pos += self.vel * dt
        self._f_body = f
        if self.pos[2] >= 0:
            self._ground(R)
        elif self.contact == "landed":
            self.contact = "air"                   # lift-off
        self.t += dt

    def _ground(self, R):
        """Contact with the ground this step: land, rest, or crash."""
        if self.contact == "air":
            speed, tilt = float(np.linalg.norm(self.vel)), tilt_deg(self.q)
            if self.vel[2] > C.CRASH_SPEED or tilt > C.CRASH_TILT_DEG:
                self.contact, self.impact_speed, self.crash_t = "crashed", speed, self.t
                roll, _, yaw = euler_deg(self.q)   # settle the wreck: upside down past 90 deg, else on one side
                rest_roll = 180.0 if tilt > 90 else float(np.copysign(min(max(tilt, 15.0), 35.0), roll))
                self.q = quat_from_euler_deg(rest_roll, 0.0, yaw)
                R = qrot(self.q)
            else:
                self.contact = "landed"
        self.pos[2], self.vel[:], self.w[:] = 0.0, 0.0, 0.0
        self._f_body = R.T @ np.array([0.0, 0.0, -C.MASS * C.G])   # ground reaction, as the IMU sees it

    def imu(self):
        """Sensor model, body frame: gyro [rad/s], accel specific force [m/s^2], mag [uT]."""
        gyro = self.w + C.GYRO_BIAS + self.rng.normal(0, C.GYRO_NOISE, 3)
        accel = self._f_body / C.MASS + self.rng.normal(0, C.ACCEL_NOISE, 3)
        mag = qrot(self.q).T @ C.MAG_FIELD_NED + self.rng.normal(0, C.MAG_NOISE, 3)
        return gyro, accel, mag
