"""Stand-in flight controller for the sensor-only HIL bring-up: flies the plant from TRUTH (no sensors, no MCU).

While the STM32 only estimates attitude, something must keep the vehicle airborne. Holding the hover command lets
the gust tumble it into the ground within ~4 s, and the accelerometer model (thrust + drag, no ground contact)
then reports an impossible "level" reading while it spins on the ground: useless as an attitude reference.

This pilot flies a smooth, known manoeuvre (roll and pitch sinusoids, slow yaw, altitude hold), so the MCU's
estimate can be compared with truth sample by sample using the TX capture. Same angle-P / rate-PI / mixer
structure and gains as the mock MCU, but on true attitude and rates, so it is not a model of the firmware.
"""
import numpy as np

import config as C
from plant import qmul, qrot


def euler_to_quat(roll, pitch, yaw):
    """ZYX Euler [rad] -> quaternion [w,x,y,z] body -> NED."""
    cr, sr, cp, sp = np.cos(roll / 2), np.sin(roll / 2), np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


class TruthPilot:
    def __init__(self):
        self.integ = np.zeros(3)

    @staticmethod
    def setpoint(t):
        """Roll, pitch, yaw [rad] at sim time t. Amplitudes ramp in over PILOT_RAMP_S."""
        k = min(1.0, t / C.PILOT_RAMP_S)
        return (k * np.radians(C.PILOT_ROLL_DEG) * np.sin(2 * np.pi * t / C.PILOT_ROLL_PERIOD_S),
                k * np.radians(C.PILOT_PITCH_DEG) * np.sin(2 * np.pi * t / C.PILOT_PITCH_PERIOD_S),
                k * np.radians(C.PILOT_YAW_RATE_DPS) * t)

    def motors(self, p):
        """Motor commands (FR, RL, FL, RR, 0..1) from the plant's true state."""
        qe = qmul(p.q * np.array([1, -1, -1, -1]), euler_to_quat(*self.setpoint(p.t)))   # body-frame error
        e_r = C.ANGLE_KP * 2.0 * np.sign(qe[0] or 1.0) * qe[1:] - p.w
        self.integ = np.clip(self.integ + e_r * C.DT, -C.INT_LIMIT, C.INT_LIMIT)
        l, m, n = np.diag(C.J) * (C.RATE_KP * e_r + C.RATE_KI * self.integ)            # torques [N m]
        alt_err, climb = p.start_alt + p.pos[2], -p.vel[2]
        cos_tilt = max(0.5, qrot(p.q)[2, 2])                                            # body z . down
        collective = C.MASS * (C.G + C.PILOT_ALT_KP * alt_err - C.PILOT_ALT_KD * climb) / cos_tilt
        thrust = (collective / 4 + (-C.MOTOR_Y * l + C.MOTOR_X * m) / (4 * C.ARM ** 2)
                  + C.MOTOR_SPIN * n / (4 * C.KQ))
        return np.clip(thrust / C.T_MAX, 0.0, 1.0)
