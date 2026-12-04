"""Shared constants. SI units, NED world frame, FRD body frame (x fwd, y right, z down)."""
import numpy as np

# --- timing -----------------------------------------------------------------
DT = 0.005                 # physics + control period [s] (200 Hz)
WS_HZ = 60                 # dashboard broadcast rate
BAUD = 921_600             # UART to the real STM32 (SerialDevice only)
SERIAL_WRITE_TIMEOUT = 0.02  # [s] a frame is 58 B = 0.63 ms on the wire; longer means the link is stuck
TX_BURST_S = 0.001         # send interval below this = catch-up burst (TX summary)
TX_GAP_S = 0.0075          # send interval above this = late sample (TX summary)
TX_MIN_INTERVAL_S = 0.0025 # real board: overdue frames drain at <= 2x rate instead of back-to-back
TX_TEST_BURST_FRAMES = 3   # "burst" link test: hold this many frames (~15 ms, under the MCU's 25 ms re-seed), release together
TX_TEST_GAP_S = 0.040      # "gap" link test: drop frames for this long (sensor gap ~45 ms > 25 ms => MCU should re-seed)
TX_TEST_LATE_S = 0.060     # "late" link test: delay (not drop) frames this long; > the MCU's 25 ms stale timeout
TX_TEST_CORRUPT_S = 0.050  # "corrupt" link test: send frames with a bad CRC for this long (MCU counts CRC drops)

# --- HIL fault buttons (real board: faults the PC can inject and the STM32 reacts to) --------------
HIL_FAULT_DEFAULT_S = {"gap": 0.100, "late": 0.060, "corrupt": 0.050}   # used when the outage slider is 0
KICK_TORQUE = np.array([0.30, 0.20, 0.05])   # [N m] body torque impulse ("Disturbance Kick")
KICK_S = 0.10                               # [s] impulse duration
HIL_ONLINE_TIMEOUT_S = 0.05                 # real board: no reply for this long => MCU shown OFFLINE (USB latency)
FW_FAULT_TIMEOUT_S = 1.0                    # firmware reset command: no new boot epoch by then => "had no effect"
HIL_RESTART_PAUSE_S = 5.0                   # dashboard reset on a real board: stream paused this long so the board's
                                            # RESET can be pressed (firmware before a8f068a rejects a restarted stream)
HIL_RESTART_PAUSE_NEW_FW_S = 0.5            # ...shorter once the board is known to run a8f068a+ (handles restarts)
HIL_NO_CONTROL_WARN_S = 1.5                 # real board: no controlling reply this long into a flight => warn

# --- truth pilot (sensor-only HIL bring-up: flies the plant from truth while the MCU only estimates) ---
PILOT_ROLL_DEG, PILOT_ROLL_PERIOD_S = 20.0, 8.0
PILOT_PITCH_DEG, PILOT_PITCH_PERIOD_S = 15.0, 11.0
PILOT_YAW_RATE_DPS = 10.0
PILOT_RAMP_S = 3.0         # manoeuvre amplitude ramps up from 0 so the MCU's first segment starts calm
PILOT_ALT_KP, PILOT_ALT_KD = 2.0, 2.5   # altitude hold around START_ALT [1/s^2], [1/s]

# --- airframe (X-quad) -------------------------------------------------------
# COUPLED TO FIRMWARE: hil_control.c hard-codes G, MASS (hover thrust), J, ARM, KQ, T_MAX and the mixer, and
# freertos.c hard-codes GYRO_BIAS. Change any of them here and the real STM32 controller is silently detuned:
# change the firmware too (and fw_emulator.py, which mirrors it for tests).
G = 9.80665                                  # matches firmware README v1 example
MASS = 1.0                                   # [kg]
J = np.diag([0.010, 0.010, 0.018])           # inertia [kg m^2]
ARM = 0.12                                   # motor offset along body x and y [m]
KQ = 0.016                                   # yaw torque per newton of thrust [m]
T_MAX = 6.0                                  # max thrust per motor [N]
ESC_TAU = 0.04                               # ESC+motor first-order lag [s]
DRAG = 0.25                                  # linear drag [N s/m]; also what lets the accel "see" tilt
# Motor order FR, RL, FL, RR (PX4 quad-X). Positions in FRD, spin sign: +1 = CCW prop (reaction torque +z).
MOTOR_X = ARM * np.array([+1, -1, +1, -1])
MOTOR_Y = ARM * np.array([+1, -1, -1, +1])
MOTOR_SPIN = np.array([+1, +1, -1, -1])
HOVER_THROTTLE = MASS * G / (4 * T_MAX)

# --- disturbance + sensors ---------------------------------------------------
# A gust the held ESC command cannot cancel: this is what makes an MCU outage physically costly.
DIST_TORQUE = np.array([0.004, 0.002, 0.0])  # constant body torque [N m]
GUST_TORQUE = np.array([0.012, 0.008, 0.0])    # sinusoidal body torque amplitude [N m]
GUST_HZ = 0.7
GYRO_BIAS = np.array([0.020, -0.015, 0.010])  # true gyro bias [rad/s] (what cold boot must re-learn); firmware copy in freertos.c
GYRO_NOISE = 0.003                            # [rad/s]
ACCEL_NOISE = 0.05                            # [m/s^2]
MAG_FIELD_NED = np.array([22.0, 0.0, 44.0])   # world magnetic field [uT], north + down (firmware README v1)
MAG_NOISE = 0.3                               # [uT]
START_ALT = 30.0                              # initial altitude [m]; the ground is at 0 (see plant.py)
CRASH_SPEED = 2.5                             # [m/s] descent speed at touchdown above which it is a crash
CRASH_TILT_DEG = 30.0                         # [deg] tilt at touchdown above which it is a crash
# The plant starts level, heading north (identity quaternion): the firmware's HIL control seeds exactly that,
# and only from a stream that starts at t <= 25 ms with seq < 5.

# --- mock MCU: fault + boot timing [s] ---------------------------------------
IWDG_TIMEOUT = 0.100       # hung task until IWDG bites
WWDG_WINDOW = 0.010        # late task until WWDG bites
TORN_WRITE_DELAY = 0.005   # reset lands mid state-write
BOOT_COLD = 0.150          # full peripheral init, then...
GYRO_CAL = 2.5             # ...gyro-bias calibration (MCU alive, not controlling)
BOOT_WARM = 0.012          # critical-only init incl. USART+DMA re-init
REALIGN = 0.150            # warm fallback: attitude re-seeded from accel+mag before control resumes
# Warm recovery rule (firmware README "Watchdog warm start"): accept the newest intact checkpoint only if
CHECKPOINT_MAX_AGE = 0.250    # ...it is younger than this (fresh sample time - checkpoint sample time) [s]
ATTITUDE_REJECT_DEG = 10.0    # ...and its tilt agrees with the fresh accelerometer within this
BIAS_LIMIT = 0.1              # saved gyro bias reused only if every axis is below this [rad/s]
PERSIST_INTEGRATOR = False  # README TBD: is the PID integrator part of the saved state?

# --- mock MCU: estimator + controller ----------------------------------------
MAHONY_KP = 1.5
MAHONY_KI = 0.02
REALIGN_KP = 8.0           # aggressive accel correction while re-seeding
ANGLE_KP = np.array([6.0, 6.0, 2.0])   # angle error -> rate setpoint [1/s]
RATE_KP = np.array([15.0, 15.0, 8.0])  # rate error -> angular accel [1/s]
RATE_KI = np.array([20.0, 20.0, 4.0])
INT_LIMIT = 2.0

# --- metrics -----------------------------------------------------------------
SETTLE_TILT_DEG = 2.0      # "settled" = tilt below this...
SETTLE_HOLD_S = 0.5        # ...for this long, after control resumed
METRICS_WINDOW_S = 12.0    # give up waiting for settling after this long
