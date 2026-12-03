"""Shared CSV log format for the Go2 sim2real tests.

Sim (Unitree's MuJoCo simulator) and the real Go2 both send the same LowState
messages, so every script writes the same columns. Units: rad, rad/s, N*m,
rad/s (gyro), m/s^2 (accelerometer); foot force is the raw sensor value.
"""
import csv
import time

LEGS = ("FR", "FL", "RR", "RL")
JOINTS = [f"{leg}_{part}" for leg in LEGS for part in ("hip", "thigh", "calf")]
N = len(JOINTS)  # 12, in the robot's motor order

COLUMNS = (
    ["t", "tick", "test"]
    + [f"q_cmd_{j}" for j in JOINTS]
    + [f"kp_{j}" for j in JOINTS]
    + [f"kd_{j}" for j in JOINTS]
    + [f"q_{j}" for j in JOINTS]
    + [f"dq_{j}" for j in JOINTS]
    + [f"tau_{j}" for j in JOINTS]
    + ["quat_w", "quat_x", "quat_y", "quat_z"]
    + ["gyro_x", "gyro_y", "gyro_z", "acc_x", "acc_y", "acc_z"]
    + [f"foot_{leg}" for leg in LEGS]
)


class Logger:
    """Writes one row per call: the latest robot state and the command sent with it."""

    def __init__(self, path):
        self._file = open(path, "w", newline="")
        self._csv = csv.writer(self._file)
        self._csv.writerow(COLUMNS)
        self._t0 = None

    def write(self, test, state, cmd=None, t=None):
        now = time.monotonic() if t is None else t  # t: simulated time, from sim_joint_test.py
        if self._t0 is None:
            self._t0 = now
        m, imu = state.motor_state, state.imu_state
        if cmd is None:  # listening before any command was seen
            cmd_part = [float("nan")] * (3 * N)
        else:
            c = cmd.motor_cmd
            cmd_part = [c[i].q for i in range(N)] + [c[i].kp for i in range(N)] + [c[i].kd for i in range(N)]
        values = (
            cmd_part
            + [m[i].q for i in range(N)]
            + [m[i].dq for i in range(N)]
            + [m[i].tau_est for i in range(N)]
            + list(imu.quaternion) + list(imu.gyroscope) + list(imu.accelerometer)
            + list(state.foot_force)
        )
        # 6 significant digits: far finer than the encoders, and files about half the size
        self._csv.writerow([f"{now - self._t0:.6f}", state.tick, test] + [f"{v:.6g}" for v in values])

    def close(self):
        self._file.close()
