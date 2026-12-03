"""Load one dataset flight: scenario config, events, ground truth and the signals used for features.

All times are PX4 simulation time in seconds (lockstep). The spoofer's ground truth
(`gnss_spoof_status`) is loaded for labelling and evaluation only: detector features must never
use it.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from pyulog import ULog

TOPICS = ["sensor_combined", "vehicle_attitude", "sensor_gps", "gnss_spoof_status", "vehicle_attitude_groundtruth"]


@dataclass
class Flight:
    name: str
    scenario: dict
    events: dict                      # simulation time (s) of mission_start, land_command, ...
    attack: dict | None               # scenario attack config, None for healthy flights
    onset_s: float | None             # logged attack onset (first gnss_spoof_status.active), sim time
    imu_t: np.ndarray = field(repr=False)        # raw IMU sample times (s)
    imu_acc_ne: np.ndarray = field(repr=False)   # specific force rotated to North/East (m/s^2), shape (n, 2)
    gps_t: np.ndarray = field(repr=False)        # GNSS receiver sample times (s)
    gps_vel_ne: np.ndarray = field(repr=False)   # GNSS velocity North/East (m/s), as PX4 receives it (incl. attack)
    imu_f_body: np.ndarray = field(repr=False)   # raw specific force, body FRD (m/s^2), shape (n, 3)
    imu_gyro: np.ndarray = field(repr=False)     # raw angular rate, body FRD (rad/s), shape (n, 3)
    att_ekf_t: np.ndarray = field(repr=False)    # EKF2 attitude times (s)
    att_ekf_q: np.ndarray = field(repr=False)    # EKF2 attitude quaternions [w, x, y, z] body -> NED
    att_true_t: np.ndarray = field(repr=False)   # simulator true attitude times (s): reference only, never a feature
    att_true_q: np.ndarray = field(repr=False)   # simulator true attitude quaternions

    @property
    def window(self) -> tuple[float, float]:
        """Evaluation window: mission start -> land command (same for healthy and attack flights)."""
        return self.events["mission_start"], self.events["land_command"]


def _topic(u: ULog, name: str) -> dict:
    return next(d.data for d in u.data_list if d.name == name and d.multi_id == 0)


def _rotate_body_to_ne(q: np.ndarray, f_body: np.ndarray) -> np.ndarray:
    """Rotate body-frame (FRD) vectors to North/East with attitude quaternions q = [w, x, y, z] (body -> NED)."""
    w, x, y, z = q.T
    r00 = 1 - 2 * (y * y + z * z)
    r01 = 2 * (x * y - w * z)
    r02 = 2 * (x * z + w * y)
    r10 = 2 * (x * y + w * z)
    r11 = 1 - 2 * (x * x + z * z)
    r12 = 2 * (y * z - w * x)
    fx, fy, fz = f_body.T
    return np.column_stack([r00 * fx + r01 * fy + r02 * fz, r10 * fx + r11 * fy + r12 * fz])


def load_flight(folder: Path, name: str) -> Flight:
    folder = Path(folder)
    batch = json.loads((folder / "batch.json").read_text())
    scenario = next(s for s in batch["scenarios"] if s["name"] == name)
    result = json.loads((folder / f"{name}.result.json").read_text())
    u = ULog(str(folder / f"{name}.ulg"), TOPICS)

    imu = _topic(u, "sensor_combined")
    imu_t = imu["timestamp"] / 1e6
    f_body = np.column_stack([imu[f"accelerometer_m_s2[{i}]"] for i in range(3)])

    att = _topic(u, "vehicle_attitude")
    q = np.column_stack([att[f"q[{i}]"] for i in range(4)])
    # attitude at each IMU sample: nearest-previous EKF2 attitude (EKF2 runs at the IMU rate's subdivision)
    idx = np.clip(np.searchsorted(att["timestamp"] / 1e6, imu_t, side="right") - 1, 0, len(q) - 1)
    acc_ne = _rotate_body_to_ne(q[idx], f_body)   # gravity has no North/East component

    gps = _topic(u, "sensor_gps")
    sp = _topic(u, "gnss_spoof_status")
    active = sp["active"].astype(bool)
    onset = float(sp["timestamp"][active][0] / 1e6) if active.any() else None

    att_true = _topic(u, "vehicle_attitude_groundtruth")
    return Flight(
        name=name, scenario=scenario, events=result["events_sim_s"], attack=scenario.get("attack"),
        onset_s=onset, imu_t=imu_t, imu_acc_ne=acc_ne,
        gps_t=gps["timestamp"] / 1e6,
        gps_vel_ne=np.column_stack([gps["vel_n_m_s"], gps["vel_e_m_s"]]),
        imu_f_body=f_body,
        imu_gyro=np.column_stack([imu[f"gyro_rad[{i}]"] for i in range(3)]),
        att_ekf_t=att["timestamp"] / 1e6, att_ekf_q=q,
        att_true_t=att_true["timestamp"] / 1e6,
        att_true_q=np.column_stack([att_true[f"q[{i}]"] for i in range(4)]),
    )
