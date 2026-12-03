"""IMU error budget: what limits the simplest IMU-vs-GNSS feature against a consistent attacker?

Feature (window W): d_W(t) = [v_gnss(t) - v_gnss(t-W)] - integral_{t-W}^{t} a_NE dt,
the change in GNSS velocity minus the change the IMU explains (specific force rotated to North/East).
A consistent attacker's fake acceleration appears only in GNSS, so d_W at the end of a 60 s ramp
(or W/2 after a no-ramp onset) equals the drift rate along the drift direction.

The rotation to North/East needs an attitude. Two sources are compared on the same flights:
- EKF2's attitude (vehicle_attitude): what an onboard detector has, but EKF2 fuses the spoofed GNSS;
- the simulator's true attitude (vehicle_attitude_groundtruth): a reference that no real vehicle has,
  showing what the physics allows.
The IMU is the simulator's (white noise only, no bias), so this is a best case for the IMU itself.

Separation yardstick (not the project's detector): threshold = largest |d_W| on any healthy flight in
the evaluation window (zero false alarms on this data); an attack counts as separated if its signal
along the drift exceeds that threshold.

Usage: python3 analysis/imu_error_budget.py      -> results/imu_error_budget.md
"""
import json
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gnssdefense.flight import _rotate_body_to_ne, load_flight  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
DATA = REPO / "datasets" / "dataset_full"
OUT_MD = REPO / "results" / "imu_error_budget.md"

W = 60.0          # feature window (s): matches the 60 s ramp
GRID_DT = 0.5     # healthy-flight evaluation step (s)
G = 9.80665


def integrate(t, acc_ne):
    dt = np.diff(t)[:, None]
    return np.vstack([np.zeros((1, 2)), np.cumsum(0.5 * (acc_ne[1:] + acc_ne[:-1]) * dt, axis=0)])


def residual_dw(f, t_grid, v_imu):
    def at(t, src_t, src):
        return np.column_stack([np.interp(t, src_t, src[:, i]) for i in range(2)])
    r_now = at(t_grid, f.gps_t, f.gps_vel_ne) - at(t_grid, f.imu_t, v_imu)
    r_then = at(t_grid - W, f.gps_t, f.gps_vel_ne) - at(t_grid - W, f.imu_t, v_imu)
    return r_now - r_then


def true_attitude_acc(f, folder, name):
    """Logged specific force rotated with the simulator's true attitude (reference only)."""
    u = ULog(str(folder / f"{name}.ulg"), ["sensor_combined", "vehicle_attitude", "vehicle_attitude_groundtruth"])
    d = {x.name: x.data for x in u.data_list}
    sc, ag, ae = d["sensor_combined"], d["vehicle_attitude_groundtruth"], d["vehicle_attitude"]
    ti = sc["timestamp"] / 1e6
    fb = np.column_stack([sc[f"accelerometer_m_s2[{i}]"] for i in range(3)])
    q = np.column_stack([ag[f"q[{i}]"] for i in range(4)])
    qi = np.column_stack([np.interp(ti, ag["timestamp"] / 1e6, q[:, i]) for i in range(4)])
    qi /= np.linalg.norm(qi, axis=1)[:, None]

    def tilt(qq):
        w, x, y, z = qq.T
        return np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))), \
            np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    qe = np.column_stack([ae[f"q[{i}]"] for i in range(4)])
    re, pe = tilt(qe)
    rt, pt = tilt(np.column_stack([np.interp(ae["timestamp"], ag["timestamp"], q[:, i]) for i in range(4)]))
    t0, t1 = f.window
    m = (ae["timestamp"] / 1e6 > t0) & (ae["timestamp"] / 1e6 < t1)
    tilt_err = float(np.sqrt(np.mean((re[m] - rt[m]) ** 2 + (pe[m] - pt[m]) ** 2)))
    return _rotate_body_to_ne(qi, fb), tilt_err


def main():
    batch = json.loads((DATA / "batch.json").read_text())
    healthy = [s["name"] for s in batch["scenarios"] if "attack" not in s and s["gps_noise"] == "realistic"]
    attacks = [s["name"] for s in batch["scenarios"]
               if "attack" in s and s["gps_noise"] == "realistic" and s["attack"]["mode"] == "consistent"]
    print(f"{len(healthy)} healthy, {len(attacks)} consistent attack flights (realistic GPS noise)")

    floor = {"ekf": [], "true": []}
    sig = {"ekf": [], "true": []}
    tilt_errs = []
    for name in healthy + attacks:
        f = load_flight(DATA, name)
        acc_true, tilt_err = true_attitude_acc(f, DATA, name)
        sources = {"ekf": integrate(f.imu_t, f.imu_acc_ne), "true": integrate(f.imu_t, acc_true)}
        t0, t1 = f.window
        if f.attack is None:
            tilt_errs.append(tilt_err)
            tg = np.arange(t0 + W, t1, GRID_DT)
            for k, v in sources.items():
                dw = residual_dw(f, tg, v)
                floor[k].append(float(np.max(np.hypot(dw[:, 0], dw[:, 1]))))
        else:
            ramp = f.attack["ramp_s"]
            t_eval = f.onset_s + (ramp if ramp > 0 else W / 2)
            psi = np.radians(f.attack["direction_deg"])
            for k, v in sources.items():
                dw = residual_dw(f, np.array([t_eval]), v)[0]
                sig[k].append((f.attack["rate_m_s"], ramp, float(dw[0] * np.cos(psi) + dw[1] * np.sin(psi))))
        print(f"  {name}")

    rates = sorted({a[0] for a in sig["ekf"]})
    lines = ["# IMU error budget: what limits an IMU-vs-GNSS feature against the consistent attacker", "",
             "Generated by `analysis/imu_error_budget.py` from `datasets/dataset_full` (flights with realistic GNSS "
             "noise). Exploratory error budget for the Session 3 IMU decision; not the project's detector.", "",
             f"Feature d_W (W = {W:.0f} s): change in GNSS velocity minus the change the IMU explains, with the IMU's "
             "specific force rotated to North/East by either **EKF2's attitude** (what an onboard detector has) or "
             "the **simulator's true attitude** (a reference no vehicle has). Simulated IMU: white noise only, no bias "
             "(best case for the IMU). Signal = d_W along the drift at the end of the 60 s ramp, or 30 s after a "
             "no-ramp onset; ideally equal to the drift rate. Threshold = largest |d_W| on any healthy flight "
             f"(n = {len(healthy)}), i.e. zero false alarms on this data.", "",
             "## Attack signal vs. expected (mean over 3 directions)", "",
             "| Attack | Expected (m/s) | With EKF2 attitude (m/s) | With true attitude (m/s) |", "|---|---|---|---|"]
    for ramp in (60, 0):
        for r in rates:
            e = [s for (rr, rp, s) in sig["ekf"] if rr == r and rp == ramp]
            t = [s for (rr, rp, s) in sig["true"] if rr == r and rp == ramp]
            label = f"consistent, {'60 s ramp' if ramp else 'no ramp'}, {r:g} m/s"
            lines.append(f"| {label} | {r:.2f} | {np.mean(e):+.3f} (range {min(e):+.2f} … {max(e):+.2f}) | "
                         f"{np.mean(t):+.3f} (range {min(t):+.2f} … {max(t):+.2f}) |")
    lines += ["", "## Separation from healthy flight (zero false alarms on this data)", "",
              "| Attitude source | Healthy threshold (m/s) | " + " | ".join(f"{r:g} m/s" for r in rates) + " |",
              "|---|---|" + "---|" * len(rates)]
    for k, label in [("ekf", "EKF2 (onboard)"), ("true", "True (reference)")]:
        thr = max(floor[k])
        cells = []
        for r in rates:
            s = [x for (rr, rp, x) in sig[k] if rr == r]
            cells.append(f"{sum(x > thr for x in s)}/{len(s)}")
        lines.append(f"| {label} | {thr:.3f} | " + " | ".join(cells) + " |")
    lines += ["", "Cells: attacks separated / attacks at that rate (both ramp variants × 3 directions).", "",
              f"EKF2 tilt error vs. truth on healthy flights (RMS of roll and pitch errors combined): "
              f"{min(tilt_errs):.2f}–{max(tilt_errs):.2f}° (median {np.median(tilt_errs):.2f}°); gravity leakage "
              f"g·sin(tilt) ≈ {G * np.radians(min(tilt_errs)):.3f}–{G * np.radians(max(tilt_errs)):.3f} m/s².", "",
              "## Error budget (horizontal acceleration error vs. the attacker's fake acceleration)", "",
              "| Source | Magnitude (m/s²) | Basis |", "|---|---|---|",
              "| Attack C: consistent 0.1 m/s, 60 s ramp | 0.0017 | 0.1 / 60 |",
              "| Attack B: consistent 1 m/s, 60 s ramp | 0.0167 | 1 / 60 |",
              "| Simulated accel white noise, averaged over 60 s | ~0.00005 | 0.0064 m/s² per sample at 250 Hz |",
              "| Accel bias drift with temperature (IIM-42653) | 0.0015 per °C | DS-000529 rev 1.1, Table 2: ±0.15 mg/°C |",
              f"| EKF2 tilt error → gravity leakage (this data, perfect IMU) | "
              f"{G * np.radians(min(tilt_errs)):.3f}–{G * np.radians(max(tilt_errs)):.3f} | measured above |",
              "| Gyro bias → tilt drift of a GNSS-independent attitude, 60 s | 0.1 per 0.01 °/s of bias | "
              "0.01 °/s × 60 s = 0.6° → g·sin(0.6°); IIM-42653 ZRO change ±0.04 °/s/°C (Table 1) |"]
    OUT_MD.write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
