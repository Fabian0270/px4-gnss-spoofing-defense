"""Evaluate the pre-registered 1x-vs-4x attack test (docs/speed_factor_attack_test.md).

Implements exactly the criteria fixed in that document before the test was run.
Reads datasets/speedtest_attack_x1a, _x1b, _x4a, _x4b and writes results/speed_factor_attack_test.md.

Usage: python3 analysis/speed_factor_attack_test.py
"""
import json
from pathlib import Path

import numpy as np
from pyulog import ULog

REPO = Path(__file__).resolve().parents[1]
RUNS = {"1x": ["speedtest_attack_x1a", "speedtest_attack_x1b"], "4x": ["speedtest_attack_x4a", "speedtest_attack_x4b"]}
OUT = REPO / "results" / "speed_factor_attack_test.md"

# Pre-registered constants (do not change)
BASELINE_S = 60.0
CUSUM_SLACK = 0.5
CUSUM_THRESHOLD = 50.0
C1_ONSET_TOL_S = 0.1
C1_OFFSET_TOL_M = 0.01
C2_FLOOR_S = 1.0          # floor = max(1.0 s, 10 % of mean detection time)
C2_FLOOR_REL = 0.10
C3_FLOOR_ABS_M = 0.5      # floor = max(0.5 m, 5 % of mean true position error at attack end)
C3_FLOOR_REL = 0.05


def topic(u, name, inst=0):
    return next(d.data for d in u.data_list if d.name == name and d.multi_id == inst)


def expected_offset(t, v, ramp):
    if ramp <= 0:
        return v * t
    return np.where(t < ramp, v * t ** 2 / (2 * ramp), v * ramp / 2 + v * (t - ramp))


def evaluate_run(folder, name):
    batch = json.loads((REPO / "datasets" / folder / "batch.json").read_text())
    sc = next(s for s in batch["scenarios"] if s["name"] == name)
    atk = sc["attack"]
    ev = json.loads((REPO / "datasets" / folder / f"{name}.result.json").read_text())["events_sim_s"]
    u = ULog(str(REPO / "datasets" / folder / f"{name}.ulg"),
             ["gnss_spoof_status", "estimator_aid_src_gnss_pos", "estimator_aid_src_gnss_vel",
              "estimator_states", "vehicle_local_position", "vehicle_local_position_groundtruth"])

    sp = topic(u, "gnss_spoof_status")
    act = sp["active"].astype(bool)
    onset_us = sp["timestamp"][act][0]
    onset = onset_us / 1e6
    land = ev["land_command"]

    # C1: onset timing and ramp in simulation time
    onset_err = onset - (ev["mission_start"] + atk["trigger_s"])
    t_sp = (sp["timestamp"][act] - onset_us) / 1e6
    off = np.hypot(sp["offset_n_m"][act], sp["offset_e_m"][act])
    ramp_err = float(np.abs(off - expected_offset(t_sp, atk["rate_m_s"], atk["ramp_s"])).max())

    # Reference detector: CUSUM on the along-drift GNSS position innovation.
    # PX4's innovation = prediction - measurement, so a measurement drifting along psi gives a
    # NEGATIVE along-drift innovation: use its negative. Normalise by EKF2's own predicted
    # innovation std (innovation_variance), not by a short baseline window, because realistic GNSS
    # error drifts slowly and would shift any short baseline.
    pos = topic(u, "estimator_aid_src_gnss_pos")
    psi = np.radians(atk["direction_deg"])
    c, s = np.cos(psi), np.sin(psi)
    i_along = -(pos["innovation[0]"] * c + pos["innovation[1]"] * s)
    var_along = pos["innovation_variance[0]"] * c * c + pos["innovation_variance[1]"] * s * s
    z_all = i_along / np.sqrt(var_along)
    t_pos = pos["timestamp"] / 1e6

    def cusum(mask):
        g, t_fire = 0.0, None
        for tk, zk in zip(t_pos[mask], z_all[mask]):
            g = max(0.0, g + zk - CUSUM_SLACK)
            if g >= CUSUM_THRESHOLD and t_fire is None:
                t_fire = tk
        return g, t_fire

    after = (t_pos >= onset) & (t_pos < land)
    g_end, t_fire = cusum(after)
    t_detect = None if t_fire is None else t_fire - onset
    z_mean = float(z_all[after].mean())   # mean attack signature (reported)
    # Same yardstick on the 60 s before onset: does it fire on noise alone? (reported only)
    _, pre_fire = cusum((t_pos >= onset - BASELINE_S) & (t_pos < onset))
    sigma = float(np.sqrt(var_along[after]).mean())

    # Curves for the secondary comparison (10 Hz grid, 0-240 s after onset)
    grid = np.arange(0.0, 240.0, 0.1)
    innov_curve = np.interp(onset + grid, t_pos, i_along)
    lp, gt = topic(u, "vehicle_local_position"), topic(u, "vehicle_local_position_groundtruth")
    tl = lp["timestamp"] / 1e6
    dx = lp["x"] - np.interp(lp["timestamp"], gt["timestamp"], gt["x"])
    dy = lp["y"] - np.interp(lp["timestamp"], gt["timestamp"], gt["y"])
    pre = (tl >= onset - BASELINE_S) & (tl < onset)
    err = np.hypot(dx - dx[pre].mean(), dy - dy[pre].mean())
    err_curve = np.interp(onset + grid, tl, err)

    # Signals Session 3 will likely need for the consistent attacker (reported only):
    # GNSS velocity innovation along the drift (same sign convention as above) and EKF2's
    # accelerometer bias estimate along the drift (estimator_states[13..15], v1.18 layout).
    vel = topic(u, "estimator_aid_src_gnss_vel")
    vel_along = -(vel["innovation[0]"] * c + vel["innovation[1]"] * s)
    vel_curve = np.interp(onset + grid, vel["timestamp"] / 1e6, vel_along)
    states = topic(u, "estimator_states")
    ab_along = states["states[13]"] * c + states["states[14]"] * s
    ab_curve = np.interp(onset + grid, states["timestamp"] / 1e6, ab_along)

    return {"onset_err": onset_err, "ramp_err": ramp_err, "t_detect": t_detect, "g_end": g_end,
            "z_mean": z_mean, "sigma": sigma, "pre_fire": pre_fire is not None,
            "err_end": float(err_curve[-1]),
            "innov": innov_curve, "err": err_curve, "vel": vel_curve, "accel_bias": ab_curve}


def same_speed_check(values_1x, values_4x, floor):
    """Pre-registered tolerance logic: |mean 1x - mean 4x| <= max(same-speed differences, floor)."""
    diff = abs(np.mean(values_1x) - np.mean(values_4x))
    same = [abs(values_1x[0] - values_1x[1]), abs(values_4x[0] - values_4x[1])]
    tol = max(same + [floor])
    return diff <= tol, diff, same, tol


def rms(a, b):
    return float(np.sqrt(np.mean((a - b) ** 2)))


def main():
    batch = json.loads((REPO / "scenarios" / "configs" / "speedtest_attack.json").read_text())
    names = [s["name"] for s in batch["scenarios"]]
    lines = ["# Pre-registered 1× vs 4× attack test: result", "",
             "Criteria: `docs/speed_factor_attack_test.md` (fixed before the test). "
             "Generated by `analysis/speed_factor_attack_test.py`.", ""]
    all_pass = True

    for name in names:
        r = {speed: [evaluate_run(f, name) for f in folders] for speed, folders in RUNS.items()}
        flat = r["1x"] + r["4x"]

        c1 = all(abs(x["onset_err"]) <= C1_ONSET_TOL_S and x["ramp_err"] <= C1_OFFSET_TOL_M for x in flat)

        t = {s: [x["t_detect"] for x in r[s]] for s in r}
        detected = [v is not None for v in t["1x"] + t["4x"]]
        if not any(detected):
            c2, c2_text = True, "no run detected the attack (all four agree)"
        elif not all(detected):
            c2, c2_text = False, "some runs detected the attack and others did not"
        else:
            floor = max(C2_FLOOR_S, C2_FLOOR_REL * np.mean(t["1x"] + t["4x"]))
            c2, diff, same, tol = same_speed_check(t["1x"], t["4x"], floor)
            c2_text = (f"|mean 1× − mean 4×| = {diff:.2f} s; same-speed differences {same[0]:.2f} s (1×), "
                       f"{same[1]:.2f} s (4×); tolerance {tol:.2f} s")

        e = {s: [x["err_end"] for x in r[s]] for s in r}
        floor3 = max(C3_FLOOR_ABS_M, C3_FLOOR_REL * np.mean(e["1x"] + e["4x"]))
        c3, diff3, same3, tol3 = same_speed_check(e["1x"], e["4x"], floor3)
        c3_text = (f"|mean 1× − mean 4×| = {diff3:.2f} m; same-speed differences {same3[0]:.2f} m (1×), "
                   f"{same3[1]:.2f} m (4×); tolerance {tol3:.2f} m")
        ok = c1 and c2 and c3
        all_pass &= ok

        fmt = lambda v: "not detected" if v is None else f"{v:.2f} s"  # noqa: E731
        lines += [f"## {name}", "",
                  "| Run | Onset vs configured (s) | Max ramp deviation (cm) | Baseline σ of innovation (m) | "
                  "Reference detection time | Fires before attack | Mean signature z̄ (σ) | CUSUM at end | "
                  "True error at attack end (m) |",
                  "|---|---|---|---|---|---|---|---|---|"]
        for speed, folders in RUNS.items():
            for folder, x in zip(folders, r[speed]):
                lines.append(f"| {speed} ({folder[-1]}) | {x['onset_err']:+.3f} | {x['ramp_err'] * 100:.3f} | "
                             f"{x['sigma']:.3f} | {fmt(x['t_detect'])} | {'yes' if x['pre_fire'] else 'no'} | "
                             f"{x['z_mean']:+.3f} | {x['g_end']:.1f} | {x['err_end']:.2f} |")

        cross = [(a, b) for a in r["1x"] for b in r["4x"]]
        same_pairs = [(r["1x"][0], r["1x"][1]), (r["4x"][0], r["4x"][1])]
        lines += ["",
                  f"- **C1 (attack timing): {'PASS' if c1 else 'FAIL'}**",
                  f"- **C2 (detection time): {'PASS' if c2 else 'FAIL'}**: {c2_text}",
                  f"- **C3 (true position error at attack end): {'PASS' if c3 else 'FAIL'}**: {c3_text}",
                  "- Reported, not decisive (RMS difference of the curve vs time since onset, "
                  "1×-vs-4× mean over the 4 cross pairs / same-speed mean over the 2 pairs):"]
        for key, label, unit, digits in [("innov", "GNSS position innovation along drift", "m", 3),
                                         ("vel", "GNSS velocity innovation along drift", "m/s", 4),
                                         ("accel_bias", "EKF2 accel bias estimate along drift", "m/s²", 5),
                                         ("err", "True position error", "m", 2)]:
            cr = np.mean([rms(a[key], b[key]) for a, b in cross])
            sm = np.mean([rms(a[key], b[key]) for a, b in same_pairs])
            lines.append(f"  - {label}: 1×-vs-4× {cr:.{digits}f} {unit}; same-speed {sm:.{digits}f} {unit}")
        lines.append("  - EKF2 wind estimate: not compared; wind estimation is off by default "
                     "(`EKF2_DRAG_CTRL = 0`), so it is always 0.")
        lines.append("")

    decision = ("**PASS for all scenarios → the full dataset is generated at 4×.**" if all_pass
                else "**FAIL → the full dataset is generated at 1×.**")
    lines += ["## Decision", "", decision, ""]
    OUT.write_text("\n".join(lines))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
