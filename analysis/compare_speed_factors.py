"""Check that running SITL faster than real time doesn't change the simulation.

Compares the same scenario flown at different speed factors
(datasets/speedtest_x<N>/speedtest_healthy.ulg, made by scripts/run_batch.sh
with scenarios/configs/speedtest.json) and writes results/speed_factor_check.md.

Usage: python3 analysis/compare_speed_factors.py [factor ...]   (default: 1 4 8)
"""
import json
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

REPO = Path(__file__).resolve().parents[1]
FACTORS = [int(f) for f in sys.argv[1:]] or [1, 4, 8]
OUT = REPO / "results" / "speed_factor_check.md"


def topic(u, name, inst=0):
    return next(d.data for d in u.data_list if d.name == name and d.multi_id == inst)


def metrics(factor):
    folder = REPO / "datasets" / f"speedtest_x{factor}"
    u = ULog(str(folder / "speedtest_healthy.ulg"))
    ev = json.loads((folder / "speedtest_healthy.result.json").read_text())["events_sim_s"]
    t0, t1 = ev["mission_start"] * 1e6, ev["land_command"] * 1e6

    def rate(name):
        t = topic(u, name)["timestamp"]
        m = (t > t0) & (t < t1)
        return m.sum() / ((t1 - t0) / 1e6)

    def window(d):
        return (d["timestamp"] > t0) & (d["timestamp"] < t1)

    pos, vel = topic(u, "estimator_aid_src_gnss_pos"), topic(u, "estimator_aid_src_gnss_vel")
    mp, mv = window(pos), window(vel)
    tr = np.maximum(pos["test_ratio[0]"], pos["test_ratio[1]"])[mp]

    lp, gt = topic(u, "vehicle_local_position"), topic(u, "vehicle_local_position_groundtruth")
    ml = window(lp)
    sp = topic(u, "trajectory_setpoint") if any(d.name == "trajectory_setpoint" for d in u.data_list) else None

    st = topic(u, "estimator_status")
    ms = window(st)
    dropouts_ms = sum(d.duration for d in u.dropouts)

    gt_xy = np.vstack([np.interp(lp["timestamp"][ml], gt["timestamp"], gt[k]) for k in ("x", "y")])
    status = topic(u, "vehicle_status")
    t_mission_px4 = status["timestamp"][status["nav_state"] == 3][0]  # PX4's own switch to Mission mode
    gt_m = (gt["timestamp"] > t_mission_px4) & (gt["timestamp"] < t_mission_px4 + 240e6)
    track = {
        "t": (gt["timestamp"][gt_m] - t_mission_px4) / 1e6,
        "x": gt["x"][gt_m], "y": gt["y"][gt_m],
    }
    return track, {
        "GPS rate (Hz, sim)": rate("sensor_gps"),
        "EKF2 GNSS pos fusion rate (Hz, sim)": rate("estimator_aid_src_gnss_pos"),
        "GNSS pos innovation std N (m)": pos["innovation[0]"][mp].std(),
        "GNSS pos innovation std E (m)": pos["innovation[1]"][mp].std(),
        "GNSS vel innovation std N (m/s)": vel["innovation[0]"][mv].std(),
        "GNSS pos test ratio, mean": tr.mean(),
        "GNSS pos test ratio, 99th pct": np.percentile(tr, 99),
        "GNSS samples rejected (%)": 100 * pos["innovation_rejected"][mp].mean(),
        "EKF2 filter fault flags set": int((st["filter_fault_flags"][ms] != 0).any()),
        "logger dropouts (ms)": dropouts_ms,
        "true vs estimated position, RMS (m)": float(np.sqrt(np.mean(
            (lp["x"][ml] - gt_xy[0]) ** 2 + (lp["y"][ml] - gt_xy[1]) ** 2))),
        "mission flight time (sim s)": (t1 - t0) / 1e6,
    }, sp


if __name__ == "__main__":
    tracks, rows = {}, {}
    for f in FACTORS:
        tracks[f], rows[f], _ = metrics(f)
    keys = list(rows[FACTORS[0]].keys())

    # Flight-path agreement with the 1x run (true positions, same time since mission start)
    ref = tracks[FACTORS[0]]
    def path_rms(tr, shift_s):
        m = (ref["t"] > 5) & (ref["t"] < 235)
        x = np.interp(ref["t"][m] + shift_s, tr["t"], tr["x"])
        y = np.interp(ref["t"][m] + shift_s, tr["t"], tr["y"])
        return float(np.sqrt(np.mean((x - ref["x"][m]) ** 2 + (y - ref["y"][m]) ** 2)))

    path_rows, shift_rows, shifted_rows = {}, {}, {}
    for f in FACTORS:
        path_rows[f] = path_rms(tracks[f], 0.0)
        shifts = np.arange(-1.5, 1.5, 0.02)
        rms = [path_rms(tracks[f], s) for s in shifts]
        shift_rows[f], shifted_rows[f] = float(shifts[int(np.argmin(rms))]), float(min(rms))

    lines = ["| Metric | " + " | ".join(f"{f}x" for f in FACTORS) + " |",
             "|---|" + "---|" * len(FACTORS)]
    for k in keys:
        lines.append(f"| {k} | " + " | ".join(f"{rows[f][k]:.3g}" for f in FACTORS) + " |")
    lines.append(f"| true flight path vs {FACTORS[0]}x run, RMS (m) | "
                 + " | ".join(f"{path_rows[f]:.2f}" for f in FACTORS) + " |")
    lines.append(f"| time shift that best aligns the path with {FACTORS[0]}x (s) | "
                 + " | ".join(f"{shift_rows[f]:+.2f}" for f in FACTORS) + " |")
    lines.append(f"| true flight path vs {FACTORS[0]}x run after that shift, RMS (m) | "
                 + " | ".join(f"{shifted_rows[f]:.2f}" for f in FACTORS) + " |")
    table = "\n".join(lines)
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text("# Speed factor check\n\nSame scenario (`scenarios/configs/speedtest.json`: 4 min rectangle mission, "
                   "5 m/s wind, realistic GPS noise, seed 11) at different `PX4_SIM_SPEED_FACTOR`. "
                   "Generated by `analysis/compare_speed_factors.py`. Rates are per second of simulation time; "
                   "flight paths are aligned on PX4's own switch to Mission mode.\n\n"
                   + table + "\n")
    print(table)
